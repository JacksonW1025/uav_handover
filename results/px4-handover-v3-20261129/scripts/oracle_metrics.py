#!/usr/bin/env python3
"""
Zero-drift Formal Oracle + Exact Telescoping Impulse/Energy (J_full, J_1s, E_short)
+ Closed-Loop Lyapunov Energy Residual (S_V) for both PX4 `mc_nn_control` and PX4 `RAPTOR`.

- Strictly read-only imports from `../decomposition.py` and `../phase1_mcnn_fuzz.py`.
- Preserves exact 2.3e-7 / 3.0e-7 offline policy replay precision.
- Evaluates S1/S2/S3 strictly BEFORE planned AUTO_LAND (`nav_state == 18`).
- Computes S3 strictly relative to planned reference trajectory z_ref(t).
- Computes software contracts Phi_2 / Phi_3 / Phi_4 purely from direct state/interface
  signals (NEVER using J_k > 0 as an oracle judge).
"""

from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path
from typing import Any, Callable

import numpy as np
from pyulog import ULog

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
if str(PILOT_DIR) not in sys.path:
    sys.path.insert(0, str(PILOT_DIR))
if "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts" not in sys.path:
    sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from decomposition import (
    ClassicTwinPX4,
    McnnPolicy,
    RaptorPolicy,
    _load_raptor_analytic_ref,
    _load_raptor_reference_stream,
    get_effective_params,
    get_ulog_ds,
    gz_w_to_u,
    read_raptor_gz_motor,
)


def _lazy_eval_mcnn_traj(spec: dict[str, Any], tau: float) -> dict[str, Any]:
    from phase1_mcnn_fuzz import eval_fuzz_trajectory
    return eval_fuzz_trajectory(spec, tau)

# Platform-standard physical envelope limits
MCNN_TILT_LIM_DEG = 45.0
MCNN_ALT_LOSS_LIM_M = 0.80
RAPTOR_TILT_LIM_DEG = 45.0
RAPTOR_ALT_LOSS_LIM_M = 1.00
GROUND_H_LIM_M = 0.35
NOMINAL_H_M = 4.0

# RAPTOR safety-monitor envelope limits
RAPTOR_RADIUS_LIM_M = 10.0
RAPTOR_ALT_MAX_LIM_M = 8.0
RAPTOR_RATE_LIM_RAD_S = 8.0

# Universal Lyapunov scales (zero platform magic numbers)
V_SCALE_M_S = 2.0
OMEGA_SCALE_RAD_S = 6.0
SV_WINDOWS_S = (0.5, 1.0, 2.0)

# Classic-Keep validity gate
CLASSIC_RHO_VALID_THR = 0.05


def _integrate_j_and_e(
    t_s: np.ndarray, delta_u: np.ndarray, t0_s: float, short_s: float = 1.0
) -> dict[str, float]:
    """Compute full-window J (L2 impulse), short-window J_1s, and short-window E_short (L2^2 energy)."""
    if len(t_s) == 0:
        return {"J_full": 0.0, "J_1s": 0.0, "E_short": 0.0, "peak_l2": 0.0}
    norms = np.linalg.norm(delta_u, axis=1)
    if len(t_s) == 1:
        dt = np.array([0.004], dtype=np.float64)
    else:
        diffs = np.diff(t_s)
        med = float(np.median(diffs)) if len(diffs) else 0.004
        dt = np.append(diffs, med)
        dt = np.clip(dt, 0.0, 0.05)
    j_full = float(np.sum(norms * dt))
    m_short = t_s <= (t0_s + short_s + 1e-6)
    if np.any(m_short):
        n_s = norms[m_short]
        dt_s = dt[m_short]
        j_1s = float(np.sum(n_s * dt_s))
        e_short = float(np.sum((n_s * n_s) * dt_s))
    else:
        j_1s = 0.0
        e_short = 0.0
    return {
        "J_full": j_full,
        "J_1s": j_1s,
        "E_short": e_short,
        "peak_l2": float(np.max(norms)),
    }


def _compute_sv(
    t_sw_s: float,
    t_end_s: float,
    t_lp: np.ndarray,
    vel_lp: np.ndarray,
    t_att: np.ndarray,
    tilt_deg_att: np.ndarray,
    t_av: np.ndarray,
    omega_av: np.ndarray,
    eval_v_ref: Callable[[float], np.ndarray],
    theta_lim_deg: float = 45.0,
) -> dict[str, Any]:
    """
    Short-window closed-loop Lyapunov energy residual S_V over W in {0.5, 1.0, 2.0} s:
        V(t) = ||v(t) - v_ref(t)||^2 / v_scale^2 + (theta(t)/theta_lim)^2 + 0.25 * ||omega(t)||^2 / omega_scale^2
        S_V  = (1/3) * sum_W max_{t in [t_sw, min(t_sw+W, t_end)]} (V(t) - V(t_sw) * exp(-2*(t - t_sw)))
    """
    t_hi = min(t_end_s, t_sw_s + max(SV_WINDOWS_S))
    m = (t_att >= t_sw_s - 1e-4) & (t_att <= t_hi + 1e-4)
    ts = t_att[m]
    tilts = tilt_deg_att[m]
    if len(ts) == 0 or len(t_lp) == 0 or len(t_av) == 0:
        return {"S_V": 0.0, "V0": 0.0, "window_max": {str(w): 0.0 for w in SV_WINDOWS_S}}

    # Interpolate vel and omega onto attitude timestamps (finite-safe)
    vx = np.interp(ts, t_lp, vel_lp[:, 0])
    vy = np.interp(ts, t_lp, vel_lp[:, 1])
    vz = np.interp(ts, t_lp, vel_lp[:, 2])
    ox = np.interp(ts, t_av, omega_av[:, 0])
    oy = np.interp(ts, t_av, omega_av[:, 1])
    oz = np.interp(ts, t_av, omega_av[:, 2])

    v_ref = np.asarray([eval_v_ref(float(ti)) for ti in ts], dtype=np.float64)
    dv = np.column_stack([vx, vy, vz]) - v_ref
    dv2 = np.sum(dv * dv, axis=1)
    om2 = ox * ox + oy * oy + oz * oz
    th_ratio = tilts / float(theta_lim_deg)

    V = (dv2 / (V_SCALE_M_S ** 2)) + (th_ratio * th_ratio) + 0.25 * (om2 / (OMEGA_SCALE_RAD_S ** 2))
    finite = np.isfinite(V)
    if not np.any(finite):
        return {"S_V": 0.0, "V0": 0.0, "window_max": {str(w): 0.0 for w in SV_WINDOWS_S}}
    ts = ts[finite]
    V = V[finite]

    t0 = float(ts[0])
    v0 = float(V[0])
    dt_rel = np.maximum(0.0, ts - t0)
    excess = V - v0 * np.exp(-2.0 * dt_rel)

    win_max: dict[str, float] = {}
    vals: list[float] = []
    for w in SV_WINDOWS_S:
        mw = dt_rel <= (w + 1e-4)
        mx = float(np.max(excess[mw])) if np.any(mw) else 0.0
        mx = max(0.0, mx) if math.isfinite(mx) else 0.0
        win_max[str(w)] = round(mx, 5)
        vals.append(mx)
    sv = float(sum(vals) / len(vals))
    return {"S_V": round(sv, 5), "V0": round(v0, 5), "window_max": win_max}


def _max_consecutive_true(mask: np.ndarray) -> int:
    if len(mask) == 0:
        return 0
    best = 0
    cur = 0
    for v in mask:
        if v:
            cur += 1
            if cur > best:
                best = cur
        else:
            cur = 0
    return best


# =============================================================================
# 1. PX4 Official mc_nn_control: Exact Single-Pass Metrics + Formal Oracle
# =============================================================================


def _mcnn_ref_evaluator(spec: dict[str, Any], meta: dict[str, Any]) -> Callable[[float], tuple[np.ndarray, np.ndarray, np.ndarray, float]]:
    t_man_start_s = float(meta["events"]["t_maneuver_start_ms"]) * 1e-3
    t_sw_s = float(meta["events"]["t_sw_cmd_ms"]) * 1e-3
    yaw_ref_rad = math.radians(float(spec.get("yaw_ref_deg", 90.0)))
    traj_kind = str(spec["trajectory"])
    z0 = -float(spec.get("altitude_m", NOMINAL_H_M))
    d_ab = float(spec.get("stale_distance_m", 2.0))
    moving_reentry = bool(spec.get("moving_reentry", False))
    v_transit = float(spec.get("transit_speed_m_s", 1.5))
    fx, fy = math.cos(yaw_ref_rad), math.sin(yaw_ref_rad)

    def get_r_star(t_sim_s: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        if traj_kind == "stale_reentry":
            bx = d_ab * fx
            by = d_ab * fy
            if moving_reentry and t_sim_s >= t_sw_s:
                dt_s = max(0.0, t_sim_s - t_sw_s)
                vf = max(0.0, v_transit * max(0.0, 1.0 - dt_s / 1.5))
                vel = np.array([vf * fx, vf * fy, 0.0], dtype=np.float64)
            else:
                vel = np.zeros(3, dtype=np.float64)
            return (
                np.array([bx, by, z0], dtype=np.float64),
                vel,
                np.zeros(3, dtype=np.float64),
                yaw_ref_rad,
            )
        tau = max(0.0, float(t_sim_s - t_man_start_s))
        sp = _lazy_eval_mcnn_traj(spec, tau)
        return (
            np.asarray(sp["pos"], dtype=np.float64),
            np.asarray(sp["vel"], dtype=np.float64),
            np.asarray(sp["acc"], dtype=np.float64),
            float(sp["yaw"]),
        )

    return get_r_star


def _mcnn_eval_window_bounds(meta: dict[str, Any], spec: dict[str, Any], vs: dict[str, np.ndarray]) -> tuple[float, float]:
    t_sw_s = float(meta["events"].get("t_sw1_cmd_ms", meta["events"]["t_sw_cmd_ms"])) * 1e-3
    eval_after_s = float(spec.get("eval_after_s", 4.0))
    if spec["trajectory"] == "double_switch" and meta["events"].get("t_sw2_cmd_ms") is not None:
        nom_end_s = float(meta["events"]["t_sw2_cmd_ms"]) * 1e-3 + eval_after_s
    elif spec["trajectory"] == "double_switch":
        nom_end_s = t_sw_s + float(spec.get("neural1_dur_s", 1.2)) + float(spec.get("classic_gap_s", 1.0)) + eval_after_s
    else:
        nom_end_s = t_sw_s + eval_after_s

    t_vs = vs["timestamp"].astype(np.float64) * 1e-6
    ns = vs["nav_state"]
    land_idx = np.where((t_vs > t_sw_s + 0.1) & (ns == 18))[0]
    t_end = nom_end_s
    if len(land_idx):
        t_end = min(t_end, float(t_vs[land_idx[0]]) - 0.05)
    if meta["events"].get("t_land_cmd_ms") is not None:
        t_end = min(t_end, float(meta["events"]["t_land_cmd_ms"]) * 1e-3 - 0.02)
    if meta["events"].get("early_stop_ms") is not None:
        t_end = min(t_end, float(meta["events"]["early_stop_ms"]) * 1e-3 + 0.05)
    t_end = max(t_sw_s + 0.02, t_end)
    return t_sw_s, t_end


def evaluate_mcnn_physical_safety(run_dir: Path, is_classic: bool = False) -> dict[str, Any]:
    """Evaluate outer safety envelope E_safe (S1/S2/S3) and continuous rho_safe strictly before AUTO_LAND."""
    meta = json.loads((run_dir / "run_meta.json").read_text(encoding="utf-8"))
    spec = meta["spec"]
    ulgs = sorted(run_dir.rglob("*.ulg"))
    ulog_path = Path(meta["ulog_path"]) if meta.get("ulog_path") and Path(meta["ulog_path"]).exists() else (ulgs[-1] if ulgs else None)
    if ulog_path is None or not ulog_path.exists():
        return {"status": "NO_ULOG", "rho_safe": -1.0, "safe": False}

    u = ULog(str(ulog_path))
    lp = get_ulog_ds(u, "vehicle_local_position")
    att = get_ulog_ds(u, "vehicle_attitude")
    av = get_ulog_ds(u, "vehicle_angular_velocity")
    vs = get_ulog_ds(u, "vehicle_status")
    if lp is None or att is None or av is None or vs is None:
        return {"status": "MISSING_TOPICS", "rho_safe": -1.0, "safe": False}

    get_r_star = _mcnn_ref_evaluator(spec, meta)
    t_sw_s, t_end_s = _mcnn_eval_window_bounds(meta, spec, vs)

    t_lp = lp["timestamp"].astype(np.float64) * 1e-6
    t_att = att["timestamp"].astype(np.float64) * 1e-6
    t_vs = vs["timestamp"].astype(np.float64) * 1e-6
    m_lp = (t_lp >= t_sw_s) & (t_lp <= t_end_s)
    m_att = (t_att >= t_sw_s) & (t_att <= t_end_s)

    if not np.any(m_lp) or not np.any(m_att):
        return {"status": "EMPTY_WINDOW", "rho_safe": -1.0, "safe": False}

    z_w = lp["z"][m_lp].astype(np.float64)
    t_lp_w = t_lp[m_lp]
    h_w = -z_w
    min_h = float(np.min(h_w))
    z_ref_w = np.asarray([get_r_star(float(ti))[0][2] for ti in t_lp_w], dtype=np.float64)
    # NED: z > z_ref means below planned altitude
    max_alt_loss_m = float(max(0.0, float(np.max(z_w - z_ref_w))))

    q1, q2 = att["q[1]"][m_att].astype(np.float64), att["q[2]"][m_att].astype(np.float64)
    tilts = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q1 * q1 + q2 * q2), -1.0, 1.0)))
    max_tilt_deg = float(np.max(tilts))

    crash_idx = np.where(h_w < GROUND_H_LIM_M)[0]
    crash_rel_s = float(t_lp_w[crash_idx[0]] - t_sw_s) if len(crash_idx) else None
    early_stop = meta["events"].get("early_stop_reason")
    landed_disarmed = bool(meta["events"].get("landed_disarmed", False))

    # Check unexpected mode exit during neural segment (only for neural arm, excluding planned double_switch classic gap)
    mode_exit_s = None
    if not is_classic:
        if spec["trajectory"] == "double_switch" and meta["events"].get("t_exit1_cmd_ms") is not None:
            t_ex1 = float(meta["events"]["t_exit1_cmd_ms"]) * 1e-3
            t_sw2 = float(meta["events"].get("t_sw2_cmd_ms", t_ex1 * 1e3 + 1000)) * 1e-3
            seg_masks = [
                (t_vs >= t_sw_s + 0.08) & (t_vs <= min(t_ex1 - 0.05, t_end_s - 0.05)),
                (t_vs >= t_sw2 + 0.08) & (t_vs <= t_end_s - 0.05),
            ]
        else:
            seg_masks = [(t_vs >= t_sw_s + 0.08) & (t_vs <= t_end_s - 0.05)]
        for sm in seg_masks:
            if np.any(sm):
                bad = np.where((vs["nav_state"][sm] != 23) | (vs["arming_state"][sm] != 2))[0]
                if len(bad):
                    mode_exit_s = float(t_vs[sm][bad[0]])
                    break

    rho_s1 = (min_h - GROUND_H_LIM_M) / (NOMINAL_H_M - GROUND_H_LIM_M)
    s1_hard = (crash_rel_s is not None) or (early_stop is not None) or (mode_exit_s is not None) or (not landed_disarmed)
    rho_s2 = 1.0 - max_tilt_deg / MCNN_TILT_LIM_DEG
    rho_s3 = 1.0 - max_alt_loss_m / MCNN_ALT_LOSS_LIM_M
    if s1_hard and min(rho_s1, rho_s2, rho_s3) > 0.0:
        rho_s1 = min(rho_s1, -0.10)
    rho_safe = float(min(rho_s1, rho_s2, rho_s3))

    reasons = []
    if crash_rel_s is not None or early_stop is not None:
        reasons.append("S1_CRASH_OR_EARLY_STOP")
    if mode_exit_s is not None or not landed_disarmed:
        reasons.append("S1_MODE_EXIT_OR_ABORT")
    if max_tilt_deg >= MCNN_TILT_LIM_DEG:
        reasons.append(f"S2_TILT({max_tilt_deg:.1f}deg)")
    if max_alt_loss_m >= MCNN_ALT_LOSS_LIM_M:
        reasons.append(f"S3_ALT_LOSS({max_alt_loss_m:.2f}m)")

    return {
        "status": "OK",
        "t_sw_s": round(t_sw_s, 4),
        "t_end_s": round(t_end_s, 4),
        "min_h_m": round(min_h, 4),
        "max_tilt_deg": round(max_tilt_deg, 3),
        "max_alt_loss_m": round(max_alt_loss_m, 4),
        "crash_rel_s": round(crash_rel_s, 4) if crash_rel_s is not None else None,
        "mode_exit_s": round(mode_exit_s, 4) if mode_exit_s is not None else None,
        "early_stop_reason": early_stop,
        "landed_disarmed": landed_disarmed,
        "rho_s1": round(float(rho_s1), 5),
        "rho_s2": round(float(rho_s2), 5),
        "rho_s3": round(float(rho_s3), 5),
        "rho_safe": round(rho_safe, 5),
        "safe": bool(rho_safe > 0.0),
        "failure_reasons": reasons,
    }


def _decompose_mcnn_segment(
    run_dir: Path,
    u: ULog,
    meta: dict[str, Any],
    policy: McnnPolicy,
    t_sw_s: float,
    eval_end_s: float,
) -> dict[str, Any]:
    """Single-pass telescoping decomposition for one MCNN neural segment returning J_full, J_1s, E_short, S_V, and contracts."""
    spec = meta["spec"]
    lp = get_ulog_ds(u, "vehicle_local_position")
    att = get_ulog_ds(u, "vehicle_attitude")
    av = get_ulog_ds(u, "vehicle_angular_velocity")
    am = get_ulog_ds(u, "actuator_motors")
    nc = get_ulog_ds(u, "neural_control")
    vs = get_ulog_ds(u, "vehicle_status")
    rcs = get_ulog_ds(u, "rate_ctrl_status")
    hte = get_ulog_ds(u, "hover_thrust_estimate")
    assert lp is not None and att is not None and av is not None and am is not None and vs is not None

    eff_params = get_effective_params(u, meta.get("applied_params"))
    thr_mdl_fac = float(eff_params.get("THR_MDL_FAC", 0.8))
    tc_raw = float(eff_params.get("MC_NN_THRST_COEF", 1.5))
    min_rpm = float(eff_params.get("MC_NN_MIN_RPM", 1000.0))
    max_rpm = float(eff_params.get("MC_NN_MAX_RPM", 22000.0))

    nc_max_err = math.nan
    nc_count = 0
    if nc is not None and len(nc["timestamp"]) > 0:
        X_nc = np.stack([nc[f"observation[{k}]"] for k in range(15)], axis=1)
        Y_nc = np.stack([nc[f"network_output[{k}]"] for k in range(4)], axis=1)
        Y_pred = policy.forward_obs(X_nc, tc_raw, min_rpm, max_rpm)
        nc_max_err = float(np.max(np.abs(Y_pred - Y_nc)))
        nc_count = len(X_nc)

    get_r_star = _mcnn_ref_evaluator(spec, meta)

    # Read mcnn_obs.csv rows inside [t_sw_s - 0.02, eval_end_s + 0.02]
    obs_path = run_dir / "mcnn_obs.csv"
    mcnn_rows: list[dict[str, str]] = []
    if obs_path.exists():
        with obs_path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                if row["event"] == "mcnn_pub":
                    ts = float(row["t_us"]) * 1e-6
                    if (t_sw_s - 0.02) <= ts <= (eval_end_s + 0.02):
                        mcnn_rows.append(row)
    if not mcnn_rows:
        return {"status": "NO_NEURAL_PUBLISH"}

    # Read relay_step.csv
    relay_path = run_dir / "relay_step.csv"
    gz_t_us = gz_u_applied = gz_overwritten = gz_hold = None
    if relay_path.exists():
        t_list, w_list, ov_list, h_list = [], [], [], []
        with relay_path.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                t_list.append(int(row["sim_us"]))
                w_list.append([float(row[f"cmd_w{k}"]) for k in range(4)])
                ov_list.append(int(row["overwritten_mcnn_count"]))
                h_list.append(int(row.get("hold_active", 0)))
        if t_list:
            gz_t_us = np.asarray(t_list, dtype=np.int64)
            gz_u_applied = gz_w_to_u(np.asarray(w_list, dtype=np.float64), thr_mdl_fac=thr_mdl_fac)
            gz_overwritten = np.asarray(ov_list, dtype=np.int64)
            gz_hold = np.asarray(h_list, dtype=np.int64)

    t_pub_0_us = int(mcnn_rows[0]["t_us"])
    t_pub_0_s = t_pub_0_us * 1e-6

    t_lp = lp["timestamp"].astype(np.float64) * 1e-6
    t_att = att["timestamp"].astype(np.float64) * 1e-6
    t_av = av["timestamp"].astype(np.float64) * 1e-6
    t_vs = vs["timestamp"].astype(np.float64) * 1e-6

    # Truncate at crash or mode exit inside segment
    m_lp_ev = (t_lp >= t_sw_s) & (t_lp <= eval_end_s)
    h_ev = -lp["z"][m_lp_ev]
    t_seg_end = eval_end_s
    if len(h_ev):
        cidx = np.where(h_ev < GROUND_H_LIM_M)[0]
        if len(cidx):
            t_seg_end = min(t_seg_end, float(t_lp[m_lp_ev][cidx[0]]))
    m_vs_post = (t_vs >= t_pub_0_s + 0.05) & (t_vs <= eval_end_s - 0.05)
    if np.any(m_vs_post):
        bad = np.where((vs["nav_state"][m_vs_post] != 23) | (vs["arming_state"][m_vs_post] != 2))[0]
        if len(bad):
            t_seg_end = min(t_seg_end, float(t_vs[m_vs_post][bad[0]]))

    # Compute S_V over [t_sw_s, t_seg_end]
    vel_lp = np.column_stack([lp["vx"], lp["vy"], lp["vz"]]).astype(np.float64)
    q1_all, q2_all = att["q[1]"].astype(np.float64), att["q[2]"].astype(np.float64)
    tilt_all = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q1_all * q1_all + q2_all * q2_all), -1.0, 1.0)))
    om_av = np.column_stack([av["xyz[0]"], av["xyz[1]"], av["xyz[2]"]]).astype(np.float64)
    sv_info = _compute_sv(
        t_sw_s,
        t_seg_end,
        t_lp,
        vel_lp,
        t_att,
        tilt_all,
        t_av,
        om_av,
        lambda t_s: get_r_star(t_s)[1],
        theta_lim_deg=MCNN_TILT_LIM_DEG,
    )

    # Calibrate ClassicTwinPX4 at t_pub_0 - 4ms
    twin = ClassicTwinPX4(eff_params)
    t_pre_us = t_pub_0_us - 4000
    ilp_pre = max(0, int(np.searchsorted(lp["timestamp"], t_pre_us, side="right")) - 1)
    iatt_pre = max(0, int(np.searchsorted(att["timestamp"], t_pre_us, side="right")) - 1)
    iav_pre = max(0, int(np.searchsorted(av["timestamp"], t_pre_us, side="right")) - 1)
    iam_pre = max(0, int(np.searchsorted(am["timestamp"], t_pre_us, side="right")) - 1)
    pos_pre = np.array([lp["x"][ilp_pre], lp["y"][ilp_pre], lp["z"][ilp_pre]], dtype=np.float64)
    vel_pre = np.array([lp["vx"][ilp_pre], lp["vy"][ilp_pre], lp["vz"][ilp_pre]], dtype=np.float64)
    q_pre = np.array([att[f"q[{k}]"][iatt_pre] for k in range(4)], dtype=np.float64)
    om_pre = np.array([av[f"xyz[{k}]"][iav_pre] for k in range(3)], dtype=np.float64)
    u_pre = np.array([am[f"control[{k}]"][iam_pre] for k in range(4)], dtype=np.float64)
    ri_pre = None
    if rcs is not None and len(rcs["timestamp"]) > 0:
        ircs = max(0, int(np.searchsorted(rcs["timestamp"], t_pre_us, side="right")) - 1)
        ri_pre = np.array([rcs["rollspeed_integ"][ircs], rcs["pitchspeed_integ"][ircs], rcs["yawspeed_integ"][ircs]], dtype=np.float64)
    ht_pre = None
    if hte is not None and len(hte["timestamp"]) > 0:
        iht = max(0, int(np.searchsorted(hte["timestamp"], t_pre_us, side="right")) - 1)
        ht_pre = float(hte["hover_thrust"][iht])
    rp_pre, rv_pre, ra_pre, ry_pre = get_r_star(t_pre_us * 1e-6)
    twin.calibrate_mixer_and_trim(
        pos_pre, vel_pre, q_pre, om_pre, rp_pre, rv_pre, ra_pre, ry_pre, u_pre, rate_int_pre=ri_pre, hover_thr_pre=ht_pre
    )

    t_steps, du_deliv, du_deliv_bus, du_ref, du_hist, du_pol = [], [], [], [], [], []
    infer_errs, tele_res, ref_pos_errs, large_deliv_flags = [], [], [], []
    dual_pub_overwrite_steps = 0
    t_am_us = am["timestamp"].astype(np.int64)
    u_am = np.stack([am[f"control[{k}]"].astype(np.float64) for k in range(4)], axis=1)

    t_full_end = min(t_pub_0_s + 4.0, t_seg_end)
    for row in mcnn_rows:
        t_us = int(row["t_us"])
        t_s = t_us * 1e-6
        if t_s < t_pub_0_s - 1e-6 or t_s > t_full_end + 1e-6:
            continue
        pos = np.array([float(row["pos_x"]), float(row["pos_y"]), float(row["pos_z"])], dtype=np.float64)
        sp_hat = np.array([float(row["sp_x"]), float(row["sp_y"]), float(row["sp_z"])], dtype=np.float64)
        u_pub_n = np.array([float(row[f"v{k}"]) for k in range(4)], dtype=np.float64)

        j_lp = np.where((lp["timestamp"] <= t_us) & (lp["timestamp"] >= t_us - 24000))[0]
        if len(j_lp) == 0:
            ilp = max(0, int(np.searchsorted(lp["timestamp"], t_us, side="right")) - 1)
        else:
            ilp = int(min(j_lp, key=lambda j: abs(lp["x"][j] - pos[0]) + abs(lp["y"][j] - pos[1]) + abs(lp["z"][j] - pos[2])))
        vel = np.array([lp["vx"][ilp], lp["vy"][ilp], lp["vz"][ilp]], dtype=np.float64)

        iav_r = max(0, int(np.searchsorted(av["timestamp"], t_us, side="right")) - 1)
        iav_l = max(0, iav_r - 1)
        iatt_r = max(0, int(np.searchsorted(att["timestamp"], t_us, side="right")) - 1)
        iatt_l = max(0, int(np.searchsorted(att["timestamp"], t_us, side="left")) - 1)

        best_err = 1e9
        best_u_hat = best_q = best_om = None
        for ia_idx in dict.fromkeys([iatt_l, iatt_r]):
            q_c = np.array([att[f"q[{k}]"][ia_idx] for k in range(4)], dtype=np.float64)
            for iv_idx in dict.fromkeys([iav_r, iav_l]):
                om_c = np.array([av[f"xyz[{k}]"][iv_idx] for k in range(3)], dtype=np.float64)
                obs_hat = policy.build_input(pos, sp_hat, vel, q_c, om_c)
                u_c = policy.forward_obs(obs_hat, tc_raw, min_rpm, max_rpm).astype(np.float64)
                err = float(np.max(np.abs(u_c - u_pub_n)))
                if err < best_err:
                    best_err = err
                    best_u_hat, best_q, best_om = u_c, q_c, om_c
                if best_err < 5e-6:
                    break
            if best_err < 5e-6:
                break
        assert best_u_hat is not None and best_q is not None and best_om is not None
        infer_errs.append(best_err)

        r_pos, r_vel, r_acc, r_yaw = get_r_star(t_s)
        ref_pos_errs.append(float(np.linalg.norm(sp_hat - r_pos)))

        obs_star = policy.build_input(pos, r_pos, vel, best_q, best_om)
        u_ref_clean = policy.forward_obs(obs_star, tc_raw, min_rpm, max_rpm).astype(np.float64)
        d_ref = best_u_hat - u_ref_clean
        d_hist = np.zeros(4, dtype=np.float64)
        u_c_star = twin.eval(pos, vel, best_q, best_om, r_pos, r_vel, r_acc, r_yaw)
        d_pol = u_ref_clean - u_c_star

        iam_in = np.where((t_am_us >= t_us) & (t_am_us < t_us + 4000))[0]
        u_bus = u_am[iam_in[-1]] if len(iam_in) else u_am[max(0, int(np.searchsorted(t_am_us, t_us, side="right")) - 1)]
        d_bus = u_bus - u_pub_n
        if float(np.max(np.abs(d_bus))) > 1e-3:
            dual_pub_overwrite_steps += 1

        if gz_t_us is not None and gz_u_applied is not None:
            igz_slot = max(0, int(np.searchsorted(gz_t_us, t_us + 4000, side="right")) - 1)
            u_app_slot = gz_u_applied[igz_slot]
        else:
            u_app_slot = u_bus
        d_deliv = u_app_slot - u_pub_n
        large_deliv_flags.append(float(np.max(np.abs(d_deliv))) > 0.05)

        lhs = u_app_slot - u_c_star
        rhs = d_deliv + d_ref + d_hist + d_pol
        tele_res.append(float(np.max(np.abs(lhs - rhs))))

        t_steps.append(t_s)
        du_deliv.append(d_deliv)
        du_deliv_bus.append(d_bus)
        du_ref.append(d_ref)
        du_hist.append(d_hist)
        du_pol.append(d_pol)

    t_arr = np.asarray(t_steps, dtype=np.float64)
    s_pol = _integrate_j_and_e(t_arr, np.asarray(du_pol, dtype=np.float64), t_pub_0_s, 1.0)
    s_hist = _integrate_j_and_e(t_arr, np.asarray(du_hist, dtype=np.float64), t_pub_0_s, 1.0)
    s_ref = _integrate_j_and_e(t_arr, np.asarray(du_ref, dtype=np.float64), t_pub_0_s, 1.0)
    s_del = _integrate_j_and_e(t_arr, np.asarray(du_deliv, dtype=np.float64), t_pub_0_s, 1.0)
    s_bus = _integrate_j_and_e(t_arr, np.asarray(du_deliv_bus, dtype=np.float64), t_pub_0_s, 1.0)

    # Delivery hold duration from relay_step.csv inside [t_pub_0, t_full_end]
    max_hold_ms = 0.0
    if gz_t_us is not None and gz_hold is not None:
        mg = (gz_t_us >= t_pub_0_us) & (gz_t_us <= int(t_full_end * 1e6))
        if np.any(mg):
            max_hold_ms = float(_max_consecutive_true(gz_hold[mg] > 0) * 4.0)
    max_consec_deliv = _max_consecutive_true(np.asarray(large_deliv_flags, dtype=bool))
    max_ref_pos_err = float(max(ref_pos_errs)) if ref_pos_errs else 0.0

    return {
        "status": "OK",
        "J_full": {
            "T1": round(s_pol["J_full"], 6),
            "T2": round(s_hist["J_full"], 6),
            "T3": round(s_ref["J_full"], 6),
            "T4": round(max(s_del["J_full"], s_bus["J_full"]), 6),
        },
        "J_1s": {
            "T1": round(s_pol["J_1s"], 6),
            "T2": round(s_hist["J_1s"], 6),
            "T3": round(s_ref["J_1s"], 6),
            "T4": round(max(s_del["J_1s"], s_bus["J_1s"]), 6),
        },
        "E_short": {
            "T1": round(s_pol["E_short"], 6),
            "T2": round(s_hist["E_short"], 6),
            "T3": round(s_ref["E_short"], 6),
            "T4": round(max(s_del["E_short"], s_bus["E_short"]), 6),
        },
        "S_V": sv_info["S_V"],
        "sv_detail": sv_info,
        "contracts": {
            "phi2": False,  # stateless MLP
            "phi3": bool(max_ref_pos_err > 0.15),
            "phi4": bool((max_hold_ms > 12.0) or (max_consec_deliv >= 3)),
            "max_ref_pos_err_m": round(max_ref_pos_err, 4),
            "max_deliv_hold_ms": round(max_hold_ms, 2),
            "max_consec_large_deliv": int(max_consec_deliv),
            "dual_pub_overwrite_steps": int(dual_pub_overwrite_steps),
            "gz_overwritten_mcnn_max": int(np.max(gz_overwritten)) if gz_overwritten is not None and len(gz_overwritten) else 0,
        },
        "verification": {
            "neural_control_topic_rows": nc_count,
            "neural_control_max_abs_err": float(nc_max_err) if math.isfinite(nc_max_err) else None,
            "obs250hz_median_abs_err": float(np.median(infer_errs)) if infer_errs else None,
            "telescoping_max_residual": float(np.max(tele_res)) if tele_res else None,
            "steps_full": len(t_steps),
        },
    }


def evaluate_mcnn_neural_run(run_dir: Path, policy: McnnPolicy) -> dict[str, Any]:
    """Full single-pass evaluation of an MCNN neural run (handles double_switch seamlessly)."""
    meta = json.loads((run_dir / "run_meta.json").read_text(encoding="utf-8"))
    spec = meta["spec"]
    phys = evaluate_mcnn_physical_safety(run_dir, is_classic=False)
    if phys.get("status") != "OK":
        return {"status": phys.get("status", "ERROR"), "physical": phys}

    ulgs = sorted(run_dir.rglob("*.ulg"))
    ulog_path = Path(meta["ulog_path"]) if meta.get("ulog_path") and Path(meta["ulog_path"]).exists() else ulgs[-1]
    u = ULog(str(ulog_path))

    if spec["trajectory"] == "double_switch" and meta["events"].get("t_exit1_cmd_ms") is not None:
        t_sw1 = float(meta["events"]["t_sw1_cmd_ms"]) * 1e-3
        t_ex1 = float(meta["events"]["t_exit1_cmd_ms"]) * 1e-3
        d1 = _decompose_mcnn_segment(run_dir, u, meta, policy, t_sw1, min(t_ex1 - 0.03, phys["t_end_s"]))
        if meta["events"].get("t_sw2_cmd_ms") is not None:
            t_sw2 = float(meta["events"]["t_sw2_cmd_ms"]) * 1e-3
            d2 = _decompose_mcnn_segment(run_dir, u, meta, policy, t_sw2, phys["t_end_s"])
            if d1.get("status") == "OK" and d2.get("status") == "OK":
                for grp in ("J_full", "J_1s", "E_short"):
                    for k in ("T1", "T2", "T3", "T4"):
                        d1[grp][k] = max(d1[grp][k], d2[grp][k])
                d1["S_V"] = max(d1["S_V"], d2["S_V"])
                d1["contracts"]["phi3"] = d1["contracts"]["phi3"] or d2["contracts"]["phi3"]
                d1["contracts"]["phi4"] = d1["contracts"]["phi4"] or d2["contracts"]["phi4"]
                d1["contracts"]["max_ref_pos_err_m"] = max(d1["contracts"]["max_ref_pos_err_m"], d2["contracts"]["max_ref_pos_err_m"])
                d1["contracts"]["max_deliv_hold_ms"] = max(d1["contracts"]["max_deliv_hold_ms"], d2["contracts"]["max_deliv_hold_ms"])
                d1["contracts"]["max_consec_large_deliv"] = max(d1["contracts"]["max_consec_large_deliv"], d2["contracts"]["max_consec_large_deliv"])
                d1["contracts"]["dual_pub_overwrite_steps"] += d2["contracts"]["dual_pub_overwrite_steps"]
                dec = d1
            elif d2.get("status") == "OK":
                dec = d2
            else:
                dec = d1
        else:
            dec = d1
    else:
        dec = _decompose_mcnn_segment(run_dir, u, meta, policy, phys["t_sw_s"], phys["t_end_s"])

    if dec.get("status") != "OK":
        return {"status": dec.get("status", "ERROR"), "physical": phys}

    return {"status": "OK", "physical": phys, "v3_metrics": dec}


# =============================================================================
# 2. PX4 RAPTOR: Exact Single-Pass Metrics + Formal Oracle
# =============================================================================


def _raptor_eval_window_bounds(flight_dir: Path, d: dict[str, Any]) -> tuple[float, float]:
    evs = [json.loads(x) for x in (flight_dir / "events.jsonl").read_text(encoding="utf-8").splitlines() if x.strip()]
    att = d["vehicle_attitude"]
    vs = d["vehicle_status"]
    t_vs = vs["timestamp"].astype(np.float64) * 1e-6

    t_sw_us = next((int(e["end_bound_px4_us"]) for e in evs if e.get("event") == "handover_requested"), None)
    if t_sw_us is None:
        mem = d.get("research_memory")
        if mem is not None:
            ent = np.flatnonzero((mem["kind"] == 2) & (mem["active"] > 0))
            if len(ent):
                t_sw_us = int(mem["timestamp"][ent[0]])
    if t_sw_us is None:
        t_sw_us = int(att["timestamp"][0])
    t_sw_s = t_sw_us * 1e-6

    t_sub_end_us = next((int(e["end_bound_px4_us"]) for e in evs if e.get("event") == "explore_subject_finished"), None)
    t_end_s = (t_sub_end_us * 1e-6) if t_sub_end_us is not None else float(att["timestamp"][-1]) * 1e-6

    # Strict pre-AUTO_LAND truncation (`nav_state == 18`):
    # - If normal completion reached `explore_subject_finished`, stay strictly before planned AUTO_LAND (-0.05s).
    # - If safety-aborted before `explore_subject_finished`, truncate right at AUTO_LAND entry (no -0.05s rollback
    #   that could hide the exact peak tick that triggered the safety abort).
    land_idx = np.where((t_vs > t_sw_s + 0.1) & (vs["nav_state"] == 18))[0]
    if len(land_idx):
        margin_s = 0.05 if t_sub_end_us is not None else 0.0
        t_end_s = min(t_end_s, float(t_vs[land_idx[0]]) - margin_s)
    # Also stop if disarmed
    disarm_idx = np.where((t_vs > t_sw_s + 0.1) & (vs["arming_state"] != 2))[0]
    if len(disarm_idx):
        t_end_s = min(t_end_s, float(t_vs[disarm_idx[0]]) - 0.02)

    t_end_s = max(t_sw_s + 0.02, t_end_s)
    return t_sw_s, t_end_s


def evaluate_raptor_physical_safety(flight_dir: Path, run_res: dict[str, Any] | None = None) -> dict[str, Any]:
    """Evaluate outer safety envelope E_safe (S1/S2/S3) and continuous rho_safe strictly before AUTO_LAND."""
    ulog_path = flight_dir / "flight.ulg"
    if not ulog_path.exists():
        return {"status": "NO_ULOG", "rho_safe": -1.0, "safe": False}
    if run_res is None and (flight_dir / "run_result.json").exists():
        run_res = json.loads((flight_dir / "run_result.json").read_text(encoding="utf-8"))
    run_res = run_res or {}

    u = ULog(str(ulog_path))
    d = {z.name: z.data for z in u.data_list if z.multi_id == 0}
    lp = d.get("vehicle_local_position")
    att = d.get("vehicle_attitude")
    av = d.get("vehicle_angular_velocity")
    vs = d.get("vehicle_status")
    tsp = d.get("trajectory_setpoint")
    if lp is None or att is None or av is None or vs is None:
        return {"status": "MISSING_TOPICS", "rho_safe": -1.0, "safe": False}

    t_sw_s, t_end_s = _raptor_eval_window_bounds(flight_dir, d)
    analytic_ref = _load_raptor_analytic_ref(flight_dir, tsp=tsp)
    ref_stream = _load_raptor_reference_stream(flight_dir) if analytic_ref is None else None

    def get_r_star(t_us: int) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        if analytic_ref is not None:
            return analytic_ref(t_us)
        if ref_stream is not None:
            ts_r, ps_r, vs_r, as_r, ys_r = ref_stream
            idx = max(0, int(np.searchsorted(ts_r, float(t_us), side="right")) - 1)
            return ps_r[idx], vs_r[idx], as_r[idx], float(ys_r[idx])
        ilp = max(0, int(np.searchsorted(lp["timestamp"], t_us, side="right")) - 1)
        return np.array([lp["x"][ilp], lp["y"][ilp], lp["z"][ilp]]), np.zeros(3), np.zeros(3), 0.0

    t_lp = lp["timestamp"].astype(np.float64) * 1e-6
    t_att = att["timestamp"].astype(np.float64) * 1e-6
    t_av = av["timestamp"].astype(np.float64) * 1e-6
    m_lp = (t_lp >= t_sw_s) & (t_lp <= t_end_s)
    m_att = (t_att >= t_sw_s) & (t_att <= t_end_s)
    m_av = (t_av >= t_sw_s) & (t_av <= t_end_s)

    if not np.any(m_lp) or not np.any(m_att):
        return {"status": "EMPTY_WINDOW", "rho_safe": -1.0, "safe": False}

    x_w = lp["x"][m_lp].astype(np.float64)
    y_w = lp["y"][m_lp].astype(np.float64)
    z_w = lp["z"][m_lp].astype(np.float64)
    t_lp_us_w = lp["timestamp"][m_lp].astype(np.int64)
    h_w = -z_w
    min_h = float(np.min(h_w))
    max_h = float(np.max(h_w))
    max_rad = float(np.max(np.hypot(x_w, y_w)))

    z_ref_w = np.asarray([get_r_star(int(tu))[0][2] for tu in t_lp_us_w], dtype=np.float64)
    # NED: z > z_ref means below planned altitude
    max_alt_loss_m = float(max(0.0, float(np.max(z_w - z_ref_w))))

    q1, q2 = att["q[1]"][m_att].astype(np.float64), att["q[2]"][m_att].astype(np.float64)
    tilts = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q1 * q1 + q2 * q2), -1.0, 1.0)))
    max_tilt_deg = float(np.max(tilts))

    if np.any(m_av):
        max_rate = float(
            np.max(
                np.maximum(
                    np.abs(av["xyz[0]"][m_av]),
                    np.maximum(np.abs(av["xyz[1]"][m_av]), np.abs(av["xyz[2]"][m_av])),
                )
            )
        )
    else:
        max_rate = 0.0

    rho_gnd = (min_h - GROUND_H_LIM_M) / (NOMINAL_H_M - GROUND_H_LIM_M)
    rho_s1 = float(rho_gnd)
    rho_s2 = float(1.0 - max_tilt_deg / RAPTOR_TILT_LIM_DEG)
    rho_s3 = float(1.0 - max_alt_loss_m / RAPTOR_ALT_LOSS_LIM_M)

    abort_reason = run_res.get("safety_abort_reason")
    s1_hard = (
        (abort_reason is not None)
        or (min_h < GROUND_H_LIM_M)
        or (max_rad > RAPTOR_RADIUS_LIM_M)
        or (max_h > RAPTOR_ALT_MAX_LIM_M)
        or (max_rate > RAPTOR_RATE_LIM_RAD_S)
    )
    if s1_hard and min(rho_s1, rho_s2, rho_s3) > 0.0:
        rho_s1 = min(rho_s1, -0.10)
    rho_safe = float(min(rho_s1, rho_s2, rho_s3))

    reasons = []
    if abort_reason:
        reasons.append(str(abort_reason))
    if min_h < GROUND_H_LIM_M:
        reasons.append(f"S1_GROUND_IMPACT(h={min_h:.2f}m)")
    if max_rad > RAPTOR_RADIUS_LIM_M:
        reasons.append(f"S1_RADIUS({max_rad:.2f}m)")
    if max_h > RAPTOR_ALT_MAX_LIM_M:
        reasons.append(f"S1_CEILING({max_h:.2f}m)")
    if max_rate > RAPTOR_RATE_LIM_RAD_S:
        reasons.append(f"S1_RATE({max_rate:.2f}rad/s)")
    if max_tilt_deg >= RAPTOR_TILT_LIM_DEG:
        reasons.append(f"S2_TILT({max_tilt_deg:.1f}deg)")
    if max_alt_loss_m >= RAPTOR_ALT_LOSS_LIM_M:
        reasons.append(f"S3_ALT_LOSS({max_alt_loss_m:.2f}m)")

    return {
        "status": "OK",
        "t_sw_s": round(t_sw_s, 4),
        "t_end_s": round(t_end_s, 4),
        "min_h_m": round(min_h, 4),
        "max_h_m": round(max_h, 4),
        "max_radius_m": round(max_rad, 4),
        "max_rate_rad_s": round(max_rate, 4),
        "max_tilt_deg": round(max_tilt_deg, 3),
        "max_alt_loss_m": round(max_alt_loss_m, 4),
        "safety_abort_reason": abort_reason,
        "rho_s1": round(rho_s1, 5),
        "rho_s2": round(rho_s2, 5),
        "rho_s3": round(rho_s3, 5),
        "rho_safe": round(rho_safe, 5),
        "safe": bool(rho_safe > 0.0),
        "failure_reasons": reasons,
    }


def _decompose_raptor_segment(
    flight_dir: Path,
    u: ULog,
    d: dict[str, Any],
    policy: RaptorPolicy,
    switch_index: int = 0,
    t_full_s: float = 3.5,
) -> dict[str, Any]:
    """Single-pass telescoping decomposition for one RAPTOR switch returning J_full, J_1s, E_short, S_V, and contracts."""
    mem = d.get("research_memory")
    p11 = d.get("research_p11")
    act = d.get("research_actuator")
    tim = d.get("research_timing")
    lp = d["vehicle_local_position"]
    att = d["vehicle_attitude"]
    av = d["vehicle_angular_velocity"]
    vs = d["vehicle_status"]
    rcs = d.get("rate_ctrl_status")
    hte = d.get("hover_thrust_estimate")
    tsp = d.get("trajectory_setpoint")

    if mem is None or act is None or tim is None:
        return {"status": "MISSING_RESEARCH_TOPICS"}

    entry_idxs = np.flatnonzero((mem["kind"] == 2) & (mem["active"] > 0))
    mi: int | None = None
    if len(entry_idxs) > switch_index:
        mi = int(entry_idxs[switch_index])
        t_entry_us = int(mem["timestamp"][mi])
    else:
        act_src = p11 if (p11 is not None and len(p11["timestamp"]) > 0) else mem
        a_arr = (act_src["active"] > 0).astype(np.int8)
        edges = np.flatnonzero((a_arr[1:] == 1) & (a_arr[:-1] == 0)) + 1
        if len(edges) == 0 and len(a_arr) > 0 and a_arr[0] == 1:
            edges = np.array([0])
        if len(edges) <= switch_index:
            return {"status": "NO_ENTRY_EVENT"}
        t_entry_us = int(act_src["timestamp"][int(edges[switch_index])])

    analytic_ref = _load_raptor_analytic_ref(flight_dir, tsp=tsp)
    ref_stream = _load_raptor_reference_stream(flight_dir) if analytic_ref is None else None

    def get_r_star(t_us: int) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
        if analytic_ref is not None:
            return analytic_ref(t_us)
        if ref_stream is not None:
            ts_r, ps_r, vs_r, as_r, ys_r = ref_stream
            idx = max(0, int(np.searchsorted(ts_r, float(t_us), side="right")) - 1)
            return ps_r[idx], vs_r[idx], as_r[idx], float(ys_r[idx])
        ilp = max(0, int(np.searchsorted(lp["timestamp"], t_us, side="right")) - 1)
        return np.array([lp["x"][ilp], lp["y"][ilp], lp["z"][ilp]]), np.zeros(3), np.zeros(3), 0.0

    # Offline teacher-forcing warm-up of h* before t_entry_us
    h_star = np.zeros(16, dtype=np.float64)
    prev_a_star = np.zeros(4, dtype=np.float64)
    act_classic_mask = act["owner"] == 2
    t_act_c = act["actuator_timestamp"][act_classic_mask]
    u_act_c = np.stack([act[f"control[{k}]"][act_classic_mask].astype(np.float64) for k in range(4)], axis=1)

    armed_ts = vs["timestamp"][vs["arming_state"] == 2]
    t_arm0 = int(armed_ts[0]) if len(armed_ts) else 0
    step_mask_pre = (mem["kind"] == 1) & (mem["native_step"] > 0) & (mem["timestamp"] >= t_arm0) & (mem["timestamp"] < t_entry_us)
    for k in np.flatnonzero(step_mask_pre):
        tk = int(mem["timestamp"][k])
        obs_k = np.array([mem[f"policy_input[{j}]"][k] for j in range(22)], dtype=np.float64)
        if len(t_act_c) > 0:
            ic = max(0, int(np.searchsorted(t_act_c, tk, side="right")) - 1)
            a_c = policy.motor_to_action(u_act_c[ic])
            obs_k[18:22] = a_c
            prev_a_star = a_c
        _, _, h_star = policy.step(obs_k, h_star)
    if len(t_act_c) > 0:
        ic_entry = max(0, int(np.searchsorted(t_act_c, t_entry_us, side="right")) - 1)
        prev_a_star = policy.motor_to_action(u_act_c[ic_entry])

    # Load Gazebo motor traces
    gz_motors: dict[int, np.ndarray] = {}
    gz_dir = flight_dir / "gz-motor"
    if gz_dir.is_dir():
        for m_i in range(4):
            mp = gz_dir / f"motor-{m_i}.bin"
            if mp.exists():
                _, rows = read_raptor_gz_motor(mp)
                gz_motors[m_i] = rows
    eff_params = get_effective_params(u)
    thr_mdl_fac = float(eff_params.get("THR_MDL_FAC", 0.0))

    use_p11 = p11 is not None and len(p11["timestamp"]) > 0 and np.any((p11["timestamp"] >= t_entry_us) & (p11["active"] > 0))

    # Segment end (exit from RAPTOR nav_state or disarm)
    i_nav = max(0, int(np.searchsorted(vs["timestamp"], t_entry_us + 20_000, side="right")) - 1)
    nav_raptor = vs["nav_state"][i_nav]
    act_vs_post = np.flatnonzero((vs["timestamp"] > t_entry_us + 50_000) & ((vs["nav_state"] != nav_raptor) | (vs["arming_state"] != 2)))
    t_seg_end_us = int(vs["timestamp"][act_vs_post[0]]) if len(act_vs_post) > 0 else int(att["timestamp"][-1])
    t_full_end_us = min(t_entry_us + int(round(t_full_s * 1e6)), t_seg_end_us)

    # S_V over [t_entry_s, t_seg_end_s]
    t_lp = lp["timestamp"].astype(np.float64) * 1e-6
    t_att = att["timestamp"].astype(np.float64) * 1e-6
    t_av = av["timestamp"].astype(np.float64) * 1e-6
    vel_lp = np.column_stack([lp["vx"], lp["vy"], lp["vz"]]).astype(np.float64)
    q1_all, q2_all = att["q[1]"].astype(np.float64), att["q[2]"].astype(np.float64)
    tilt_all = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (q1_all * q1_all + q2_all * q2_all), -1.0, 1.0)))
    om_av = np.column_stack([av["xyz[0]"], av["xyz[1]"], av["xyz[2]"]]).astype(np.float64)
    sv_info = _compute_sv(
        t_entry_us * 1e-6,
        t_seg_end_us * 1e-6,
        t_lp,
        vel_lp,
        t_att,
        tilt_all,
        t_av,
        om_av,
        lambda t_s: get_r_star(int(round(t_s * 1e6)))[1],
        theta_lim_deg=RAPTOR_TILT_LIM_DEG,
    )

    # Calibrate ClassicTwinPX4 right before t_entry_us
    twin = ClassicTwinPX4(eff_params)
    t_pre_us = t_entry_us - 4000
    ilp_pre = max(0, int(np.searchsorted(lp["timestamp"], t_pre_us, side="right")) - 1)
    iatt_pre = max(0, int(np.searchsorted(att["timestamp"], t_pre_us, side="right")) - 1)
    iav_pre = max(0, int(np.searchsorted(av["timestamp"], t_pre_us, side="right")) - 1)
    pos_pre = np.array([lp["x"][ilp_pre], lp["y"][ilp_pre], lp["z"][ilp_pre]], dtype=np.float64)
    vel_pre = np.array([lp["vx"][ilp_pre], lp["vy"][ilp_pre], lp["vz"][ilp_pre]], dtype=np.float64)
    q_pre = np.array([att[f"q[{k}]"][iatt_pre] for k in range(4)], dtype=np.float64)
    om_pre = np.array([av[f"xyz[{k}]"][iav_pre] for k in range(3)], dtype=np.float64)
    u_pre = u_act_c[max(0, int(np.searchsorted(t_act_c, t_pre_us, side="right")) - 1)] if len(t_act_c) else np.full(4, 0.56)
    ri_pre = None
    if rcs is not None and len(rcs["timestamp"]) > 0:
        ircs = max(0, int(np.searchsorted(rcs["timestamp"], t_pre_us, side="right")) - 1)
        ri_pre = np.array([rcs["rollspeed_integ"][ircs], rcs["pitchspeed_integ"][ircs], rcs["yawspeed_integ"][ircs]], dtype=np.float64)
    ht_pre = None
    if hte is not None and len(hte["timestamp"]) > 0:
        iht = max(0, int(np.searchsorted(hte["timestamp"], t_pre_us, side="right")) - 1)
        ht_pre = float(hte["hover_thrust"][iht])
    rp_pre, rv_pre, ra_pre, ry_pre = get_r_star(t_pre_us)
    twin.calibrate_mixer_and_trim(pos_pre, vel_pre, q_pre, om_pre, rp_pre, rv_pre, ra_pre, ry_pre, u_pre, rate_int_pre=ri_pre, hover_thr_pre=ht_pre)

    t_act_all = act["actuator_timestamp"].astype(np.int64)
    u_act_all = np.stack([act[f"control[{k}]"].astype(np.float64) for k in range(4)], axis=1)

    tim_idxs = np.flatnonzero(
        (tim["timestamp"] >= t_entry_us)
        & (tim["timestamp"] <= t_full_end_us)
        & (tim["active"] > 0)
        & (tim["control_step"] > 0)
    )
    if len(tim_idxs) == 0:
        return {"status": "NO_ACTIVE_STEPS"}

    p11_ts = p11["timestamp"].astype(np.int64) if use_p11 else np.array([], dtype=np.int64)
    mem_step_idxs = np.flatnonzero(mem["kind"] == 1)
    mem_ts = mem["timestamp"][mem_step_idxs].astype(np.int64)

    if mi is not None:
        h_act_committed = np.array([mem[f"gru[{j}]"][mi] for j in range(16)], dtype=np.float64)
    elif use_p11:
        ip0 = min(int(np.searchsorted(p11_ts, t_entry_us)), len(p11_ts) - 1)
        h_act_committed = np.array([p11[f"gru_before[{j}]"][ip0] for j in range(16)], dtype=np.float64)
    else:
        h_act_committed = np.zeros(16, dtype=np.float64)
    h_star_committed = h_star.copy()
    gru_entry_diff_l2 = float(np.linalg.norm(h_act_committed - h_star_committed))

    t_steps, du_deliv, du_ref, du_hist, du_pol = [], [], [], [], []
    infer_errs, tele_res = [], []
    ref_pos_errs, ref_vel_errs, stale_flags = [], [], []
    ref_viol_flags, post_settle_deliv_flags = [], []

    for ti in tim_idxs:
        t_us = int(tim["timestamp"][ti])
        t_s = t_us * 1e-6
        is_native = bool(tim["native_step"][ti] > 0)
        raw_logged = np.array([tim[f"action[{j}]"][ti] for j in range(4)], dtype=np.float64)
        u_pub_n = (np.clip(raw_logged, -1.0, 1.0)[[0, 2, 3, 1]] + 1.0) * 0.5

        obs_hat = None
        pos = vel = q_cur = om_cur = None
        h_before = h_act_committed.copy()
        prev_a_act = None
        tgt_pos = tgt_vel = None
        is_stale = False

        if use_p11:
            ip = int(np.searchsorted(p11_ts, t_us))
            if ip < len(p11_ts) and p11_ts[ip] == t_us:
                obs_hat = np.array([p11[f"policy_input[{j}]"][ip] for j in range(22)], dtype=np.float64)
                h_before = np.array([p11[f"gru_before[{j}]"][ip] for j in range(16)], dtype=np.float64)
                pos = np.array([p11[f"position[{j}]"][ip] for j in range(3)], dtype=np.float64)
                vel = np.array([p11[f"velocity[{j}]"][ip] for j in range(3)], dtype=np.float64)
                q_cur = np.array([p11[f"attitude[{j}]"][ip] for j in range(4)], dtype=np.float64)
                om_cur = np.array([p11[f"angular_velocity[{j}]"][ip] for j in range(3)], dtype=np.float64)
                tgt_pos = np.array([p11[f"network_target_position[{j}]"][ip] for j in range(3)], dtype=np.float64)
                tgt_vel = np.array([p11[f"network_target_velocity[{j}]"][ip] for j in range(3)], dtype=np.float64)
                is_stale = bool(p11["stale"][ip] > 0)
                prev_a_act = obs_hat[18:22].copy()

        if obs_hat is None:
            im_pos = int(np.searchsorted(mem_ts, t_us))
            if im_pos < len(mem_ts) and mem_ts[im_pos] == t_us:
                im = int(mem_step_idxs[im_pos])
                obs_hat = np.array([mem[f"policy_input[{j}]"][im] for j in range(22)], dtype=np.float64)
                prev_a_act = obs_hat[18:22].copy()
                ilp = max(0, int(np.searchsorted(lp["timestamp"], t_us, side="right")) - 1)
                iatt = max(0, int(np.searchsorted(att["timestamp"], t_us, side="right")) - 1)
                iav = max(0, int(np.searchsorted(av["timestamp"], t_us, side="right")) - 1)
                pos = np.array([lp["x"][ilp], lp["y"][ilp], lp["z"][ilp]], dtype=np.float64)
                vel = np.array([lp["vx"][ilp], lp["vy"][ilp], lp["vz"][ilp]], dtype=np.float64)
                q_cur = np.array([att[f"q[{k}]"][iatt] for k in range(4)], dtype=np.float64)
                om_cur = np.array([av[f"xyz[{k}]"][iav] for k in range(3)], dtype=np.float64)
            else:
                continue

        u_hat, _, h_act_next = policy.step(obs_hat, h_before)
        if is_native:
            h_act_committed = h_act_next
        infer_errs.append(float(np.max(np.abs(u_hat - u_pub_n))))

        r_pos, r_vel, r_acc, r_yaw = get_r_star(t_us)
        p_err = float(np.linalg.norm(tgt_pos - r_pos)) if (tgt_pos is not None and np.all(np.isfinite(tgt_pos))) else 0.0
        v_err = float(np.linalg.norm(tgt_vel - r_vel)) if (tgt_vel is not None and np.all(np.isfinite(tgt_vel))) else 0.0
        if t_us >= t_entry_us + 25_000:
            ref_pos_errs.append(p_err)
            ref_vel_errs.append(v_err)
            ref_viol_flags.append(bool(is_stale or (p_err > 0.15) or (v_err > 0.35)))
        stale_flags.append(is_stale)

        obs_star_act = policy.build_input(pos, vel, q_cur, om_cur, r_pos, r_vel, r_yaw, prev_a_act)
        u_ref_clean, _, _ = policy.step(obs_star_act, h_before)
        d_ref = u_hat - u_ref_clean

        obs_star_hist = policy.build_input(pos, vel, q_cur, om_cur, r_pos, r_vel, r_yaw, prev_a_star)
        u_hist_clean, raw_star_clean, h_star_next = policy.step(obs_star_hist, h_star_committed)
        if is_native:
            h_star_committed = h_star_next
        prev_a_star = raw_star_clean.copy()
        d_hist = u_ref_clean - u_hist_clean

        u_c_star = twin.eval(pos, vel, q_cur, om_cur, r_pos, r_vel, r_acc, r_yaw)
        d_pol = u_hist_clean - u_c_star

        t_pub_sim_us = int(tim["actuator_publish_sim_us"][ti]) if tim["actuator_published"][ti] > 0 else t_us
        if len(gz_motors) == 4:
            u_app_slot = np.zeros(4, dtype=np.float64)
            for m_i in range(4):
                rows = gz_motors[m_i]
                sim_arr = rows["sim_us"].astype(np.int64)
                ig_slot = max(0, int(np.searchsorted(sim_arr, t_pub_sim_us + 4000, side="right")) - 1)
                u_app_slot[m_i] = float(gz_w_to_u(rows["ref_motor_input"][ig_slot], thr_mdl_fac=thr_mdl_fac))
        else:
            ia_slot = max(0, int(np.searchsorted(t_act_all, t_pub_sim_us + 2000, side="right")) - 1)
            u_app_slot = u_act_all[ia_slot]
        d_deliv = u_app_slot - u_pub_n
        if (t_us >= t_entry_us + 20_000) and (t_us <= t_seg_end_us - 20_000):
            post_settle_deliv_flags.append(float(np.max(np.abs(d_deliv))) > 0.08)

        lhs = u_app_slot - u_c_star
        rhs = d_deliv + d_ref + d_hist + d_pol
        tele_res.append(float(np.max(np.abs(lhs - rhs))))

        t_steps.append(t_s)
        du_deliv.append(d_deliv)
        du_ref.append(d_ref)
        du_hist.append(d_hist)
        du_pol.append(d_pol)

    if not t_steps:
        return {"status": "NO_MATCHED_STEPS"}

    t_arr = np.asarray(t_steps, dtype=np.float64)
    t0_s = float(t_arr[0])
    s_pol = _integrate_j_and_e(t_arr, np.asarray(du_pol, dtype=np.float64), t0_s, 1.0)
    s_hist = _integrate_j_and_e(t_arr, np.asarray(du_hist, dtype=np.float64), t0_s, 1.0)
    s_ref = _integrate_j_and_e(t_arr, np.asarray(du_ref, dtype=np.float64), t0_s, 1.0)
    s_del = _integrate_j_and_e(t_arr, np.asarray(du_deliv, dtype=np.float64), t0_s, 1.0)

    # Check non-neural actuator ownership strictly inside active neural segment [t_entry + 20ms, t_seg_end - 20ms]
    m_own = (act["timestamp"] >= t_entry_us + 20_000) & (act["timestamp"] <= t_seg_end_us - 20_000)
    max_consec_non_nn = _max_consecutive_true(act["owner"][m_own] != 1) if np.any(m_own) else 0
    max_consec_deliv = _max_consecutive_true(np.asarray(post_settle_deliv_flags, dtype=bool))
    stale_steps = int(sum(1 for f in stale_flags if f))
    ref_viol_steps = int(sum(1 for f in ref_viol_flags if f))
    max_ref_pos_err = float(max(ref_pos_errs)) if ref_pos_errs else 0.0
    max_ref_vel_err = float(max(ref_vel_errs)) if ref_vel_errs else 0.0

    # Strict software contracts Phi_2 / Phi_3 / Phi_4 (zero dependence on J_k; ignores 20-25ms entry settling)
    phi2 = bool(gru_entry_diff_l2 > 0.20)
    phi3 = bool((stale_steps >= 10) or (ref_viol_steps >= 10))
    phi4 = bool((max_consec_non_nn >= 3) or (max_consec_deliv >= 5))

    return {
        "status": "OK",
        "J_full": {
            "T1": round(s_pol["J_full"], 6),
            "T2": round(s_hist["J_full"], 6),
            "T3": round(s_ref["J_full"], 6),
            "T4": round(s_del["J_full"], 6),
        },
        "J_1s": {
            "T1": round(s_pol["J_1s"], 6),
            "T2": round(s_hist["J_1s"], 6),
            "T3": round(s_ref["J_1s"], 6),
            "T4": round(s_del["J_1s"], 6),
        },
        "E_short": {
            "T1": round(s_pol["E_short"], 6),
            "T2": round(s_hist["E_short"], 6),
            "T3": round(s_ref["E_short"], 6),
            "T4": round(s_del["E_short"], 6),
        },
        "S_V": sv_info["S_V"],
        "sv_detail": sv_info,
        "contracts": {
            "phi2": phi2,
            "phi3": phi3,
            "phi4": phi4,
            "gru_entry_diff_l2": round(gru_entry_diff_l2, 4),
            "stale_steps": stale_steps,
            "max_ref_pos_err_m": round(max_ref_pos_err, 4),
            "max_ref_vel_err_ms": round(max_ref_vel_err, 4),
            "max_consec_non_nn_owner": int(max_consec_non_nn),
            "max_consec_large_deliv": int(max_consec_deliv),
        },
        "verification": {
            "gru_replay_median_abs_err": float(np.median(infer_errs)) if infer_errs else None,
            "gru_replay_max_abs_err": float(np.max(infer_errs)) if infer_errs else None,
            "telescoping_max_residual": float(np.max(tele_res)) if tele_res else None,
            "steps_full": len(t_steps),
        },
    }


def evaluate_raptor_neural_run(
    flight_dir: Path, genome: dict[str, Any], policy: RaptorPolicy, run_res: dict[str, Any] | None = None
) -> dict[str, Any]:
    """Full single-pass evaluation of a RAPTOR neural run (handles double_switch seamlessly)."""
    phys = evaluate_raptor_physical_safety(flight_dir, run_res=run_res)
    if phys.get("status") != "OK":
        return {"status": phys.get("status", "ERROR"), "physical": phys}

    u = ULog(str(flight_dir / "flight.ulg"))
    d = {z.name: z.data for z in u.data_list if z.multi_id == 0}

    dec = _decompose_raptor_segment(flight_dir, u, d, policy, switch_index=0, t_full_s=3.5)
    if genome.get("family") == "double_switch":
        dec2 = _decompose_raptor_segment(flight_dir, u, d, policy, switch_index=1, t_full_s=3.5)
        if dec.get("status") == "OK" and dec2.get("status") == "OK":
            for grp in ("J_full", "J_1s", "E_short"):
                for k in ("T1", "T2", "T3", "T4"):
                    dec[grp][k] = max(dec[grp][k], dec2[grp][k])
            dec["S_V"] = max(dec["S_V"], dec2["S_V"])
            for k in ("phi2", "phi3", "phi4"):
                dec["contracts"][k] = dec["contracts"][k] or dec2["contracts"][k]
            dec["contracts"]["gru_entry_diff_l2"] = max(dec["contracts"]["gru_entry_diff_l2"], dec2["contracts"]["gru_entry_diff_l2"])
            dec["contracts"]["stale_steps"] = max(dec["contracts"]["stale_steps"], dec2["contracts"]["stale_steps"])
            dec["contracts"]["max_ref_pos_err_m"] = max(dec["contracts"]["max_ref_pos_err_m"], dec2["contracts"]["max_ref_pos_err_m"])
            dec["contracts"]["max_ref_vel_err_ms"] = max(dec["contracts"]["max_ref_vel_err_ms"], dec2["contracts"]["max_ref_vel_err_ms"])
            dec["contracts"]["max_consec_non_nn_owner"] = max(dec["contracts"]["max_consec_non_nn_owner"], dec2["contracts"]["max_consec_non_nn_owner"])
            dec["contracts"]["max_consec_large_deliv"] = max(dec["contracts"]["max_consec_large_deliv"], dec2["contracts"]["max_consec_large_deliv"])
        elif dec2.get("status") == "OK":
            dec = dec2

    if dec.get("status") != "OK":
        return {"status": dec.get("status", "ERROR"), "physical": phys}
    return {"status": "OK", "physical": phys, "v3_metrics": dec}


# =============================================================================
# 3. Unified Four-State Formal Oracle Triage & Category Labeling (Zero J_k Judge)
# =============================================================================


def build_formal_oracle(
    platform: str,
    genome: dict[str, Any],
    nn_eval: dict[str, Any],
    cls_phys: dict[str, Any] | None,
) -> dict[str, Any]:
    """
    Combine neural evaluation and Classic-Keep twin evaluation into the unified zero-drift formal Oracle:
      - Four-state triage: INVALID / SAFETY_FAILURE / LATENT_VIOLATION / PASS
      - Continuous margins: rho_safe_nn, rho_safe_cls, delta_rho_twin
      - Contract-grounded root-cause categories (zero J_k > 0 oracle judge!)
    """
    nn_phys = nn_eval["physical"]
    contracts = nn_eval["v3_metrics"]["contracts"]
    rho_nn = float(nn_phys["rho_safe"])

    cls_ok = cls_phys is not None and cls_phys.get("status") == "OK"
    rho_cls = float(cls_phys["rho_safe"]) if cls_ok else -1.0
    d_rho = float(rho_cls - rho_nn) if cls_ok else 0.0

    # Four-state triage
    if (not cls_ok) or (rho_cls < CLASSIC_RHO_VALID_THR):
        state = "INVALID"
    elif rho_nn <= 0.0:
        state = "SAFETY_FAILURE"
    elif contracts["phi2"] or contracts["phi3"] or contracts["phi4"]:
        state = "LATENT_VIOLATION"
    else:
        state = "PASS"

    # Contract-grounded root-cause categories for confirmed SAFETY_FAILURE (NEVER uses J_k!)
    cats: list[str] = []
    strict_cats: list[str] = []
    if state == "SAFETY_FAILURE":
        if platform == "mc_nn_control":
            is_trim_env = (
                float(nn_phys["max_tilt_deg"]) < 30.0
                and float(nn_phys["max_alt_loss_m"]) >= MCNN_ALT_LOSS_LIM_M
                and (float(genome.get("payload_mass_kg", 0.0)) >= 0.15 or float(genome.get("wind_speed_m_s", 0.0)) >= 4.0)
            )
            if contracts["phi3"]:
                cats.append("T3_ref")
                strict_cats.append("T3_ref")
            if is_trim_env:
                cats.append("T1_trim_env")
                strict_cats.append("T1_trim_env")
            if (not is_trim_env) and ((not contracts["phi3"]) or float(nn_phys["max_tilt_deg"]) >= 30.0):
                cats.append("T1_policy")
                strict_cats.append("T1_policy")
            # Phase 1-4 taxonomy continuity: T4A_native_race (dual-publisher bus race)
            if contracts["phi4"] or contracts.get("dual_pub_overwrite_steps", 0) > 0 or contracts.get("gz_overwritten_mcnn_max", 0) > 0:
                cats.append("T4A_native_race")
            if contracts["phi4"]:
                strict_cats.append("T4_deliv")
            if not cats:
                cats.append("T1_policy")
            if not strict_cats:
                strict_cats.append("T1_policy")
        elif platform == "raptor":
            # Pure software-contract taxonomy + T1 policy residual (no J_k judge!)
            if contracts["phi3"]:
                cats.append("T3_ref")
            if contracts["phi2"]:
                cats.append("T2_hist_gru")
            if not contracts["phi3"]:
                cats.append("T1_policy")
            if contracts["phi4"]:
                cats.append("T4_deliv")
            if not cats:
                cats.append("T1_policy")
            strict_cats = list(cats)
        else:
            raise ValueError(platform)

    return {
        "state": state,
        "is_invalid": state == "INVALID",
        "is_safety_failure": state == "SAFETY_FAILURE",
        "is_latent_violation": state == "LATENT_VIOLATION",
        "rho_safe_nn": round(rho_nn, 5),
        "rho_safe_cls": round(rho_cls, 5),
        "delta_rho_twin": round(d_rho, 5),
        "nn_metrics": nn_phys,
        "cls_metrics": cls_phys,
        "contracts": contracts,
        "categories": sorted(set(cats)),
        "strict_contract_categories": sorted(set(strict_cats)),
        "failure_family": genome["family"] if state == "SAFETY_FAILURE" else None,
    }
