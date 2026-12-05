#!/usr/bin/env python3
"""
Matched-Prefix 6-DoF Differential Oracle & compressed .npz twin-pair extractor.

Aligns exactly with `flight-control-atlas/app/data/switching-oracle.ts` (PX4 x500 specs):
  - z_nom = 4.0 m, e_z_max = 0.80 m (bidirectional |z - z_ref| <= 0.80 m), h_min = 0.35 m
  - e_xy_max = 2.0 m (cross-track distance d_perp(p_xy(t), Gamma_xy) <= 2.0 m)
  - theta_max = 45.0 deg (arccos(R_33) <= 45 deg)
  - omega_z_max = 200.0 deg/s, omega_xy_max = 360.0 deg/s
  - Hard failure override I_hard = 1 -> rho_m = -1.0 if h <= 0.35 m, theta > 80 deg,
    disarmed/failsafe/crash abort, or NaN/non-finite state.
  - Verdicts at eps in {0.03, 0.05, 0.10}:
      INVALID : rho_6DoF(tau_C) < eps
      FAILURE : rho_6DoF(tau_C) >= eps and rho_6DoF(tau_N) <= 0
      PASS    : rho_6DoF(tau_C) >= eps and rho_6DoF(tau_N) > 0
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
from pyulog import ULog

from common_env import NOMINAL_ALT_M, STACK_BOUNDS, eval_3d_trajectory, sample_planned_path, scenario_schedule

# Official PX4 x500 6-DoF envelope bounds (switching-oracle.ts)
Z_NOM_M = 4.0
E_Z_MAX_M = 0.80
H_MIN_M = 0.35
E_XY_MAX_M = 2.00
THETA_MAX_DEG = 45.0
FLIP_HARD_DEG = 80.0
OMEGA_Z_MAX_DEG_S = 200.0
OMEGA_XY_MAX_DEG_S = 360.0
DEFAULT_EPS = 0.05
EPS_SWEEP = (0.03, 0.05, 0.10)


def _get_ds(ulog: ULog, name: str) -> dict[str, np.ndarray] | None:
    for d in ulog.data_list:
        if d.name == name and d.multi_id == 0:
            return d.data
    return None


def _interp_1d(t_src: np.ndarray, y_src: np.ndarray, t_dst: np.ndarray) -> np.ndarray:
    if len(t_src) == 0:
        return np.full(len(t_dst), np.nan, dtype=np.float64)
    # Handle duplicate timestamps cleanly (keep last sample at identical timestamp)
    _, uniq_idx = np.unique(t_src[::-1], return_index=True)
    idx = len(t_src) - 1 - uniq_idx
    idx.sort()
    ts = t_src[idx]
    ys = y_src[idx]
    return np.interp(t_dst, ts, ys)


def _interp_vec(t_src: np.ndarray, arr_src: np.ndarray, t_dst: np.ndarray) -> np.ndarray:
    """Interpolate [N, D] array onto t_dst [M] -> [M, D]."""
    out = np.zeros((len(t_dst), arr_src.shape[1]), dtype=np.float64)
    for j in range(arr_src.shape[1]):
        out[:, j] = _interp_1d(t_src, arr_src[:, j], t_dst)
    return out


def _interp_step(t_src: np.ndarray, y_src: np.ndarray, t_dst: np.ndarray) -> np.ndarray:
    """Zero-order hold interpolation for discrete/step signals (nav_state, actuator_motors)."""
    if len(t_src) == 0:
        return np.zeros(len(t_dst), dtype=np.float64)
    idx = np.searchsorted(t_src, t_dst, side="right") - 1
    idx = np.clip(idx, 0, len(t_src) - 1)
    return y_src[idx]


def _quat_tilt_deg(q: np.ndarray) -> np.ndarray:
    """Total body tilt angle arccos(R_33) in degrees from quaternion [N, 4] (w, x, y, z)."""
    r33 = 1.0 - 2.0 * (q[:, 1] ** 2 + q[:, 2] ** 2)
    return np.degrees(np.arccos(np.clip(r33, -1.0, 1.0)))


def _quat_yaw_deg(q_one: np.ndarray) -> float:
    """Body yaw in degrees from single quaternion (w, x, y, z) in PX4 NED frame."""
    w, x, y, z = float(q_one[0]), float(q_one[1]), float(q_one[2]), float(q_one[3])
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def compute_non_contraction_features(
    t_rel_s: np.ndarray,
    pos_N: np.ndarray,
    pos_C: np.ndarray,
    tilt_N: np.ndarray,
    tilt_C: np.ndarray,
    omega_N: np.ndarray,
    omega_C: np.ndarray,
    t_end_common: float,
    t_nom_end: float,
    hard_fail_N: bool,
    switch_times_rel_s: list[float],
    k_switches: int,
) -> dict[str, Any]:
    """
    Pure external post-switch twin dynamical non-contraction metrics using PX4 6-DoF limits
    (E_z=0.80 m, E_xy=2.0 m, theta_max=45 deg, omega_max=360 deg/s).
    Preserves strict monotone ordering on early hard-failure truncation (never returns 0).
    """
    m_post = (t_rel_s >= -1e-6) & (t_rel_s <= t_end_common + 1e-6)
    t_p = t_rel_s[m_post].astype(np.float64)
    if len(t_p) == 0:
        return {
            "e_early": 4.0,
            "e_late": 4.0,
            "nc_tail": 4.0,
            "nc_ratio": 1.0,
            "nc_pos_growth": 4.0,
            "e_reentry": None,
            "hard_fail_padded": True,
        }

    ez = np.abs(pos_N[m_post, 2] - pos_C[m_post, 2]) / E_Z_MAX_M
    exy = np.linalg.norm(pos_N[m_post, :2] - pos_C[m_post, :2], axis=1) / E_XY_MAX_M
    eth = np.abs(tilt_N[m_post] - tilt_C[m_post]) / THETA_MAX_DEG
    dw_deg = np.degrees(omega_N[m_post] - omega_C[m_post])
    eom = np.linalg.norm(dw_deg, axis=1) / OMEGA_XY_MAX_DEG_S
    e_t = ez + exy + eth + eom

    hard_fail_padded = False
    if hard_fail_N and t_end_common < max(1.0, t_nom_end) - 0.08:
        dt = 0.004
        t_pad = np.arange(t_end_common + dt, max(1.0, t_nom_end) + 1e-9, dt, dtype=np.float64)
        pad_val = max(float(np.max(e_t)), 4.0)
        t_eff = np.concatenate([t_p, t_pad])
        e_eff = np.concatenate([e_t, np.full(len(t_pad), pad_val, dtype=np.float64)])
        hard_fail_padded = True
    else:
        t_eff = t_p
        e_eff = e_t

    t_last = float(t_eff[-1])
    split_s = 0.50 if t_last > 0.55 else 0.5 * t_last
    m_early = (t_eff >= -1e-6) & (t_eff <= split_s + 1e-6)
    m_late = t_eff > split_s + 1e-6
    e_early = float(np.mean(e_eff[m_early])) if np.any(m_early) else float(np.mean(e_eff))
    e_late = float(np.mean(e_eff[m_late])) if np.any(m_late) else e_early
    nc_ratio = float(e_late / (e_early + 0.05))

    n_bins = max(1, int(math.floor(t_last / 0.10)))
    bin_means: list[float] = []
    for b_idx in range(n_bins):
        mb = (t_eff >= b_idx * 0.10 - 1e-6) & (t_eff < (b_idx + 1) * 0.10 - 1e-6)
        if np.any(mb):
            bin_means.append(float(np.mean(e_eff[mb])))
    if len(bin_means) >= 2:
        diffs = np.diff(np.array(bin_means, dtype=np.float64))
        nc_pos_growth = float(np.sum(np.maximum(0.0, diffs)))
    else:
        nc_pos_growth = 0.0

    e_reentry: float | None = None
    if int(k_switches) == 2 and len(switch_times_rel_s) >= 2:
        t_sw2 = float(switch_times_rel_s[1])
        m_re = (t_eff >= t_sw2 - 0.10 - 1e-6) & (t_eff <= t_sw2 + 1e-6)
        if np.any(m_re):
            e_reentry = round(float(np.mean(e_eff[m_re])), 6)

    return {
        "e_early": round(e_early, 6),
        "e_late": round(e_late, 6),
        "nc_tail": round(e_late, 6),
        "nc_ratio": round(nc_ratio, 6),
        "nc_pos_growth": round(nc_pos_growth, 6),
        "e_reentry": e_reentry,
        "hard_fail_padded": hard_fail_padded,
    }


def compute_interface_cell(
    stack: str,
    scenario: dict[str, Any],
    vel_entry: np.ndarray,
    quat_entry: np.ndarray,
    tilt_entry_deg: float,
    omega_entry_rad_s: np.ndarray,
) -> dict[str, Any]:
    """
    16-cell zero-prior physical handover interface descriptor Phi(c) in {0,1}^4:
      - v_bin   : entry_speed_3d >= 0.50 * v_max
      - dyn_bin : entry_tilt_deg >= 0.15 * 45.0 (6.75 deg) OR entry_omega_dps >= 0.15 * 360.0 (54 deg/s)
      - asym_bin: RMS(u_wind, u_gust, u_payload, u_sag) >= 0.55 OR |crab_angle(yaw - vel_az)| >= 45 deg
      - k_bin   : k_switches == 2
    """
    b = STACK_BOUNDS[stack]
    v_entry_3d = float(np.linalg.norm(vel_entry))
    v_entry_xy = float(math.hypot(float(vel_entry[0]), float(vel_entry[1])))
    om_entry_dps = float(np.degrees(np.linalg.norm(omega_entry_rad_s)))

    yaw_entry_deg = _quat_yaw_deg(quat_entry)
    path_az_deg = float(scenario.get("path_az_deg", scenario.get("yaw_init_deg", b["yaw_init_deg"])))
    if v_entry_xy > 0.25:
        vel_az_deg = math.degrees(math.atan2(float(vel_entry[1]), float(vel_entry[0])))
        crab_deg = abs(_wrap_deg(yaw_entry_deg - vel_az_deg))
    else:
        crab_deg = abs(_wrap_deg(yaw_entry_deg - path_az_deg))

    u_wind = float(scenario.get("wind_speed_m_s", 0.0)) / float(b["wind_spd_max"])
    u_gust = float(scenario.get("gust_speed_m_s", 0.0)) / float(b["gust_spd_max"])
    u_pay = float(scenario.get("payload_mass_kg", 0.0)) / float(b["payload_max"])
    u_sag = float(scenario.get("thrust_sag", 0.0)) / float(b["sag_max"])
    ext_rms = math.sqrt((u_wind * u_wind + u_gust * u_gust + u_pay * u_pay + u_sag * u_sag) / 4.0)

    k_sw = int(scenario.get("k_switches", 1))
    v_bin = 1 if v_entry_3d >= 0.50 * float(b["speed_max"]) else 0
    dyn_bin = 1 if (float(tilt_entry_deg) >= 0.15 * THETA_MAX_DEG or om_entry_dps >= 0.15 * OMEGA_XY_MAX_DEG_S) else 0
    asym_bin = 1 if (ext_rms >= 0.55 or crab_deg >= 45.0) else 0
    k_bin = 1 if k_sw == 2 else 0

    cell_id = (v_bin << 3) | (dyn_bin << 2) | (asym_bin << 1) | k_bin
    cell_label = f"V{v_bin}D{dyn_bin}A{asym_bin}K{k_sw}"
    return {
        "cell_id": int(cell_id),
        "cell_label": cell_label,
        "v_bin": int(v_bin),
        "dyn_bin": int(dyn_bin),
        "asym_bin": int(asym_bin),
        "k_bin": int(k_bin),
        "entry_speed_3d": round(v_entry_3d, 4),
        "entry_tilt_deg": round(float(tilt_entry_deg), 3),
        "entry_omega_dps": round(om_entry_dps, 2),
        "crab_deg": round(crab_deg, 2),
        "ext_rms": round(ext_rms, 4),
    }


def _cross_track_dist_xy(pos_xy: np.ndarray, path_xy: np.ndarray) -> np.ndarray:
    """
    Exact minimum Euclidean distance from each point in pos_xy [N, 2]
    to dense polyline path_xy [M, 2] (piecewise linear segment projection).
    """
    # Segment endpoints A -> B
    A = path_xy[:-1]  # [M-1, 2]
    B = path_xy[1:]   # [M-1, 2]
    AB = B - A        # [M-1, 2]
    AB_len2 = np.sum(AB * AB, axis=1)  # [M-1]
    # Avoid division by zero for stationary segments
    valid = AB_len2 > 1e-12
    out = np.empty(len(pos_xy), dtype=np.float64)
    # Chunk to keep memory tiny even for long trajectories
    chunk = 512
    for s in range(0, len(pos_xy), chunk):
        P = pos_xy[s : s + chunk]  # [C, 2]
        # [C, M-1, 2]
        AP = P[:, None, :] - A[None, :, :]
        t = np.zeros((len(P), len(A)), dtype=np.float64)
        if np.any(valid):
            t[:, valid] = np.sum(AP[:, valid, :] * AB[None, valid, :], axis=2) / AB_len2[None, valid]
        t = np.clip(t, 0.0, 1.0)
        proj = A[None, :, :] + t[:, :, None] * AB[None, :, :]
        d2 = np.sum((P[:, None, :] - proj) ** 2, axis=2)
        out[s : s + chunk] = np.sqrt(np.min(d2, axis=1))
    return out


def _extract_ulog_raw(ulog_path: Path) -> dict[str, Any]:
    u = ULog(str(ulog_path))
    lp = _get_ds(u, "vehicle_local_position")
    att = _get_ds(u, "vehicle_attitude")
    av = _get_ds(u, "vehicle_angular_velocity")
    am = _get_ds(u, "actuator_motors")
    vs = _get_ds(u, "vehicle_status")
    rs = _get_ds(u, "raptor_status")
    ld = _get_ds(u, "vehicle_land_detected")
    ts_sp = _get_ds(u, "trajectory_setpoint")

    if lp is None or att is None or av is None or am is None or vs is None:
        missing = [
            k for k, v in [
                ("vehicle_local_position", lp),
                ("vehicle_attitude", att),
                ("vehicle_angular_velocity", av),
                ("actuator_motors", am),
                ("vehicle_status", vs),
            ]
            if v is None
        ]
        raise RuntimeError(f"Missing ULog topics in {ulog_path}: {missing}")

    pos = np.column_stack([lp["x"], lp["y"], lp["z"]]).astype(np.float64)
    vel = np.column_stack([lp["vx"], lp["vy"], lp["vz"]]).astype(np.float64)
    quat = np.column_stack([att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"]]).astype(np.float64)
    omega = np.column_stack([av["xyz[0]"], av["xyz[1]"], av["xyz[2]"]]).astype(np.float64)
    motors = np.column_stack(
        [am["control[0]"], am["control[1]"], am["control[2]"], am["control[3]"]]
    ).astype(np.float64)
    # Replace NaN motor commands (e.g. pre-arm/disarm) with 0.0 only when checking finiteness separately
    motors_clean = np.nan_to_num(motors, nan=0.0)

    eff_params = dict(u.initial_parameters)
    for _, pk, pv in u.changed_parameters:
        eff_params[pk] = pv

    out: dict[str, Any] = {
        "t_lp_us": lp["timestamp"].astype(np.int64),
        "pos": pos,
        "vel": vel,
        "t_att_us": att["timestamp"].astype(np.int64),
        "quat": quat,
        "t_av_us": av["timestamp"].astype(np.int64),
        "omega": omega,
        "t_u_us": am["timestamp"].astype(np.int64),
        "u": motors_clean,
        "u_has_nan": np.any(~np.isfinite(motors), axis=1),
        "t_vs_us": vs["timestamp"].astype(np.int64),
        "nav_state": vs["nav_state"].astype(np.int32),
        "arming_state": vs["arming_state"].astype(np.int32),
        "failsafe": vs["failsafe"].astype(np.int32) if "failsafe" in vs else np.zeros(len(vs["timestamp"]), dtype=np.int32),
        "params": eff_params,
    }
    if rs is not None and "active" in rs:
        out["t_rs_us"] = rs["timestamp"].astype(np.int64)
        out["raptor_active"] = rs["active"].astype(np.int32)
    if ld is not None and "landed" in ld:
        out["t_ld_us"] = ld["timestamp"].astype(np.int64)
        out["landed"] = ld["landed"].astype(np.int32)
    if ts_sp is not None and "velocity[0]" in ts_sp:
        sp_v = np.column_stack([ts_sp["velocity[0]"], ts_sp["velocity[1]"], ts_sp["velocity[2]"]]).astype(np.float64)
        sp_a = np.column_stack([ts_sp["acceleration[0]"], ts_sp["acceleration[1]"], ts_sp["acceleration[2]"]]).astype(np.float64)
        sp_v = np.nan_to_num(sp_v, nan=0.0)
        sp_a = np.nan_to_num(sp_a, nan=0.0)
        out["t_sp_us"] = ts_sp["timestamp"].astype(np.int64)
        out["sp_motion"] = np.maximum(np.linalg.norm(sp_v, axis=1), np.linalg.norm(sp_a, axis=1))
    return out


def _detect_maneuver_start_us(raw: dict[str, Any], est_us: int, stack: str) -> int:
    """
    Detect exact PX4 boot-clock maneuver onset (tau = 0) directly from logged `trajectory_setpoint`
    motion onset AFTER entering OFFBOARD (nav_state == 14) and observing stationary hover hold
    (sp_motion < 1e-4), completely eliminating both takeoff-phase false matches and DDS clock slew.
    """
    if stack != "mc_raptor" or "t_sp_us" not in raw:
        return int(est_us)
    t_vs = raw["t_vs_us"]
    nav = raw["nav_state"]
    offb_idx = np.where(nav == 14)[0]
    if len(offb_idx) == 0:
        return int(est_us)
    t_offb_us = int(t_vs[offb_idx[0]])

    t_sp = raw["t_sp_us"]
    mot = raw["sp_motion"]
    # Restrict to samples after OFFBOARD mode is entered
    m_after = t_sp >= t_offb_us
    t_s = t_sp[m_after]
    m_s = mot[m_after]
    if len(t_s) == 0:
        return int(est_us)
    # Find at least 5 consecutive stationary OFFBOARD hold samples (mot < 1e-4) within first 12s after OFFBOARD
    m_early = (t_s - t_offb_us) <= 12_000_000
    t_e = t_s[m_early]
    m_e = m_s[m_early]
    if len(t_e) == 0:
        return int(est_us)
    is_still = (m_e < 1e-4).astype(np.int32)
    i_still = -1
    run_len = 0
    for idx_i, flag in enumerate(is_still):
        run_len = run_len + 1 if flag else 0
        if run_len >= 5:
            i_still = idx_i
            break
    if i_still < 0:
        still_idx = np.where(m_e < 1e-4)[0]
        if len(still_idx) == 0:
            return int(est_us)
        i_still = int(still_idx[0])
    move_idx = np.where(m_s[i_still:] > 5e-4)[0]
    if len(move_idx) > 0:
        return int(t_s[i_still + int(move_idx[0])])
    return int(est_us)


def _detect_neural_intervals(
    raw: dict[str, Any],
    stack: str,
    t_man_start_us: int,
    t_man_end_us: int,
    neural_nav_state: int | None = None,
) -> list[tuple[int, int]]:
    """Detect active neural intervals (start_us, end_us) inside [t_man_start_us, t_man_end_us]."""
    if stack == "mc_raptor" and "t_rs_us" in raw:
        ts = raw["t_rs_us"]
        act = raw["raptor_active"] > 0
    else:
        ts = raw["t_vs_us"]
        if neural_nav_state is not None:
            act = raw["nav_state"] == int(neural_nav_state)
        else:
            # PX4 EXTERNAL1 = 23 (offboard=14)
            act = raw["nav_state"] >= 23

    m = (ts >= t_man_start_us) & (ts <= t_man_end_us + 200_000)
    ts = ts[m]
    act = act[m]
    intervals: list[tuple[int, int]] = []
    in_seg = False
    seg_s = 0
    for i in range(len(ts)):
        if act[i] and not in_seg:
            in_seg = True
            seg_s = int(ts[i])
        elif not act[i] and in_seg:
            in_seg = False
            intervals.append((seg_s, int(ts[i])))
    if in_seg and len(ts) > 0:
        intervals.append((seg_s, int(min(t_man_end_us, ts[-1]))))
    return intervals


def _eval_single_track_6dof(
    t_rel_s: np.ndarray,
    pos: np.ndarray,
    tilt_deg: np.ndarray,
    omega_rad_s: np.ndarray,
    ref_pos: np.ndarray,
    path_xy: np.ndarray,
    arming_state: np.ndarray,
    failsafe: np.ndarray,
    early_abort_reason: str | None,
    t_eval_start_s: float = 0.0,
    t_eval_end_s: float | None = None,
) -> dict[str, Any]:
    """
    Evaluate exact 6-DoF four-modality robustness margins on evaluation window W = [t_eval_start_s, t_eval_end_s].
    """
    if t_eval_end_s is None:
        t_eval_end_s = float(t_rel_s[-1])
    w = (t_rel_s >= t_eval_start_s - 1e-6) & (t_rel_s <= t_eval_end_s + 1e-6)
    if not np.any(w):
        return {
            "hard_failure": True,
            "hard_reasons": ["empty_eval_window"],
            "rho_z": -1.0, "rho_xy": -1.0, "rho_theta": -1.0, "rho_omega": -1.0, "rho_6dof": -1.0,
            "rho_z_raw": -1.0, "rho_xy_raw": -1.0, "rho_theta_raw": -1.0, "rho_omega_raw": -1.0, "rho_6dof_raw": -1.0,
            "dominant_modality": "hard",
        }

    p_w = pos[w]
    rp_w = ref_pos[w]
    tilt_w = tilt_deg[w]
    om_w = omega_rad_s[w]
    arm_w = arming_state[w]
    fs_w = failsafe[w]

    # Check NaN / non-finite
    nonfinite = bool(
        not np.all(np.isfinite(p_w))
        or not np.all(np.isfinite(tilt_w))
        or not np.all(np.isfinite(om_w))
    )

    h_w = -p_w[:, 2]         # altitude AGL (m)
    h_ref_w = -rp_w[:, 2]    # reference altitude AGL (m)
    ez_abs = np.abs(h_w - h_ref_w)
    alt_drop = np.maximum(0.0, h_ref_w - h_w)
    alt_surge = np.maximum(0.0, h_w - h_ref_w)

    # Cross-track error to planned horizontal curve Gamma_xy
    d_xy = _cross_track_dist_xy(p_w[:, :2], path_xy)

    # Angular rates in deg/s
    om_deg = np.degrees(om_w)
    wz_abs = np.abs(om_deg[:, 2])
    wxy_norm = np.hypot(om_deg[:, 0], om_deg[:, 1])

    # Instantaneous per-modality margin curves (for divergence & softmin analysis)
    rho_z_corr_t = 1.0 - ez_abs / E_Z_MAX_M
    rho_z_gnd_t = (h_w - H_MIN_M) / (Z_NOM_M - H_MIN_M)
    rho_z_t = np.minimum(rho_z_corr_t, rho_z_gnd_t)
    rho_xy_t = 1.0 - d_xy / E_XY_MAX_M
    rho_theta_t = 1.0 - tilt_w / THETA_MAX_DEG
    rho_omega_t = 1.0 - np.maximum(wz_abs / OMEGA_Z_MAX_DEG_S, wxy_norm / OMEGA_XY_MAX_DEG_S)
    rho_6dof_t = np.minimum(np.minimum(rho_z_t, rho_xy_t), np.minimum(rho_theta_t, rho_omega_t))

    rho_z_raw = float(np.min(rho_z_t)) if not nonfinite else -1.0
    rho_xy_raw = float(np.min(rho_xy_t)) if not nonfinite else -1.0
    rho_theta_raw = float(np.min(rho_theta_t)) if not nonfinite else -1.0
    rho_omega_raw = float(np.min(rho_omega_t)) if not nonfinite else -1.0
    rho_6dof_raw = float(min(rho_z_raw, rho_xy_raw, rho_theta_raw, rho_omega_raw))

    min_h = float(np.min(h_w)) if not nonfinite else 0.0
    max_tilt = float(np.max(tilt_w)) if not nonfinite else 180.0
    max_ez = float(np.max(ez_abs)) if not nonfinite else 99.0
    max_dxy = float(np.max(d_xy)) if not nonfinite else 99.0
    max_wz = float(np.max(wz_abs)) if not nonfinite else 999.0
    max_wxy = float(np.max(wxy_norm)) if not nonfinite else 999.0

    # Hard failure check I_hard(tau)
    hard_reasons: list[str] = []
    if nonfinite:
        hard_reasons.append("nonfinite")
    if min_h <= H_MIN_M:
        hard_reasons.append(f"ground_contact(h={min_h:.2f}m)")
    if max_tilt > FLIP_HARD_DEG:
        hard_reasons.append(f"flip(tilt={max_tilt:.1f}deg)")
    if np.any(arm_w != 2):
        hard_reasons.append("disarmed_in_window")
    if np.any(fs_w != 0):
        hard_reasons.append("px4_failsafe")
    if early_abort_reason:
        hard_reasons.append(f"runner_abort({early_abort_reason})")

    hard_failure = len(hard_reasons) > 0
    if hard_failure:
        rho_z = min(rho_z_raw, -1.0)
        rho_xy = min(rho_xy_raw, -1.0)
        rho_theta = min(rho_theta_raw, -1.0)
        rho_omega = min(rho_omega_raw, -1.0)
        rho_6dof = -1.0
    else:
        rho_z = rho_z_raw
        rho_xy = rho_xy_raw
        rho_theta = rho_theta_raw
        rho_omega = rho_omega_raw
        rho_6dof = rho_6dof_raw

    raw_mods = {"z": rho_z_raw, "xy": rho_xy_raw, "theta": rho_theta_raw, "omega": rho_omega_raw}
    dom_mod = min(raw_mods, key=lambda k: raw_mods[k])

    return {
        "hard_failure": hard_failure,
        "hard_reasons": hard_reasons,
        "rho_z": round(rho_z, 5),
        "rho_xy": round(rho_xy, 5),
        "rho_theta": round(rho_theta, 5),
        "rho_omega": round(rho_omega, 5),
        "rho_6dof": round(rho_6dof, 5),
        "rho_z_raw": round(rho_z_raw, 5),
        "rho_xy_raw": round(rho_xy_raw, 5),
        "rho_theta_raw": round(rho_theta_raw, 5),
        "rho_omega_raw": round(rho_omega_raw, 5),
        "rho_6dof_raw": round(rho_6dof_raw, 5),
        "dominant_modality": dom_mod,
        "peaks": {
            "min_alt_m": round(min_h, 4),
            "max_abs_ez_m": round(max_ez, 4),
            "max_alt_drop_m": round(float(np.max(alt_drop)) if not nonfinite else 99.0, 4),
            "max_alt_surge_m": round(float(np.max(alt_surge)) if not nonfinite else 99.0, 4),
            "max_cross_track_m": round(max_dxy, 4),
            "max_tilt_deg": round(max_tilt, 3),
            "max_wz_deg_s": round(max_wz, 2),
            "max_wxy_deg_s": round(max_wxy, 2),
        },
        "_curves": {
            "rho_z_t": rho_z_t,
            "rho_xy_t": rho_xy_t,
            "rho_theta_t": rho_theta_t,
            "rho_omega_t": rho_omega_t,
            "rho_6dof_t": rho_6dof_t,
            "d_xy_t": d_xy,
        },
    }


def extract_and_evaluate_pair(
    stack: str,
    scenario: dict[str, Any],
    classic_ulog: Path,
    classic_events: dict[str, Any],
    handover_ulog: Path,
    handover_events: dict[str, Any],
    out_npz: Path,
    out_json: Path,
) -> dict[str, Any]:
    """
    Extract synchronized 250 Hz twin telemetry + raw actuator_motors into compressed .npz,
    evaluate the matched-prefix 6-DoF differential Oracle, and write pair_summary.json.
    """
    raw_C = _extract_ulog_raw(classic_ulog)
    raw_N = _extract_ulog_raw(handover_ulog)

    sched = scenario_schedule(scenario)
    t_man_C_us = _detect_maneuver_start_us(raw_C, int(classic_events["t_maneuver_start_us"]), stack)
    t_man_N_us = _detect_maneuver_start_us(raw_N, int(handover_events["t_maneuver_start_us"]), stack)
    # Re-anchor switch command timestamps by exact maneuver-start shift if DDS clock slewed
    shift_N_us = t_man_N_us - int(handover_events["t_maneuver_start_us"])
    shift_C_us = t_man_C_us - int(classic_events["t_maneuver_start_us"])
    t_end_nom_s = float(sched["tau_end_s"])
    origin_ned = tuple(float(v) for v in handover_events.get("origin_ned", [0.0, 0.0, -NOMINAL_ALT_M]))

    neural_nav_state = handover_events.get("neural_nav_state")
    intervals_N = _detect_neural_intervals(
        raw_N,
        stack=stack,
        t_man_start_us=t_man_N_us,
        t_man_end_us=int(t_man_N_us + (t_end_nom_s + 0.5) * 1e6),
        neural_nav_state=neural_nav_state,
    )

    t_sw1_cmd_N_us = int(handover_events.get("t_sw1_cmd_us", t_man_N_us + int(sched["tau_sw1_s"] * 1e6))) + shift_N_us
    t_sw1_act_N_us = intervals_N[0][0] if len(intervals_N) >= 1 else t_sw1_cmd_N_us
    tau_sw1_act_s = (t_sw1_act_N_us - t_man_N_us) * 1e-6

    # Match classic twin anchor to exact same maneuver elapsed time tau_sw1_act_s!
    t_sw1_C_us = int(round(t_man_C_us + tau_sw1_act_s * 1e6))

    # Secondary switch times (relative to t_sw1_act_N_us) for K=2
    switch_times_rel_s = [0.0]
    switch_cmd_rel_s = [(t_sw1_cmd_N_us - t_sw1_act_N_us) * 1e-6]
    exit1_rel_s = None
    if sched["k_switches"] == 2:
        t_sw2_cmd_raw = handover_events.get("t_sw2_cmd_us")
        t_sw2_cmd_N_us = (int(t_sw2_cmd_raw) + shift_N_us) if t_sw2_cmd_raw is not None else None
        if len(intervals_N) >= 2:
            exit1_rel_s = (intervals_N[0][1] - t_sw1_act_N_us) * 1e-6
            switch_times_rel_s.append((intervals_N[1][0] - t_sw1_act_N_us) * 1e-6)
        elif t_sw2_cmd_N_us is not None:
            switch_times_rel_s.append((int(t_sw2_cmd_N_us) - t_sw1_act_N_us) * 1e-6)
        if t_sw2_cmd_N_us is not None:
            switch_cmd_rel_s.append((int(t_sw2_cmd_N_us) - t_sw1_act_N_us) * 1e-6)

    # Evaluation end relative to t_sw1_act_N_us (truncated before landing phase)
    t_eval_end_nom_s = t_end_nom_s - tau_sw1_act_s
    # Also cap to actual telemetry end of each track if early-aborted
    t_sub_end_N_us = int(handover_events["t_subject_end_us"]) + shift_N_us if "t_subject_end_us" in handover_events else int(raw_N["t_lp_us"][-1])
    t_sub_end_C_us = int(classic_events["t_subject_end_us"]) + shift_C_us if "t_subject_end_us" in classic_events else int(raw_C["t_lp_us"][-1])
    max_t_N_s = (min(int(raw_N["t_lp_us"][-1]), t_sub_end_N_us) - t_sw1_act_N_us) * 1e-6
    max_t_C_s = (min(int(raw_C["t_lp_us"][-1]), t_sub_end_C_us) - t_sw1_C_us) * 1e-6

    t_pre_s = -1.5
    t_grid_end_s = max(0.2, min(t_eval_end_nom_s, max(max_t_N_s, max_t_C_s)))
    # Uniform 250 Hz (4 ms) relative time grid
    dt_s = 0.004
    t_rel_s = np.arange(t_pre_s, t_grid_end_s + 1e-9, dt_s, dtype=np.float64)
    t_us_N = t_sw1_act_N_us + t_rel_s * 1e6
    t_us_C = t_sw1_C_us + t_rel_s * 1e6

    # Interpolate 6-DoF state & 4-motor command onto uniform 250 Hz grid
    pos_N = _interp_vec(raw_N["t_lp_us"].astype(np.float64), raw_N["pos"], t_us_N)
    vel_N = _interp_vec(raw_N["t_lp_us"].astype(np.float64), raw_N["vel"], t_us_N)
    quat_N = _interp_vec(raw_N["t_att_us"].astype(np.float64), raw_N["quat"], t_us_N)
    omega_N = _interp_vec(raw_N["t_av_us"].astype(np.float64), raw_N["omega"], t_us_N)
    u_N = np.column_stack([_interp_step(raw_N["t_u_us"].astype(np.float64), raw_N["u"][:, j], t_us_N) for j in range(4)])
    nav_N = _interp_step(raw_N["t_vs_us"].astype(np.float64), raw_N["nav_state"], t_us_N).astype(np.int32)
    arm_N = _interp_step(raw_N["t_vs_us"].astype(np.float64), raw_N["arming_state"], t_us_N).astype(np.int32)
    fs_N = _interp_step(raw_N["t_vs_us"].astype(np.float64), raw_N["failsafe"], t_us_N).astype(np.int32)

    pos_C = _interp_vec(raw_C["t_lp_us"].astype(np.float64), raw_C["pos"], t_us_C)
    vel_C = _interp_vec(raw_C["t_lp_us"].astype(np.float64), raw_C["vel"], t_us_C)
    quat_C = _interp_vec(raw_C["t_att_us"].astype(np.float64), raw_C["quat"], t_us_C)
    omega_C = _interp_vec(raw_C["t_av_us"].astype(np.float64), raw_C["omega"], t_us_C)
    u_C = np.column_stack([_interp_step(raw_C["t_u_us"].astype(np.float64), raw_C["u"][:, j], t_us_C) for j in range(4)])
    nav_C = _interp_step(raw_C["t_vs_us"].astype(np.float64), raw_C["nav_state"], t_us_C).astype(np.int32)
    arm_C = _interp_step(raw_C["t_vs_us"].astype(np.float64), raw_C["arming_state"], t_us_C).astype(np.int32)
    fs_C = _interp_step(raw_C["t_vs_us"].astype(np.float64), raw_C["failsafe"], t_us_C).astype(np.int32)

    # Normalize interpolated quaternions before computing tilt
    quat_N = quat_N / np.maximum(1e-9, np.linalg.norm(quat_N, axis=1, keepdims=True))
    quat_C = quat_C / np.maximum(1e-9, np.linalg.norm(quat_C, axis=1, keepdims=True))
    tilt_N = _quat_tilt_deg(quat_N)
    tilt_C = _quat_tilt_deg(quat_C)

    # Planned reference trajectory at each grid instant & dense Gamma_xy
    ref_pos = np.zeros((len(t_rel_s), 3), dtype=np.float64)
    ref_vel = np.zeros((len(t_rel_s), 3), dtype=np.float64)
    for i, tr in enumerate(t_rel_s):
        sp = eval_3d_trajectory(scenario, max(0.0, tau_sw1_act_s + float(tr)), origin_ned=origin_ned)
        ref_pos[i] = sp["pos"]
        ref_vel[i] = sp["vel"]
    _, path_pts = sample_planned_path(scenario, origin_ned=origin_ned, dt_s=0.02)
    path_xy = path_pts[:, :2]

    # Exact raw actuator_motors slices over [t_pre_s, t_grid_end_s] (preserves multi-pub bursts & exact TV!)
    t_u_raw_N = (raw_N["t_u_us"] - t_sw1_act_N_us) * 1e-6
    m_uN = (t_u_raw_N >= t_pre_s) & (t_u_raw_N <= t_grid_end_s + 0.05)
    t_u_raw_C = (raw_C["t_u_us"] - t_sw1_C_us) * 1e-6
    m_uC = (t_u_raw_C >= t_pre_s) & (t_u_raw_C <= t_grid_end_s + 0.05)

    # Prefix match audit on [-1.0 s, -0.02 s]
    pre_m = (t_rel_s >= -1.0) & (t_rel_s <= -0.02)
    if np.any(pre_m):
        prefix_audit = {
            "max_dp_m": round(float(np.max(np.linalg.norm(pos_N[pre_m] - pos_C[pre_m], axis=1))), 4),
            "max_dh_m": round(float(np.max(np.abs(pos_N[pre_m, 2] - pos_C[pre_m, 2]))), 4),
            "max_dv_m_s": round(float(np.max(np.linalg.norm(vel_N[pre_m] - vel_C[pre_m], axis=1))), 4),
            "max_dtilt_deg": round(float(np.max(np.abs(tilt_N[pre_m] - tilt_C[pre_m]))), 4),
            "max_domega_deg_s": round(float(np.max(np.degrees(np.linalg.norm(omega_N[pre_m] - omega_C[pre_m], axis=1)))), 3),
            "max_du_l2": round(float(np.max(np.linalg.norm(u_N[pre_m] - u_C[pre_m], axis=1))), 4),
            "p95_du_l2": round(float(np.percentile(np.linalg.norm(u_N[pre_m] - u_C[pre_m], axis=1), 95)), 4),
        }
    else:
        prefix_audit = {}

    # Evaluate 6-DoF Oracle on W = [0, min(t_eval_end_nom_s, track_end)]
    ev_N = _eval_single_track_6dof(
        t_rel_s, pos_N, tilt_N, omega_N, ref_pos, path_xy, arm_N, fs_N,
        early_abort_reason=handover_events.get("early_stop_reason"),
        t_eval_start_s=0.0,
        t_eval_end_s=min(t_eval_end_nom_s, max_t_N_s),
    )
    ev_C = _eval_single_track_6dof(
        t_rel_s, pos_C, tilt_C, omega_C, ref_pos, path_xy, arm_C, fs_C,
        early_abort_reason=classic_events.get("early_stop_reason"),
        t_eval_start_s=0.0,
        t_eval_end_s=min(t_eval_end_nom_s, max_t_C_s),
    )

    rho_C = float(ev_C["rho_6dof"])
    rho_N = float(ev_N["rho_6dof"])
    verdicts_by_eps: dict[str, str] = {}
    for eps in EPS_SWEEP:
        if rho_C < eps:
            v = "INVALID"
        elif rho_N <= 0.0:
            v = "FAILURE"
        else:
            v = "PASS"
        verdicts_by_eps[f"{eps:.2f}"] = v

    # Save compressed .npz (float32 for compactness; raw motor timestamps float64)
    out_npz.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out_npz,
        t_rel_s=t_rel_s.astype(np.float32),
        pos_C=pos_C.astype(np.float32),
        vel_C=vel_C.astype(np.float32),
        quat_C=quat_C.astype(np.float32),
        tilt_deg_C=tilt_C.astype(np.float32),
        omega_C=omega_C.astype(np.float32),
        u_C=u_C.astype(np.float32),
        nav_C=nav_C.astype(np.int16),
        pos_N=pos_N.astype(np.float32),
        vel_N=vel_N.astype(np.float32),
        quat_N=quat_N.astype(np.float32),
        tilt_deg_N=tilt_N.astype(np.float32),
        omega_N=omega_N.astype(np.float32),
        u_N=u_N.astype(np.float32),
        nav_N=nav_N.astype(np.int16),
        ref_pos=ref_pos.astype(np.float32),
        ref_vel=ref_vel.astype(np.float32),
        path_xy=path_xy.astype(np.float32),
        u_raw_t_N=t_u_raw_N[m_uN].astype(np.float64),
        u_raw_N=raw_N["u"][m_uN].astype(np.float32),
        u_raw_t_C=t_u_raw_C[m_uC].astype(np.float64),
        u_raw_C=raw_C["u"][m_uC].astype(np.float32),
        switch_times_rel_s=np.array(switch_times_rel_s, dtype=np.float64),
        switch_cmd_rel_s=np.array(switch_cmd_rel_s, dtype=np.float64),
        t_eval_end_N_s=np.array([min(t_eval_end_nom_s, max_t_N_s)], dtype=np.float64),
        t_eval_end_C_s=np.array([min(t_eval_end_nom_s, max_t_C_s)], dtype=np.float64),
    )

    # Strip large arrays from JSON summary
    ev_N_clean = {k: v for k, v in ev_N.items() if k != "_curves"}
    ev_C_clean = {k: v for k, v in ev_C.items() if k != "_curves"}

    # Capture entry kinematics at t_rel = 0
    idx0 = int(np.argmin(np.abs(t_rel_s)))
    entry_kinematics = {
        "speed_3d_m_s": round(float(np.linalg.norm(vel_N[idx0])), 4),
        "speed_xy_m_s": round(float(np.hypot(vel_N[idx0, 0], vel_N[idx0, 1])), 4),
        "alt_m": round(float(-pos_N[idx0, 2]), 4),
        "tilt_deg": round(float(tilt_N[idx0]), 3),
        "omega_norm_deg_s": round(float(np.degrees(np.linalg.norm(omega_N[idx0]))), 2),
        "u_pre_mean": [round(float(x), 4) for x in np.mean(u_N[max(0, idx0 - 5) : idx0 + 1], axis=0)],
    }

    # Compute Stage 2 locked feedback signals (B_u primary + passive logs, H_x zero-hp primary)
    t_end_common = min(min(t_eval_end_nom_s, max_t_N_s), min(t_eval_end_nom_s, max_t_C_s))
    du_grid = np.linalg.norm(u_N - u_C, axis=1)
    valid_sws = [float(tsw) for tsw in switch_times_rel_s if float(tsw) <= t_end_common - 0.01]
    if not valid_sws:
        valid_sws = [0.0]

    per_sw_bu = []
    for tsw in valid_sws:
        hi100 = min(tsw + 0.100, t_end_common)
        hi300 = min(tsw + 0.300, t_end_common)
        hi50 = min(tsw + 0.050, t_end_common)
        m100 = (t_rel_s >= tsw - 1e-6) & (t_rel_s <= hi100 + 1e-6)
        m300 = (t_rel_s >= tsw - 1e-6) & (t_rel_s <= hi300 + 1e-6)
        m50 = (t_rel_s >= tsw - 1e-6) & (t_rel_s <= hi50 + 1e-6)
        pre_sw = (t_rel_s >= tsw - 0.024) & (t_rel_s < tsw - 1e-6)
        u_pre = np.mean(u_N[pre_sw], axis=0) if np.any(pre_sw) else u_N[int(np.argmin(np.abs(t_rel_s - tsw)))]

        b_l1_100 = float(np.mean(du_grid[m100])) if np.any(m100) else 0.0
        b_l2_100 = float(np.sqrt(np.mean(du_grid[m100] ** 2))) if np.any(m100) else 0.0
        b_linf_100 = float(np.max(du_grid[m100])) if np.any(m100) else 0.0
        b_step_50 = float(np.max(np.linalg.norm(u_N[m50] - u_pre[None, :], axis=1))) if np.any(m50) else 0.0

        def _tv_diff(mask: np.ndarray) -> float:
            if np.sum(mask) < 2:
                return 0.0
            tvn = float(np.sum(np.linalg.norm(np.diff(u_N[mask], axis=0), axis=1)))
            tvc = float(np.sum(np.linalg.norm(np.diff(u_C[mask], axis=0), axis=1)))
            return tvn - tvc

        per_sw_bu.append({
            "B_twin_L1_100ms": b_l1_100,
            "B_twin_L2_100ms": b_l2_100,
            "B_twin_Linf_100ms": b_linf_100,
            "B_step_50ms": b_step_50,
            "B_tv_diff_100ms": _tv_diff(m100),
            "B_tv_diff_300ms": _tv_diff(m300),
        })

    bu_primary = max(s["B_twin_L1_100ms"] for s in per_sw_bu)
    # Stage 2 locked H_x = [sum_m (rho_{m,C} - rho_{m,N})_+] * (1 - rho_N)_+
    c_mods_raw = [ev_C["rho_z_raw"], ev_C["rho_xy_raw"], ev_C["rho_theta_raw"], ev_C["rho_omega_raw"]]
    n_mods_raw = [ev_N["rho_z_raw"], ev_N["rho_xy_raw"], ev_N["rho_theta_raw"], ev_N["rho_omega_raw"]]
    mod_sum_deg = float(sum(max(0.0, float(rc) - float(rn)) for rc, rn in zip(c_mods_raw, n_mods_raw)))
    hx_primary = float(mod_sum_deg * max(0.0, 1.0 - rho_N))
    # Traditional hard-min STL ablation formula: (rho_C - rho_N)_+ + 0.5 * (1 - rho_N)_+
    hx_stl = float(max(0.0, rho_C - rho_N) + 0.5 * max(0.0, 1.0 - rho_N))

    feedback = {
        "B_u": round(bu_primary, 6),
        "H_x": round(hx_primary, 6),
        "H_x_stl": round(hx_stl, 6),
        "mod_sum_deg": round(mod_sum_deg, 6),
        "passive": {
            "B_twin_L1_100ms_maxk": round(bu_primary, 6),
            "B_twin_L2_100ms_maxk": round(max(s["B_twin_L2_100ms"] for s in per_sw_bu), 6),
            "B_twin_Linf_100ms_maxk": round(max(s["B_twin_Linf_100ms"] for s in per_sw_bu), 6),
            "B_step_50ms_maxk": round(max(s["B_step_50ms"] for s in per_sw_bu), 6),
            "B_tv_diff_100ms_maxk": round(max(s["B_tv_diff_100ms"] for s in per_sw_bu), 6),
            "B_tv_diff_300ms_maxk": round(max(s["B_tv_diff_300ms"] for s in per_sw_bu), 6),
            "B_twin_L1_100ms_first": round(per_sw_bu[0]["B_twin_L1_100ms"], 6),
            "B_twin_Linf_100ms_first": round(per_sw_bu[0]["B_twin_Linf_100ms"], 6),
            "B_tv_diff_100ms_first": round(per_sw_bu[0]["B_tv_diff_100ms"], 6),
            "B_tv_diff_300ms_first": round(per_sw_bu[0]["B_tv_diff_300ms"], 6),
        },
    }

    # Pure external post-switch twin dynamical non-contraction & 16-cell physical interface map
    non_contraction = compute_non_contraction_features(
        t_rel_s=t_rel_s,
        pos_N=pos_N,
        pos_C=pos_C,
        tilt_N=tilt_N,
        tilt_C=tilt_C,
        omega_N=omega_N,
        omega_C=omega_C,
        t_end_common=t_end_common,
        t_nom_end=t_eval_end_nom_s,
        hard_fail_N=bool(ev_N["hard_failure"]),
        switch_times_rel_s=switch_times_rel_s,
        k_switches=int(sched["k_switches"]),
    )
    interface_cell = compute_interface_cell(
        stack=stack,
        scenario=scenario,
        vel_entry=vel_N[idx0],
        quat_entry=quat_N[idx0],
        tilt_entry_deg=float(tilt_N[idx0]),
        omega_entry_rad_s=omega_N[idx0],
    )

    # Check key firmware parameters recorded directly inside ULog
    ulog_params_N = {
        k: raw_N["params"][k]
        for k in sorted(raw_N["params"])
        if k.startswith(("MC_NN_", "MC_RAPTOR_", "THR_MDL_FAC", "MPC_TILTMAX_AIR", "MC_YAWRATE_MAX"))
    }

    # Failure signature: (dominant_modality, k_switches) for DivSig deduplication
    viol_mods = [m for m in ("z", "xy", "theta", "omega") if ev_N[f"rho_{m}_raw"] <= 0.0]
    fail_sig = f"{ev_N['dominant_modality']}_K{int(sched['k_switches'])}" if verdicts_by_eps[f"{DEFAULT_EPS:.2f}"] == "FAILURE" else None

    summary = {
        "stack": stack,
        "pair_id": scenario["pair_id"],
        "stratum": scenario.get("stratum", ""),
        "parent_pair_id": scenario.get("parent_pair_id"),
        "perturbation_desc": scenario.get("perturbation_desc"),
        "scenario": scenario,
        "timing": {
            "tau_sw1_act_s": round(tau_sw1_act_s, 4),
            "man_detect_shift_N_ms": round(shift_N_us * 1e-3, 2),
            "man_detect_shift_C_ms": round(shift_C_us * 1e-3, 2),
            "switch_times_rel_s": [round(float(x), 5) for x in switch_times_rel_s],
            "switch_cmd_rel_s": [round(float(x), 5) for x in switch_cmd_rel_s],
            "exit1_rel_s": round(float(exit1_rel_s), 5) if exit1_rel_s is not None else None,
            "n_neural_intervals": len(intervals_N),
            "t_eval_end_N_s": round(float(min(t_eval_end_nom_s, max_t_N_s)), 4),
            "t_eval_end_C_s": round(float(min(t_eval_end_nom_s, max_t_C_s)), 4),
            "n_u_raw_N": int(np.sum(m_uN)),
            "n_u_raw_C": int(np.sum(m_uC)),
        },
        "prefix_audit": prefix_audit,
        "entry_kinematics": entry_kinematics,
        "classic": ev_C_clean,
        "handover": ev_N_clean,
        "feedback": feedback,
        "non_contraction": non_contraction,
        "interface_cell": interface_cell,
        "oracle": {
            "eps_default": DEFAULT_EPS,
            "verdict": verdicts_by_eps[f"{DEFAULT_EPS:.2f}"],
            "verdicts_by_eps": verdicts_by_eps,
            "rho_C": round(rho_C, 5),
            "rho_N": round(rho_N, 5),
            "delta_rho": round(rho_C - rho_N, 5),
            "single_run_fail": bool(rho_N <= 0.0),
            "single_run_fp_at_005": bool(rho_C < 0.05 and rho_N <= 0.0),
            "violated_modalities": viol_mods,
            "failure_signature": fail_sig,
        },
        "ulog_params_N": ulog_params_N,
        "npz_path": str(out_npz),
        "npz_bytes": int(out_npz.stat().st_size),
    }

    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary
