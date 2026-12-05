#!/usr/bin/env python3
"""
Phase 1 Zero-SITL Offline Diagnostic:
  1) Post-Switch Twin Dynamical Non-Contraction (e_early, e_late, nc_ratio, nc_pos_growth, e_reentry)
     evaluated across 1,236 px4_paper pairs (543 MCNN + 693 RAPTOR) + 48 px4_stage1 pairs (incl. 15 local pert pairs).
  2) 16-Cell Zero-Prior Physical Handover Interface Coverage Map Phi(c) = (v_bin, dyn_bin, asym_bin, k_bin)
     auditing arm coverage collapse (Abl-Hx-Only vs Abl-HardMin-STL vs Random-Uniform vs Ours),
     RAPTOR s5 (19 failures) & s4 (0 failures) cell concentration, and natural signature-to-cell mapping.

Strictly ZERO SITL execution; reads existing .npz and .json only.
"""

from __future__ import annotations

import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS_DIR))

from common_env import PAPER_ROOT, STAGE1_ROOT, scenario_schedule
from fuzzer_core import PAPER_ARMS, PAPER_SEEDS, STACK_BOUNDS

# Official PX4 x500 6-DoF envelope limits
E_Z_MAX = 0.80
E_XY_MAX = 2.00
THETA_MAX_DEG = 45.0
OMEGA_Z_MAX = 200.0
OMEGA_XY_MAX = 360.0


def _avg_rank(v: np.ndarray) -> np.ndarray:
    order = np.argsort(v, kind="mergesort")
    out = np.empty(len(v), dtype=np.float64)
    i = 0
    while i < len(v):
        j = i
        while j + 1 < len(v) and abs(v[order[j + 1]] - v[order[i]]) <= 1e-12:
            j += 1
        r = 0.5 * (i + j)
        for k in range(i, j + 1):
            out[order[k]] = r
        i = j + 1
    return out


def spearman(x: np.ndarray, y: np.ndarray) -> float:
    m = np.isfinite(x) & np.isfinite(y)
    x, y = x[m], y[m]
    if len(x) < 3 or np.std(x) < 1e-12 or np.std(y) < 1e-12:
        return float("nan")
    return float(np.corrcoef(_avg_rank(x), _avg_rank(y))[0, 1])


def auroc(scores: np.ndarray, labels: np.ndarray) -> float:
    m = np.isfinite(scores) & np.isfinite(labels)
    s, y = scores[m], labels[m].astype(np.int32)
    pos, neg = s[y == 1], s[y == 0]
    if len(pos) == 0 or len(neg) == 0:
        return float("nan")
    wins = 0.0
    for p in pos:
        wins += float(np.sum(p > neg)) + 0.5 * float(np.sum(np.abs(p - neg) <= 1e-12))
    return wins / float(len(pos) * len(neg))


def pct_rank(x: np.ndarray) -> np.ndarray:
    if len(x) <= 1:
        return np.full_like(x, 0.5, dtype=np.float64)
    return _avg_rank(x) / float(len(x) - 1)


def _quat_yaw_deg(q: np.ndarray) -> float:
    """Yaw in degrees from quaternion (w, x, y, z) in PX4 NED frame."""
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def compute_pair_features(json_path: Path, npz_path: Path, stack: str) -> dict[str, Any]:
    d = json.loads(json_path.read_text(encoding="utf-8"))
    z = np.load(npz_path)

    t = z["t_rel_s"].astype(np.float64)
    pos_N = z["pos_N"].astype(np.float64)
    pos_C = z["pos_C"].astype(np.float64)
    vel_N = z["vel_N"].astype(np.float64)
    quat_N = z["quat_N"].astype(np.float64)
    tilt_N = z["tilt_deg_N"].astype(np.float64)
    tilt_C = z["tilt_deg_C"].astype(np.float64)
    om_N_deg = np.degrees(z["omega_N"].astype(np.float64))
    om_C_deg = np.degrees(z["omega_C"].astype(np.float64))
    sw_rel = z["switch_times_rel_s"].astype(np.float64)
    t_end_N = float(z["t_eval_end_N_s"][0])
    t_end_C = float(z["t_eval_end_C_s"][0])
    t_end_common = min(t_end_N, t_end_C)

    sc = d["scenario"]
    o = d["oracle"]
    fb = d.get("feedback", {})
    c_mod = d["classic"]
    n_mod = d["handover"]

    # Recompute H_x = H_mod_sum_prod cleanly (works identically for stage1 & paper!)
    mod_sum_deg = sum(
        max(0.0, float(c_mod[f"rho_{m}_raw"]) - float(n_mod[f"rho_{m}_raw"]))
        for m in ("z", "xy", "theta", "omega")
    )
    rho_C = float(o["rho_C"])
    rho_N = float(o["rho_N"])
    H_x = float(mod_sum_deg * max(0.0, 1.0 - rho_N))
    H_x_stl = float(max(0.0, rho_C - rho_N) + 0.5 * max(0.0, 1.0 - rho_N))
    if "B_u" in fb:
        B_u = float(fb["B_u"])
    else:
        # Compute locked B_twin_L1(100ms, max_k) directly from .npz for Stage 1 pairs
        u_N = z["u_N"].astype(np.float64)
        u_C = z["u_C"].astype(np.float64)
        du = np.linalg.norm(u_N - u_C, axis=1)
        sws = [float(s) for s in sw_rel if float(s) <= t_end_common - 0.01] or [0.0]
        vals_bu = []
        for tsw in sws:
            m100 = (t >= tsw - 1e-6) & (t <= min(tsw + 0.100, t_end_common) + 1e-6)
            vals_bu.append(float(np.mean(du[m100])) if np.any(m100) else 0.0)
        B_u = max(vals_bu)

    # ------------------------------------------------------------------
    # 1. Dimensionless 4-modality instantaneous twin error curve e(t)
    # ------------------------------------------------------------------
    m_post = (t >= -1e-6) & (t <= t_end_common + 1e-6)
    t_p = t[m_post]
    ez = np.abs(pos_N[m_post, 2] - pos_C[m_post, 2]) / E_Z_MAX
    exy = np.linalg.norm(pos_N[m_post, :2] - pos_C[m_post, :2], axis=1) / E_XY_MAX
    eth = np.abs(tilt_N[m_post] - tilt_C[m_post]) / THETA_MAX_DEG
    dw = om_N_deg[m_post] - om_C_deg[m_post]
    eom = np.maximum(np.abs(dw[:, 2]) / OMEGA_Z_MAX, np.hypot(dw[:, 0], dw[:, 1]) / OMEGA_XY_MAX)
    e_t = ez + exy + eth + eom

    # Nominal post-switch horizon for monotone order-preserving hard-fail tail padding
    sched = scenario_schedule(sc)
    tau_sw1_act = float(d["timing"]["tau_sw1_act_s"])
    t_nom_end = max(1.0, float(sched["tau_end_s"]) - tau_sw1_act)
    hard_fail_N = bool(n_mod.get("hard_failure", False))

    if hard_fail_N and t_end_common < t_nom_end - 0.08:
        dt = 0.004
        t_pad = np.arange(t_end_common + dt, t_nom_end + 1e-9, dt, dtype=np.float64)
        pad_val = max(float(np.max(e_t)) if len(e_t) else 4.0, 4.0)
        t_eff = np.concatenate([t_p, t_pad])
        e_eff = np.concatenate([e_t, np.full(len(t_pad), pad_val, dtype=np.float64)])
    else:
        t_eff = t_p
        e_eff = e_t

    m_early = (t_eff >= -1e-6) & (t_eff <= 0.50 + 1e-6)
    m_late = t_eff > 0.50 + 1e-6
    e_early = float(np.mean(e_eff[m_early])) if np.any(m_early) else 0.0
    e_late = float(np.mean(e_eff[m_late])) if np.any(m_late) else e_early
    nc_ratio = float(e_late / (e_early + 0.05))

    # Empirical post-switch divergence energy: sum of positive increments across 100 ms bins
    n_bins = max(1, int(math.floor(float(t_eff[-1]) / 0.10)))
    bin_means = []
    for b in range(n_bins):
        mb = (t_eff >= b * 0.10 - 1e-6) & (t_eff < (b + 1) * 0.10 - 1e-6)
        if np.any(mb):
            bin_means.append(float(np.mean(e_eff[mb])))
    if len(bin_means) >= 2:
        diffs = np.diff(np.array(bin_means, dtype=np.float64))
        nc_pos_growth = float(np.sum(np.maximum(0.0, diffs)))
        # Late-phase positive growth (after initial 0.3s switch transient)
        nc_pos_growth_late = float(np.sum(np.maximum(0.0, diffs[3:]))) if len(diffs) > 3 else 0.0
    else:
        nc_pos_growth = 0.0
        nc_pos_growth_late = 0.0

    # Residual twin error right before K=2 re-entry [t_sw2 - 0.10, t_sw2]
    k_sw = int(sc.get("k_switches", 1))
    e_reentry = float("nan")
    if k_sw == 2 and len(sw_rel) >= 2:
        t_sw2 = float(sw_rel[1])
        m_re = (t_eff >= t_sw2 - 0.10 - 1e-6) & (t_eff <= t_sw2 + 1e-6)
        if np.any(m_re):
            e_reentry = float(np.mean(e_eff[m_re]))

    # Also peak e_t & end-of-window e_end (last 0.5s) for completeness
    m_tail = t_eff >= max(0.50, float(t_eff[-1]) - 0.50)
    e_tail = float(np.mean(e_eff[m_tail])) if np.any(m_tail) else e_late
    nc_tail_ratio = float(e_tail / (e_early + 0.05))

    # ------------------------------------------------------------------
    # 2. 16-Cell Zero-Prior Physical Handover Interface Map Phi(c)
    # ------------------------------------------------------------------
    b = STACK_BOUNDS[stack]
    idx0 = int(np.argmin(np.abs(t)))
    v_entry_3d = float(np.linalg.norm(vel_N[idx0]))
    v_entry_xy = float(np.hypot(vel_N[idx0, 0], vel_N[idx0, 1]))
    tilt_entry = float(tilt_N[idx0])
    om0 = om_N_deg[idx0]
    om_entry_norm = max(abs(float(om0[2])) / OMEGA_Z_MAX, math.hypot(float(om0[0]), float(om0[1])) / OMEGA_XY_MAX)

    # Heading / crab angle relative to initial yaw / flight path (since PX4 spawns at yaw_init=90/96 deg!)
    yaw_entry_deg = _quat_yaw_deg(quat_N[idx0])
    path_az_deg = float(sc.get("path_az_deg", sc.get("yaw_init_deg", b["yaw_init_deg"])))
    # Crab angle between body yaw and flight-track velocity vector (if moving > 0.25 m/s), else |yaw - path_az|
    if v_entry_xy > 0.25:
        vel_az_deg = math.degrees(math.atan2(float(vel_N[idx0, 1]), float(vel_N[idx0, 0])))
        crab_deg = abs(_wrap_deg(yaw_entry_deg - vel_az_deg))
    else:
        crab_deg = abs(_wrap_deg(yaw_entry_deg - path_az_deg))
    yaw_dev_deg = abs(_wrap_deg(yaw_entry_deg - float(b["yaw_init_deg"])))

    # External wind / gust / thrust-sag normalized amplitude (zero vulnerability prior, pure space bounds)
    u_wind = float(sc.get("wind_speed_m_s", 0.0)) / float(b["wind_spd_max"])
    u_gust = float(sc.get("gust_speed_m_s", 0.0)) / float(b["gust_spd_max"])
    u_sag = float(sc.get("thrust_sag", 0.0)) / float(b["sag_max"])
    u_pay = float(sc.get("payload_mass_kg", 0.0)) / float(b["payload_max"])
    ext_amp_max = max(u_wind, u_sag)
    ext_amp_all = max(u_wind, u_gust, u_sag)

    v_bin = 1 if v_entry_3d >= 0.5 * float(b["speed_max"]) else 0
    dyn_bin = 1 if (tilt_entry >= 0.15 * THETA_MAX_DEG or om_entry_norm >= 0.15) else 0
    # Primary asym_bin: |crab_angle| >= 45 deg OR max(u_wind, u_sag) >= 0.50
    asym_bin = 1 if (crab_deg >= 45.0 or ext_amp_max >= 0.50) else 0
    k_bin = 1 if k_sw == 2 else 0
    cell_id = (v_bin << 3) | (dyn_bin << 2) | (asym_bin << 1) | k_bin
    cell_label = f"V{v_bin}D{dyn_bin}A{asym_bin}K{k_sw}"

    return {
        "pair_id": d["pair_id"],
        "stack": stack,
        "verdict": o["verdict"],
        "rho_C": rho_C,
        "rho_N": rho_N,
        "deg": rho_C - rho_N,
        "hard_fail_N": hard_fail_N,
        "dom_mod_N": n_mod.get("dominant_modality", "hard"),
        "failure_signature": o.get("failure_signature"),
        "parent_pair_id": d.get("parent_pair_id"),
        "perturbation_desc": d.get("perturbation_desc"),
        "speed_cmd": float(sc.get("speed_m_s", 0.0)),
        "k_switches": k_sw,
        "H_x": H_x,
        "H_x_stl": H_x_stl,
        "B_u": B_u,
        "e_early": e_early,
        "e_late": e_late,
        "e_tail": e_tail,
        "nc_ratio": nc_ratio,
        "nc_tail_ratio": nc_tail_ratio,
        "nc_pos_growth": nc_pos_growth,
        "nc_pos_growth_late": nc_pos_growth_late,
        "e_reentry": e_reentry,
        "v_entry_3d": v_entry_3d,
        "tilt_entry": tilt_entry,
        "om_entry_norm": om_entry_norm,
        "crab_deg": crab_deg,
        "yaw_dev_deg": yaw_dev_deg,
        "ext_amp_max": ext_amp_max,
        "ext_amp_all": ext_amp_all,
        "v_bin": v_bin,
        "dyn_bin": dyn_bin,
        "asym_bin": asym_bin,
        "k_bin": k_bin,
        "cell_id": cell_id,
        "cell_label": cell_label,
    }


def load_paper_stack(stack: str) -> tuple[dict[str, dict[str, Any]], dict[str, list[list[dict[str, Any]]]]]:
    """Load all unique pairs in px4_paper/<stack> and map every (arm, seed) campaign history to them."""
    stack_dir = PAPER_ROOT / stack
    by_id: dict[str, dict[str, Any]] = {}
    for jp in sorted(stack_dir.rglob("json/*.json")):
        npzp = jp.parent.parent / "npz" / (jp.stem + ".npz")
        if not npzp.exists():
            continue
        feat = compute_pair_features(jp, npzp, stack)
        by_id[feat["pair_id"]] = feat

    campaigns: dict[str, list[list[dict[str, Any]]]] = {}
    for arm in PAPER_ARMS:
        slug = arm.lower().replace("-", "_").replace(" ", "_")
        arm_seeds = []
        for seed in PAPER_SEEDS:
            ck = json.loads((stack_dir / "campaigns" / f"{slug}_s{seed}/checkpoint.json").read_text(encoding="utf-8"))
            seq = []
            for h in ck["history"]:
                pid = h["pair_id"]
                if pid in by_id:
                    rec = dict(by_id[pid])
                    rec["iter"] = int(h["iter"])
                    rec["seed"] = seed
                    rec["arm"] = arm
                    seq.append(rec)
            arm_seeds.append(seq)
        campaigns[arm] = arm_seeds
    return by_id, campaigns


def load_stage1_stack(stack: str) -> dict[str, dict[str, Any]]:
    sub = "mcnn_explore1" if stack == "mc_nn_control" else "raptor_explore1"
    droot = STAGE1_ROOT / sub
    out = {}
    for jp in sorted((droot / "json").glob("*.json")):
        npzp = droot / "npz" / (jp.stem + ".npz")
        if not npzp.exists():
            continue
        feat = compute_pair_features(jp, npzp, stack)
        out[feat["pair_id"]] = feat
    return out


def eval_nc_metrics_on_subset(recs: list[dict[str, Any]], label: str) -> dict[str, Any]:
    valid = [r for r in recs if r["verdict"] in ("PASS", "FAILURE")]
    if len(valid) < 5:
        return {"label": label, "n": len(valid)}

    hx = np.array([r["H_x"] for r in valid], dtype=np.float64)
    hx_stl = np.array([r["H_x_stl"] for r in valid], dtype=np.float64)
    bu = np.array([r["B_u"] for r in valid], dtype=np.float64)
    y_fail = np.array([1 if r["verdict"] == "FAILURE" else 0 for r in valid], dtype=np.int32)
    y_low20 = np.array([1 if r["rho_N"] < 0.20 else 0 for r in valid], dtype=np.int32)
    deg = np.array([r["deg"] for r in valid], dtype=np.float64)
    neg_rho = np.array([-r["rho_N"] for r in valid], dtype=np.float64)

    feats: dict[str, np.ndarray] = {
        "H_x": hx,
        "H_x_stl": hx_stl,
        "B_u": bu,
        "e_early": np.array([r["e_early"] for r in valid], dtype=np.float64),
        "e_late": np.array([r["e_late"] for r in valid], dtype=np.float64),
        "e_tail": np.array([r["e_tail"] for r in valid], dtype=np.float64),
        "nc_ratio": np.array([r["nc_ratio"] for r in valid], dtype=np.float64),
        "nc_tail_ratio": np.array([r["nc_tail_ratio"] for r in valid], dtype=np.float64),
        "nc_pos_growth": np.array([r["nc_pos_growth"] for r in valid], dtype=np.float64),
        "nc_pos_growth_late": np.array([r["nc_pos_growth_late"] for r in valid], dtype=np.float64),
    }
    # Add fusion candidates (rank-sum & product)
    rhx = pct_rank(hx)
    feats["rank(Hx)+rank(e_late)"] = 0.5 * rhx + 0.5 * pct_rank(feats["e_late"])
    feats["rank(Hx)+rank(nc_ratio)"] = 0.5 * rhx + 0.5 * pct_rank(feats["nc_ratio"])
    feats["rank(Hx)+rank(nc_pos_growth)"] = 0.5 * rhx + 0.5 * pct_rank(feats["nc_pos_growth"])
    feats["Hx*(1+nc_ratio)"] = hx * (1.0 + np.clip(feats["nc_ratio"], 0.0, 10.0))
    feats["Hx*(1+e_late)"] = hx * (1.0 + feats["e_late"])
    feats["Hx*(1+nc_pos_growth)"] = hx * (1.0 + feats["nc_pos_growth"])

    rows = {}
    for k, arr in feats.items():
        rows[k] = {
            "sp_vs_Hx": round(spearman(arr, hx), 4),
            "sp_vs_deg": round(spearman(arr, deg), 4),
            "sp_vs_negRho": round(spearman(arr, neg_rho), 4),
            "auc_fail": round(auroc(arr, y_fail), 4) if not math.isnan(auroc(arr, y_fail)) else None,
            "auc_lt020": round(auroc(arr, y_low20), 4) if not math.isnan(auroc(arr, y_low20)) else None,
        }

    # K=2 e_reentry check
    k2 = [r for r in valid if r["k_switches"] == 2 and np.isfinite(r["e_reentry"])]
    re_info = None
    if len(k2) >= 5:
        re_arr = np.array([r["e_reentry"] for r in k2], dtype=np.float64)
        re_hx = np.array([r["H_x"] for r in k2], dtype=np.float64)
        re_deg = np.array([r["deg"] for r in k2], dtype=np.float64)
        re_yf = np.array([1 if r["verdict"] == "FAILURE" else 0 for r in k2], dtype=np.int32)
        re_yl = np.array([1 if r["rho_N"] < 0.20 else 0 for r in k2], dtype=np.int32)
        re_info = {
            "n_k2": len(k2),
            "sp_vs_Hx": round(spearman(re_arr, re_hx), 4),
            "sp_vs_deg": round(spearman(re_arr, re_deg), 4),
            "auc_fail": round(auroc(re_arr, re_yf), 4) if not math.isnan(auroc(re_arr, re_yf)) else None,
            "auc_lt020": round(auroc(re_arr, re_yl), 4) if not math.isnan(auroc(re_arr, re_yl)) else None,
        }

    return {"label": label, "n": len(valid), "n_fail": int(np.sum(y_fail)), "features": rows, "e_reentry_k2": re_info}


def eval_local_perturbation_pairs(s1_by_id: dict[str, dict[str, Any]], stack: str) -> dict[str, Any]:
    """
    Evaluate directional accuracy on Stage 1 local single-step perturbation pairs:
    When child worsens rho_N relative to parent (rho_N_child < rho_N_parent - 0.01), does score(child) > score(parent)?
    And vice versa when child improves rho_N (rho_N_child > rho_N_parent + 0.01)!
    """
    pairs = []
    for r in s1_by_id.values():
        pid = r.get("parent_pair_id")
        if pid and pid in s1_by_id:
            par = s1_by_id[pid]
            if r["verdict"] in ("PASS", "FAILURE") and par["verdict"] in ("PASS", "FAILURE"):
                pairs.append((par, r))

    # Also compute pool ranks across all valid Stage 1 pairs in this stack for rank-fusion checks
    all_v = [r for r in s1_by_id.values() if r["verdict"] in ("PASS", "FAILURE")]
    ids = [r["pair_id"] for r in all_v]
    idx_map = {pid: i for i, pid in enumerate(ids)}
    hx_r = pct_rank(np.array([r["H_x"] for r in all_v]))
    el_r = pct_rank(np.array([r["e_late"] for r in all_v]))
    nc_r = pct_rank(np.array([r["nc_ratio"] for r in all_v]))
    pg_r = pct_rank(np.array([r["nc_pos_growth"] for r in all_v]))

    def _get_score(r: dict[str, Any], name: str) -> float:
        i = idx_map[r["pair_id"]]
        if name == "H_x": return r["H_x"]
        if name == "H_x_stl": return r["H_x_stl"]
        if name == "B_u": return r["B_u"]
        if name == "e_early": return r["e_early"]
        if name == "e_late": return r["e_late"]
        if name == "e_tail": return r["e_tail"]
        if name == "nc_ratio": return r["nc_ratio"]
        if name == "nc_tail_ratio": return r["nc_tail_ratio"]
        if name == "nc_pos_growth": return r["nc_pos_growth"]
        if name == "nc_pos_growth_late": return r["nc_pos_growth_late"]
        if name == "rank(Hx)+rank(e_late)": return float(0.5 * hx_r[i] + 0.5 * el_r[i])
        if name == "rank(Hx)+rank(nc_ratio)": return float(0.5 * hx_r[i] + 0.5 * nc_r[i])
        if name == "rank(Hx)+rank(nc_pos_growth)": return float(0.5 * hx_r[i] + 0.5 * pg_r[i])
        if name == "Hx*(1+nc_ratio)": return float(r["H_x"] * (1.0 + min(10.0, max(0.0, r["nc_ratio"]))))
        if name == "Hx*(1+e_late)": return float(r["H_x"] * (1.0 + r["e_late"]))
        if name == "Hx*(1+nc_pos_growth)": return float(r["H_x"] * (1.0 + r["nc_pos_growth"]))
        raise ValueError(name)

    cand_names = [
        "H_x", "H_x_stl", "B_u", "e_early", "e_late", "e_tail", "nc_ratio", "nc_tail_ratio",
        "nc_pos_growth", "nc_pos_growth_late",
        "rank(Hx)+rank(e_late)", "rank(Hx)+rank(nc_ratio)", "rank(Hx)+rank(nc_pos_growth)",
        "Hx*(1+nc_ratio)", "Hx*(1+e_late)", "Hx*(1+nc_pos_growth)",
    ]
    res = {}
    for cn in cand_names:
        hits = 0
        tot = 0
        for par, ch in pairs:
            drho = ch["rho_N"] - par["rho_N"]  # < 0 means child degraded (worse!)
            if abs(drho) < 1e-4:
                continue
            tot += 1
            ds = _get_score(ch, cn) - _get_score(par, cn)
            if (drho < 0 and ds > 0) or (drho > 0 and ds < 0):
                hits += 1
        res[cn] = {"hits": hits, "tot": tot, "acc_pct": round(100.0 * hits / max(1, tot), 1)}
    return {"stack": stack, "n_pairs": len(pairs), "scores": res}


def main() -> None:
    report: dict[str, Any] = {}

    # 1) Load all datasets
    for stack in ("mc_nn_control", "mc_raptor"):
        by_id, campaigns = load_paper_stack(stack)
        s1_by_id = load_stage1_stack(stack)
        all_recs = list(by_id.values())
        valid_recs = [r for r in all_recs if r["verdict"] in ("PASS", "FAILURE")]
        pass_recs = [r for r in valid_recs if r["verdict"] == "PASS"]
        plat_recs = [r for r in pass_recs if r["rho_N"] >= 0.50]
        rnd_recs = [r for seq in campaigns["Random-Uniform"] for r in seq if r["verdict"] in ("PASS", "FAILURE")]
        rnd_plat = [r for r in rnd_recs if r["verdict"] == "PASS" and r["rho_N"] >= 0.50]

        print(f"\n==================== {stack} (Paper N={len(valid_recs)}, Stage1 N={len(s1_by_id)}) ====================")

        # --- TEST A: Non-Contraction Diagnostics ---
        nc_all = eval_nc_metrics_on_subset(valid_recs, "all_valid")
        nc_pass = eval_nc_metrics_on_subset(pass_recs, "pass_only")
        nc_plat = eval_nc_metrics_on_subset(plat_recs, "plateau_ge050")
        nc_rnd = eval_nc_metrics_on_subset(rnd_recs, "random_only")
        nc_rnd_plat = eval_nc_metrics_on_subset(rnd_plat, "random_plateau")
        lp_eval = eval_local_perturbation_pairs(s1_by_id, stack)

        print(f"\n[TEST A] Non-Contraction vs H_x ({stack}):")
        print(f"{'Feature':28s} | {'All:spHx':8s} {'spDeg':7s} {'AUC_F':7s} {'AUC<.2':7s} | {'Plat(n='+str(len(plat_recs))+'):spHx':14s} {'spDeg':7s} | {'RndPl:spDeg':11s} | {'S1 LocAcc':9s}")
        for fn in nc_all["features"]:
            fa = nc_all["features"][fn]
            fp = nc_plat["features"][fn] if "features" in nc_plat else {}
            frp = nc_rnd_plat["features"][fn] if "features" in nc_rnd_plat else {}
            lp = lp_eval["scores"].get(fn, {})
            def _f(v):
                return f"{v:+7.3f}" if (v is not None and not math.isnan(v)) else "    nan"
            print(
                f"{fn:28s} | {_f(fa['sp_vs_Hx']):>8s} {_f(fa['sp_vs_deg'])} {_f(fa['auc_fail'])} {_f(fa['auc_lt020'])} | "
                f"{_f(fp.get('sp_vs_Hx')):>14s} {_f(fp.get('sp_vs_deg'))} | {_f(frp.get('sp_vs_deg')):>11s} | "
                f"{lp.get('hits',0)}/{lp.get('tot',0)} ({lp.get('acc_pct',0):4.1f}%)"
            )
        if nc_all["e_reentry_k2"]:
            print("  K=2 e_reentry (all valid):", nc_all["e_reentry_k2"])
        if nc_plat.get("e_reentry_k2"):
            print("  K=2 e_reentry (plateau>=0.50):", nc_plat["e_reentry_k2"])

        # Damped low-speed wind wobble vs Diverging high-speed dynamic ridge comparison!
        # Specifically compare:
        #   Group 1 (Damped plateau traps): PASS, rho_N >= 0.50, speed_cmd < 0.5*v_max, B_u >= 0.45
        #   Group 2 (High-speed mild/transition ridge): PASS, 0 < rho_N < 0.35, speed_cmd >= 0.65*v_max
        #   Group 3 (True FAILURE): verdict == FAILURE
        #   Plus exact cold-start seeds I01, I02, I03!
        vmax = float(STACK_BOUNDS[stack]["speed_max"])
        g_damped_trap = [r for r in pass_recs if r["rho_N"] >= 0.50 and r["speed_cmd"] < 0.5 * vmax and r["B_u"] >= 0.45]
        g_high_plat = [r for r in pass_recs if r["rho_N"] >= 0.50 and r["speed_cmd"] >= 0.65 * vmax]
        g_near_fail = [r for r in pass_recs if r["rho_N"] < 0.25 and r["speed_cmd"] >= 0.65 * vmax]
        g_fail = [r for r in valid_recs if r["verdict"] == "FAILURE"]

        print(f"\n[TEST A2] Damped Low-Speed Traps vs High-Speed Plateau / Near-Fail / Failure ({stack}):")
        group_summary = {}
        for gname, grecs in [
            ("Damped_LowSpd_HighBu_Trap(rN>=.5)", g_damped_trap),
            ("HighSpd_Plateau(rN>=.5,v>=.65vm)", g_high_plat),
            ("HighSpd_NearFail(rN<.25,v>=.65vm)", g_near_fail),
            ("True_FAILURE", g_fail),
        ]:
            if not grecs:
                continue
            gs = {
                "n": len(grecs),
                "rho_N": round(float(np.mean([r["rho_N"] for r in grecs])), 3),
                "B_u": round(float(np.mean([r["B_u"] for r in grecs])), 3),
                "H_x": round(float(np.mean([r["H_x"] for r in grecs])), 3),
                "e_early": round(float(np.mean([r["e_early"] for r in grecs])), 3),
                "e_late": round(float(np.mean([r["e_late"] for r in grecs])), 3),
                "nc_ratio": round(float(np.mean([r["nc_ratio"] for r in grecs])), 3),
                "nc_pos_growth": round(float(np.mean([r["nc_pos_growth"] for r in grecs])), 3),
                "nc_pos_growth_late": round(float(np.mean([r["nc_pos_growth_late"] for r in grecs])), 3),
            }
            group_summary[gname] = gs
            print(f"  {gname:36s} (n={gs['n']:3d}): rN={gs['rho_N']:+.3f} Bu={gs['B_u']:.3f} Hx={gs['H_x']:.3f} | "
                  f"e_early={gs['e_early']:.3f} e_late={gs['e_late']:.3f} nc_ratio={gs['nc_ratio']:.3f} "
                  f"nc_pg={gs['nc_pos_growth']:.3f} nc_pg_late={gs['nc_pos_growth_late']:.3f}")

        # AUROC specifically separating HighSpd_NearFail vs Damped_LowSpd_HighBu_Trap, and HighSpd_Plateau vs Damped_Trap!
        trap_vs_near = {}
        if g_damped_trap and g_near_fail:
            comb = g_damped_trap + g_near_fail
            yl = np.array([0] * len(g_damped_trap) + [1] * len(g_near_fail))
            for fn in ("H_x", "B_u", "e_early", "e_late", "nc_ratio", "nc_pos_growth", "nc_pos_growth_late"):
                trap_vs_near[fn] = round(auroc(np.array([r[fn] for r in comb]), yl), 4)
            print(f"  AUROC(HighSpd_NearFail vs LowSpd_Trap): {trap_vs_near}")
        trap_vs_hplat = {}
        if g_damped_trap and g_high_plat:
            comb = g_damped_trap + g_high_plat
            yl = np.array([0] * len(g_damped_trap) + [1] * len(g_high_plat))
            hx_c = np.array([r["H_x"] for r in comb])
            for fn in ("H_x", "B_u", "e_early", "e_late", "nc_ratio", "nc_pos_growth", "nc_pos_growth_late"):
                trap_vs_hplat[fn] = round(auroc(np.array([r[fn] for r in comb]), yl), 4)
            trap_vs_hplat["rank(Hx)+rank(nc_pg)"] = round(auroc(0.5 * pct_rank(hx_c) + 0.5 * pct_rank(np.array([r["nc_pos_growth"] for r in comb])), yl), 4)
            trap_vs_hplat["rank(Hx)+rank(e_late)"] = round(auroc(0.5 * pct_rank(hx_c) + 0.5 * pct_rank(np.array([r["e_late"] for r in comb])), yl), 4)
            trap_vs_hplat["Hx*(1+nc_pg)"] = round(auroc(hx_c * (1.0 + np.array([r["nc_pos_growth"] for r in comb])), yl), 4)
            trap_vs_hplat["Hx*(1+e_late)"] = round(auroc(hx_c * (1.0 + np.array([r["e_late"] for r in comb])), yl), 4)
            print(f"  AUROC(HighSpd_Plateau vs LowSpd_Trap):  {trap_vs_hplat}")

        # K-stratified check (K=1 only vs K=2 only) to verify no K=2 double-switch artifact
        k_strat = {}
        for kval in (1, 2):
            gt_k = [r for r in g_damped_trap if r["k_switches"] == kval]
            gh_k = [r for r in g_high_plat if r["k_switches"] == kval]
            if len(gt_k) >= 3 and len(gh_k) >= 3:
                ck = gt_k + gh_k
                yk = np.array([0] * len(gt_k) + [1] * len(gh_k))
                hxk = np.array([r["H_x"] for r in ck])
                k_strat[f"K={kval}(trap={len(gt_k)},hplat={len(gh_k)})"] = {
                    "H_x": round(auroc(hxk, yk), 4),
                    "B_u": round(auroc(np.array([r["B_u"] for r in ck]), yk), 4),
                    "e_late": round(auroc(np.array([r["e_late"] for r in ck]), yk), 4),
                    "nc_ratio": round(auroc(np.array([r["nc_ratio"] for r in ck]), yk), 4),
                    "nc_pg": round(auroc(np.array([r["nc_pos_growth"] for r in ck]), yk), 4),
                    "Hx*(1+nc_pg)": round(auroc(hxk * (1.0 + np.array([r["nc_pos_growth"] for r in ck])), yk), 4),
                    "rank(Hx)+rank(nc_pg)": round(auroc(0.5 * pct_rank(hxk) + 0.5 * pct_rank(np.array([r["nc_pos_growth"] for r in ck])), yk), 4),
                }
        if k_strat:
            print(f"  K-stratified AUROC(HighSpd_Plateau vs LowSpd_Trap): {k_strat}")

        # Check asym_bin balance under RMS norm sqrt(0.5*(u_wind^2+u_sag^2)) >= 0.50 as alternative calibration
        rms_asym = round(100.0 * np.mean([(r["crab_deg"] >= 45.0) or (math.sqrt(0.5 * ((r["ext_amp_max"])**2)) >= 0.50) for r in rnd_recs]), 1)
        ext_065 = round(100.0 * np.mean([(r["crab_deg"] >= 45.0) or (r["ext_amp_max"] >= 0.65) for r in rnd_recs]), 1)
        print(f"  [Calibration check] asym_bin=1 on Random if max(u_wind,u_sag)>=0.65 (vs 0.50): {ext_065}% (vs {round(100.0 * np.mean([r['asym_bin'] for r in rnd_recs]), 1)}%)")

        print(f"  Shared Cold-Start Seeds ({stack}):")
        for cid in ("I01_mild_straight", "I02_mild_climb_turn", "I03_mild_k2"):
            if cid in by_id:
                r = by_id[cid]
                print(f"    {cid:20s}: rN={r['rho_N']:+.3f} Bu={r['B_u']:.3f} Hx={r['H_x']:.3f} | "
                      f"e_early={r['e_early']:.3f} e_late={r['e_late']:.3f} nc_ratio={r['nc_ratio']:.3f} "
                      f"nc_pg={r['nc_pos_growth']:.3f} cell={r['cell_label']}")

        # --- TEST B: 16-Cell Zero-Prior Physical Handover Interface Map Phi(c) ---
        print(f"\n[TEST B] 16-Cell Physical Handover Interface Map Audit ({stack}):")
        # Bit marginal balance across pure Random-Uniform (checks zero degeneracy of the 4 binary features!)
        bit_balance = {
            "v_bin=1": round(100.0 * np.mean([r["v_bin"] for r in rnd_recs]), 1),
            "dyn_bin=1": round(100.0 * np.mean([r["dyn_bin"] for r in rnd_recs]), 1),
            "asym_bin=1": round(100.0 * np.mean([r["asym_bin"] for r in rnd_recs]), 1),
            "k_bin=1": round(100.0 * np.mean([r["k_bin"] for r in rnd_recs]), 1),
            "crab>=45_pct": round(100.0 * np.mean([r["crab_deg"] >= 45.0 for r in rnd_recs]), 1),
            "ext_amp>=0.5_pct": round(100.0 * np.mean([r["ext_amp_max"] >= 0.50 for r in rnd_recs]), 1),
        }
        print(f"  Random-Uniform bit balance (n={len(rnd_recs)}): {bit_balance}")

        arm_cov = {}
        print(f"  {'Arm':16s} | {'Cells/Seed (m+-s)':17s} | {'PerSeed Cells':18s} | {'Union/16':8s} | {'FailCells(u)':12s} | {'Top2Share%':10s}")
        for arm in PAPER_ARMS:
            per_seed_cov = []
            per_seed_top2 = []
            union_cells = set()
            fail_cells = set()
            per_seed_details = []
            for s_idx, seq in enumerate(campaigns[arm]):
                vseq = [r for r in seq if r["verdict"] in ("PASS", "FAILURE")]
                cc = Counter(r["cell_label"] for r in vseq)
                fc = Counter(r["cell_label"] for r in vseq if r["verdict"] == "FAILURE")
                per_seed_cov.append(len(cc))
                union_cells.update(cc.keys())
                fail_cells.update(fc.keys())
                top2 = sum(cnt for _, cnt in cc.most_common(2))
                top2_pct = 100.0 * top2 / max(1, len(vseq))
                per_seed_top2.append(top2_pct)
                per_seed_details.append({
                    "seed": PAPER_SEEDS[s_idx],
                    "n_cells": len(cc),
                    "n_fail": sum(fc.values()),
                    "n_fail_cells": len(fc),
                    "top2_share_pct": round(top2_pct, 1),
                    "top3_cells": cc.most_common(3),
                    "fail_cell_counts": dict(fc),
                })
            arm_cov[arm] = {
                "mean_cells": round(float(np.mean(per_seed_cov)), 2),
                "std_cells": round(float(np.std(per_seed_cov, ddof=0)), 2),
                "per_seed_cells": per_seed_cov,
                "union_cells": len(union_cells),
                "union_fail_cells": len(fail_cells),
                "mean_top2_share_pct": round(float(np.mean(per_seed_top2)), 1),
                "per_seed_details": per_seed_details,
            }
            print(
                f"  {arm:16s} | {arm_cov[arm]['mean_cells']:5.2f} +- {arm_cov[arm]['std_cells']:<8.2f} | "
                f"{str(per_seed_cov):18s} | {len(union_cells):2d}/16    | {len(fail_cells):2d}/16        | "
                f"{arm_cov[arm]['mean_top2_share_pct']:6.1f}%"
            )

        # Print detailed per-seed concentration for Abl-Hx-Only (especially RAPTOR s4=0 fail and s5=19 fail!)
        print(f"\n  [Deep Dive] Abl-Hx-Only per-seed 16-cell concentration ({stack}):")
        for det in arm_cov["Abl-Hx-Only"]["per_seed_details"]:
            print(f"    s{det['seed'] % 10}: cells={det['n_cells']:2d}/16 fail={det['n_fail']:2d} (in {det['n_fail_cells']} cells) "
                  f"top2_share={det['top2_share_pct']:5.1f}% top3={det['top3_cells']} fail_cells={det['fail_cell_counts']}")

        # Cell-by-signature matrix across ALL valid pairs in this stack!
        cell_stats: dict[str, dict[str, Any]] = {}
        sig_to_cells: dict[str, Counter] = defaultdict(Counter)
        for cid in range(16):
            v_b, d_b, a_b, k_b = (cid >> 3) & 1, (cid >> 2) & 1, (cid >> 1) & 1, cid & 1
            clab = f"V{v_b}D{d_b}A{a_b}K{k_b + 1}"
            crecs = [r for r in valid_recs if r["cell_id"] == cid]
            frecs = [r for r in crecs if r["verdict"] == "FAILURE"]
            sigs = Counter(r["failure_signature"] for r in frecs if r["failure_signature"])
            for sg, cnt in sigs.items():
                sig_to_cells[sg][clab] += cnt
            cell_stats[clab] = {
                "n_valid": len(crecs),
                "n_fail": len(frecs),
                "fail_rate_pct": round(100.0 * len(frecs) / len(crecs), 1) if crecs else 0.0,
                "signatures": dict(sigs),
                "mean_rho_N": round(float(np.mean([r["rho_N"] for r in crecs])), 3) if crecs else None,
            }

        print(f"\n  [Cell-by-Signature Map] All 16 physical cells ({stack}, N={len(valid_recs)}):")
        for clab, cs in cell_stats.items():
            if cs["n_valid"] > 0 or cs["n_fail"] > 0:
                print(f"    {clab}: n={cs['n_valid']:3d} fail={cs['n_fail']:3d} ({cs['fail_rate_pct']:5.1f}%) "
                      f"mean_rN={cs['mean_rho_N']:+.3f} sigs={cs['signatures']}")
        print(f"  Signature -> Cells distribution ({stack}):")
        for sg, cc in sorted(sig_to_cells.items()):
            print(f"    {sg:10s} (tot={sum(cc.values()):3d}, in {len(cc):2d} cells): {cc.most_common(5)}")

        report[stack] = {
            "n_paper_valid": len(valid_recs),
            "n_stage1": len(s1_by_id),
            "test_a": {
                "all_valid": nc_all,
                "pass_only": nc_pass,
                "plateau_ge050": nc_plat,
                "random_only": nc_rnd,
                "random_plateau": nc_rnd_plat,
                "stage1_local_pert": lp_eval,
                "group_comparison": group_summary,
                "auroc_nearfail_vs_trap": trap_vs_near,
                "auroc_highplat_vs_trap": trap_vs_hplat,
            },
            "test_b": {
                "random_bit_balance": bit_balance,
                "arm_coverage": arm_cov,
                "cell_stats": cell_stats,
                "sig_to_cells": {k: dict(v) for k, v in sig_to_cells.items()},
            },
        }

    # Combined 15 Stage 1 local perturbation pairs across both stacks!
    comb_lp = {}
    s1_m = report["mc_nn_control"]["test_a"]["stage1_local_pert"]["scores"]
    s1_r = report["mc_raptor"]["test_a"]["stage1_local_pert"]["scores"]
    print("\n==================== COMBINED STAGE 1 LOCAL PERTURBATION PAIRS (15 pairs) ====================")
    for fn in s1_m:
        h = s1_m[fn]["hits"] + s1_r[fn]["hits"]
        t = s1_m[fn]["tot"] + s1_r[fn]["tot"]
        comb_lp[fn] = {"hits": h, "tot": t, "acc_pct": round(100.0 * h / max(1, t), 1)}
        print(f"  {fn:28s}: {h:2d}/{t:2d} ({comb_lp[fn]['acc_pct']:5.1f}%) | MCNN={s1_m[fn]['hits']}/{s1_m[fn]['tot']} RAPTOR={s1_r[fn]['hits']}/{s1_r[fn]['tot']}")
    report["combined_stage1_local_pert"] = comb_lp

    out_json = PAPER_ROOT / "offline_qd_nc_diagnostic.json"
    out_json.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\nSaved full diagnostic JSON -> {out_json}")


if __name__ == "__main__":
    main()
