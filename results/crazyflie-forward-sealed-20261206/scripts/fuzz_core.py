#!/usr/bin/env python3
"""
Core modular fuzzing library for forward-first Crazyflie method polishing.
Supports:
- Full 4-dim continuous input space + sparse/calm indoor regime
- Benign mild initial seeds (zero hindsight / zero bug-tailored scripts)
- Pluggable B_u formulas, H_x formulas, fusion/scheduling strategies, and mutation operators
- Pure external 6-DoF metrics: FailCount, TTFF, ValidRate, DivMod, AUC_Fail, AUC_Div
"""
from __future__ import annotations

import atexit
import copy
import json
import math
import random
import subprocess
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

from stats_utils import det_seed, rank_norm, spearman_corr

ROOT = Path("/Users/jacksonwang/Projects/flight-control-atlas/output/crazyflie-forward-fuzz-20261204")
WORKER_BIN = ROOT / "build/cf_forward_worker"

# Full 4-dim continuous input bounds
BOUNDS_FULL: Dict[str, Tuple[float, float]] = {
    "dx1": (-2.0, 2.0), "dy1": (-2.0, 2.0), "dz1": (-0.5, 0.5), "v1": (0.30, 1.80), "yaw1": (-180.0, 180.0),
    "dx2": (-2.0, 2.0), "dy2": (-2.0, 2.0), "dz2": (-0.5, 0.5), "v2": (0.30, 1.80), "yaw2": (-180.0, 180.0),
    "dx3": (-2.0, 2.0), "dy3": (-2.0, 2.0), "dz3": (-0.5, 0.5), "v3": (0.30, 1.80), "yaw3": (-180.0, 180.0),
    "blend": (0.0, 0.80),
    "t_sw1": (1.20, 5.50),
    "dt_n1": (0.35, 2.00),
    "dt_c2": (0.30, 1.80),
    "wx": (-2.2, 2.2), "wy": (-2.2, 2.2), "wz": (-0.5, 0.5),
    "gx": (-2.2, 2.2), "gy": (-2.2, 2.2), "gz": (-0.5, 0.5),
    "t_gust_rel": (-0.25, 0.60), "gust_dur": (0.15, 0.70),
    "mass_scale": (0.90, 1.22),
    "com_x_mm": (-3.5, 3.5), "com_y_mm": (-3.5, 3.5),
    "thrust_scale": (0.88, 1.05),
    "motor_asym": (-0.03, 0.03),
}

# Tighter realistic indoor mocap bounds (sparse failure stress test!)
BOUNDS_SPARSE: Dict[str, Tuple[float, float]] = {
    "dx1": (-1.5, 1.5), "dy1": (-1.5, 1.5), "dz1": (-0.35, 0.35), "v1": (0.30, 1.35), "yaw1": (-45.0, 45.0),
    "dx2": (-1.5, 1.5), "dy2": (-1.5, 1.5), "dz2": (-0.35, 0.35), "v2": (0.30, 1.35), "yaw2": (-45.0, 45.0),
    "dx3": (-1.5, 1.5), "dy3": (-1.5, 1.5), "dz3": (-0.35, 0.35), "v3": (0.30, 1.35), "yaw3": (-45.0, 45.0),
    "blend": (0.0, 0.75),
    "t_sw1": (1.20, 5.20),
    "dt_n1": (0.35, 2.00),
    "dt_c2": (0.30, 1.80),
    "wx": (-1.4, 1.4), "wy": (-1.4, 1.4), "wz": (-0.3, 0.3),
    "gx": (-1.4, 1.4), "gy": (-1.4, 1.4), "gz": (-0.3, 0.3),
    "t_gust_rel": (-0.20, 0.50), "gust_dur": (0.15, 0.65),
    "mass_scale": (0.93, 1.15),
    "com_x_mm": (-2.5, 2.5), "com_y_mm": (-2.5, 2.5),
    "thrust_scale": (0.91, 1.04),
    "motor_asym": (-0.025, 0.025),
}

# Calm indoor operational regime (realistic gentle flight: >90% PASS, <7% random failures!)
BOUNDS_CALM: Dict[str, Tuple[float, float]] = {
    "dx1": (-1.5, 1.5), "dy1": (-1.5, 1.5), "dz1": (-0.35, 0.35), "v1": (0.30, 1.05), "yaw1": (-30.0, 30.0),
    "dx2": (-1.5, 1.5), "dy2": (-1.5, 1.5), "dz2": (-0.35, 0.35), "v2": (0.30, 1.05), "yaw2": (-30.0, 30.0),
    "dx3": (-1.5, 1.5), "dy3": (-1.5, 1.5), "dz3": (-0.35, 0.35), "v3": (0.30, 1.05), "yaw3": (-30.0, 30.0),
    "blend": (0.0, 0.75),
    "t_sw1": (1.20, 5.20),
    "dt_n1": (0.35, 2.00),
    "dt_c2": (0.30, 1.80),
    "wx": (-1.0, 1.0), "wy": (-1.0, 1.0), "wz": (-0.3, 0.3),
    "gx": (-1.0, 1.0), "gy": (-1.0, 1.0), "gz": (-0.3, 0.3),
    "t_gust_rel": (-0.20, 0.50), "gust_dur": (0.15, 0.65),
    "mass_scale": (0.93, 1.15),
    "com_x_mm": (-2.5, 2.5), "com_y_mm": (-2.5, 2.5),
    "thrust_scale": (0.91, 1.04),
    "motor_asym": (-0.025, 0.025),
}

BLOCKS = {
    "traj": ["dx1", "dy1", "dz1", "v1", "yaw1", "dx2", "dy2", "dz2", "v2", "yaw2",
             "dx3", "dy3", "dz3", "v3", "yaw3", "blend"],
    "switch": ["t_sw1", "dt_n1", "dt_c2"],
    "wind": ["wx", "wy", "wz", "gx", "gy", "gz", "t_gust_rel", "gust_dur"],
    "plant": ["mass_scale", "com_x_mm", "com_y_mm", "thrust_scale", "motor_asym"],
}
ALL_CONT_KEYS = list(BOUNDS_FULL.keys())

# Benchmark suite definitions: (name, stack_id, regime)
TESTBEDS = {
    "CF_PktPID_Full":     (0, "full"),
    "CF_OrigPID_Full":    (1, "full"),
    "CF_OrigMel_Full":    (2, "full"),
    "CF_OrigINDI_Full":   (3, "full"),
    "CF_OrigMel_Sparse":  (2, "sparse"),
    "CF_OrigPID_Sparse":  (1, "sparse"),
    "CF_OrigINDI_Sparse": (3, "sparse"),
    "CF_PktPID_Calm":     (0, "calm"),
    "CF_OrigPID_Calm":    (1, "calm"),
    "CF_OrigMel_Calm":    (2, "calm"),
    "CF_OrigINDI_Calm":   (3, "calm"),
}


def get_bounds(regime: str) -> Dict[str, Tuple[float, float]]:
    if regime == "sparse":
        return BOUNDS_SPARSE
    if regime == "calm":
        return BOUNDS_CALM
    return BOUNDS_FULL


def make_lhs_seeds(stack: int, regime: str, n_init: int, rng: random.Random) -> List[dict]:
    """Stratified Latin-Hypercube initial corpus spanning the 4-dim legal input space (zero prior)."""
    bounds = get_bounds(regime)
    keys = list(bounds.keys())
    perms = {k: list(range(n_init)) for k in keys}
    for k in keys:
        rng.shuffle(perms[k])
    seeds = []
    for i in range(n_init):
        cfg = {"stack": stack, "z0": 2.0, "n_switches": 1 if (i % 3 != 2) else 2}
        for k in keys:
            lo, hi = bounds[k]
            u = (perms[k][i] + rng.random()) / n_init
            cfg[k] = lo + u * (hi - lo)
        seeds.append(cfg)
    return seeds


def make_benign_seeds(stack: int) -> List[dict]:
    """3 mild, completely legal, passing 3D handover missions (zero bug prior)."""
    base = {
        "stack": stack, "z0": 2.0,
        "dx1": 0.8, "dy1": 0.0, "dz1": 0.0, "v1": 0.50, "yaw1": 0.0,
        "dx2": 0.0, "dy2": 0.8, "dz2": 0.0, "v2": 0.50, "yaw2": 0.0,
        "dx3": -0.8, "dy3": 0.0, "dz3": 0.0, "v3": 0.50, "yaw3": 0.0,
        "blend": 0.25,
        "n_switches": 1, "t_sw1": 2.2, "dt_n1": 1.0, "dt_c2": 0.6,
        "wx": 0.0, "wy": 0.0, "wz": 0.0,
        "gx": 0.0, "gy": 0.0, "gz": 0.0, "t_gust_rel": 0.05, "gust_dur": 0.35,
        "mass_scale": 1.0, "com_x_mm": 0.0, "com_y_mm": 0.0,
        "thrust_scale": 1.0, "motor_asym": 0.0,
    }
    s1 = dict(base)
    s2 = dict(base, dx1=0.6, dy1=0.5, dz1=0.1, v1=0.55, dx2=-0.5, dy2=0.5, dz2=-0.1, v2=0.55,
              dx3=-0.2, dy3=-0.6, dz3=0.0, v3=0.50, t_sw1=3.0, blend=0.35)
    s3 = dict(base, dx1=0.5, dy1=-0.4, dz1=-0.1, v1=0.45, dx2=0.5, dy2=0.4, dz2=0.1, v2=0.45,
              dx3=0.0, dy3=0.4, dz3=0.0, v3=0.45, t_sw1=1.8, blend=0.15)
    return [s1, s2, s3]


def cfg_to_cmd(cfg: dict) -> str:
    parts = []
    for k, v in cfg.items():
        if isinstance(v, int):
            parts.append(f"{k}={v}")
        else:
            parts.append(f"{k}={v:.5f}")
    return " ".join(parts)


class WorkerClient:
    def __init__(self):
        self.proc = subprocess.Popen(
            [str(WORKER_BIN)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def eval(self, cfg: dict) -> dict:
        assert self.proc.stdin and self.proc.stdout
        self.proc.stdin.write(cfg_to_cmd(cfg) + "\n")
        self.proc.stdin.flush()
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError("Worker exited unexpectedly")
        res = json.loads(line)
        res["cfg"] = copy.deepcopy(cfg)
        return res

    def close(self):
        if self.proc.poll() is None:
            try:
                assert self.proc.stdin
                self.proc.stdin.write("QUIT\n")
                self.proc.stdin.flush()
            except Exception:
                pass
            self.proc.wait(timeout=5)


_CLIENT: Optional[WorkerClient] = None


def init_worker_proc():
    global _CLIENT
    _CLIENT = WorkerClient()
    atexit.register(_CLIENT.close)


def get_worker() -> WorkerClient:
    assert _CLIENT is not None
    return _CLIENT


def sample_uniform_cfg(rng: random.Random, stack: int, regime: str) -> dict:
    bounds = get_bounds(regime)
    cfg = {"stack": stack, "z0": 2.0, "n_switches": 1 if rng.random() < 0.65 else 2}
    for k, (lo, hi) in bounds.items():
        cfg[k] = rng.uniform(lo, hi)
    return cfg


def clip_cfg(cfg: dict, regime: str) -> dict:
    bounds = get_bounds(regime)
    out = dict(cfg)
    for k, (lo, hi) in bounds.items():
        if out[k] < lo:
            out[k] = lo
        elif out[k] > hi:
            out[k] = hi
    out["n_switches"] = 2 if out["n_switches"] >= 2 else 1
    return out


# ---------------- Pure External Physical Diversity Signature (Zero Code Prior) ----------------
def failure_signature(ev: dict) -> Optional[Tuple]:
    """Pure external 6-DoF physical breach signature for measuring discovery diversity."""
    if ev["verdict"] != "FAILURE":
        return None
    h = ev["handover"]
    z_tag = "z_up" if (h["rho_z"] <= 0.0 and h["max_dz_up"] > h["max_dz_down"]) else ("z_dn" if h["rho_z"] <= 0.0 else "")
    xy_tag = "xy" if h["rho_xy"] <= 0.0 else ""
    th_tag = "th" if h["rho_theta"] <= 0.0 else ""
    om_tag = "om" if h["rho_omega"] <= 0.0 else ""
    hard_tag = f"hard{h['fail_code']}" if h["hard_fail"] else "env"
    sw_tag = f"K{ev['cfg']['n_switches']}"
    # Also coarse entry regime: low vs high speed (<0.7 vs >=0.7 m/s)
    spd_tag = "hiV" if ev["entry"]["speed_3d"] >= 0.70 else "loV"
    return (hard_tag, z_tag, xy_tag, th_tag, om_tag, sw_tag, spd_tag)


def failure_primary_modality(ev: dict) -> Optional[str]:
    if ev["verdict"] != "FAILURE":
        return None
    h = ev["handover"]
    if h["hard_fail"]:
        return "hard_ground" if h["fail_code"] == 1 else "hard_flip"
    mods = [
        ("z_up" if h["max_dz_up"] > h["max_dz_down"] else "z_dn", h["rho_z"]),
        ("xy", h["rho_xy"]),
        ("theta", h["rho_theta"]),
        ("omega", h["rho_omega"]),
    ]
    mods.sort(key=lambda x: x[1])
    return mods[0][0]


def failure_mechanism(ev: dict) -> Tuple[Optional[str], Optional[str]]:
    """
    Unified cross-platform Mech signature matching PX4 FINAL_PX4_SEALED_REPORT.md:
      (stage x channel) where:
        stage in {'K1', 'K2_return', 'K2_reentry'} (K=2 failing before t_exit1 merges into 'K1')
        channel in {'z', 'xy', 'theta', 'omega'}
      Returns (mech_first_breach, mech_global_dom).
    """
    if ev["verdict"] != "FAILURE":
        return None, None
    h = ev["handover"]
    cfg = ev["cfg"]
    t_sw1 = float(ev.get("t_sw1", cfg["t_sw1"]))
    t_fail = float(h.get("t_fail", -1.0))
    n_sw = int(cfg.get("n_switches", 1))
    if n_sw <= 1 or t_fail < 0.0:
        stage = "K1"
    else:
        dt_n1 = max(0.30, min(2.50, float(cfg.get("dt_n1", 1.0))))
        dt_c2 = max(0.25, min(2.50, float(cfg.get("dt_c2", 0.6))))
        t_exit1 = t_sw1 + dt_n1
        t_sw2 = t_exit1 + dt_c2
        if t_fail < t_exit1:
            stage = "K1"
        elif t_fail < t_sw2:
            stage = "K2_return"
        else:
            stage = "K2_reentry"

    dom_mods = [("z", h["rho_z"]), ("xy", h["rho_xy"]), ("theta", h["rho_theta"]), ("omega", h["rho_omega"])]
    dom_mods.sort(key=lambda x: x[1])
    ch_dom = dom_mods[0][0]

    fc = int(h.get("fail_code", 0))
    if fc in (1, 4):
        ch_first = "z"
    elif fc == 5:
        ch_first = "xy"
    elif fc in (2, 6):
        ch_first = "theta"
    elif fc == 7:
        ch_first = "omega"
    else:
        ch_first = ch_dom
    return f"{stage}_{ch_first}", f"{stage}_{ch_dom}"


def interface_cell(ev: dict, regime: str) -> int:
    """Zero-prior 16-cell Physical Handover Interface Descriptor Phi(c) in {0,1}^4."""
    bounds = get_bounds(regime)
    cfg = ev["cfg"]
    ent = ev["entry"]

    v_max = bounds["v1"][1]
    v_bin = 1 if ent["speed_3d"] >= 0.50 * v_max else 0

    dyn_bin = 1 if (ent["tilt_deg"] >= 0.15 * 47.0 or ent["omega_dps"] >= 0.15 * 500.0) else 0

    # Normalized external wind + airframe asymmetry magnitude relative to legal envelope
    w_max = math.sqrt(bounds["wx"][1] ** 2 + bounds["wy"][1] ** 2 + bounds["wz"][1] ** 2)
    g_max = math.sqrt(bounds["gx"][1] ** 2 + bounds["gy"][1] ** 2 + bounds["gz"][1] ** 2)
    w_norm = math.sqrt(cfg["wx"] ** 2 + cfg["wy"] ** 2 + cfg["wz"] ** 2) / max(w_max, 1e-6)
    g_norm = math.sqrt(cfg["gx"] ** 2 + cfg["gy"] ** 2 + cfg["gz"] ** 2) / max(g_max, 1e-6)
    m_lo, m_hi = bounds["mass_scale"]
    m_norm = abs(cfg["mass_scale"] - 1.0) / max(abs(m_hi - 1.0), abs(1.0 - m_lo), 1e-6)
    cx_norm = math.hypot(cfg["com_x_mm"], cfg["com_y_mm"]) / max(math.hypot(bounds["com_x_mm"][1], bounds["com_y_mm"][1]), 1e-6)
    ts_lo, ts_hi = bounds["thrust_scale"]
    ts_norm = abs(cfg["thrust_scale"] - 1.0) / max(abs(1.0 - ts_lo), abs(ts_hi - 1.0), 1e-6)
    env_asym = math.sqrt((w_norm ** 2 + g_norm ** 2 + m_norm ** 2 + cx_norm ** 2 + ts_norm ** 2) / 5.0)
    asym_bin = 1 if (abs(ent["yaw_deg"]) >= 45.0 or env_asym >= 0.55) else 0

    k_bin = 1 if cfg["n_switches"] >= 2 else 0
    return (v_bin << 3) | (dyn_bin << 2) | (asym_bin << 1) | k_bin


def mutate_cov_expand(parent_ev: dict, rng: random.Random, regime: str) -> dict:
    """Zero-prior cross-block exploratory mutation to reach uncovered physical interface cells."""
    bounds = get_bounds(regime)
    cfg = copy.deepcopy(parent_ev["cfg"])
    n_blk = 2 if rng.random() < 0.65 else 3
    blks = rng.sample(list(BLOCKS.keys()), n_blk)
    for b in blks:
        if rng.random() < 0.35:
            # Uniform resample of the entire physical block within legal bounds
            for k in BLOCKS[b]:
                lo, hi = bounds[k]
                cfg[k] = rng.uniform(lo, hi)
        else:
            for k in BLOCKS[b]:
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, 0.35 * (hi - lo))
    if rng.random() < 0.45:
        cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
    return clip_cfg(cfg, regime)


# ---------------- Candidate B_u Formulations (Pure External u(t)) ----------------
def compute_bu_vector(pool: List[dict], bu_kind: str) -> List[float]:
    """Return raw or rank-normalized upstream actuation shock score per valid seed."""
    n = len(pool)
    if bu_kind == "none":
        return [0.0] * n
    if bu_kind in ("step_l2_1", "step_l2_5", "step_l2_10", "step_l2_20", "step_linf_10",
                   "step_coll_10", "step_diff_10", "maxsw_step_l2_10", "maxsw_step_l2_20",
                   "twin_l2_20", "twin_l2_50", "twin_l2_100", "twin_l2_150", "twin_l2_200", "twin_l2_300",
                   "twin_rms_50", "twin_rms_100", "twin_rms_200", "twin_peak_100",
                   "twin_coll_100", "twin_diff_50", "twin_diff_100", "twin_diff_200",
                   "tv_50", "tv_100", "tv_200", "tv_diff_100", "sat_100", "sat_200",
                   "maxsw_twin_l2_100", "maxsw_twin_l1_100", "maxsw_twin_linf_100",
                   "twin_l1_100", "twin_linf_100",
                   "maxsw_twin_diff_100", "maxsw_tv_100", "maxsw_tv_diff_100", "maxsw_sat_100"):
        return rank_norm([e["bu"][bu_kind] for e in pool])

    if bu_kind == "draft_100":
        r1 = rank_norm([e["bu"]["step_l2_10"] for e in pool])
        r2 = rank_norm([e["bu"]["twin_l2_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "draft_200":
        r1 = rank_norm([e["bu"]["step_l2_10"] for e in pool])
        r2 = rank_norm([e["bu"]["twin_l2_200"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "twin_tv_100":
        r1 = rank_norm([e["bu"]["twin_l2_100"] for e in pool])
        r2 = rank_norm([e["bu"]["tv_diff_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "maxsw_twin_tv":
        r1 = rank_norm([e["bu"]["maxsw_twin_l2_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_tv_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "diff_tv_100":
        r1 = rank_norm([e["bu"]["maxsw_twin_diff_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_tv_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "diff_tv_twin":
        r1 = rank_norm([e["bu"]["maxsw_twin_l2_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_twin_diff_100"] for e in pool])
        r3 = rank_norm([e["bu"]["maxsw_tv_100"] for e in pool])
        return [(r1[i] + r2[i] + r3[i]) / 3.0 for i in range(n)]
    if bu_kind == "twin_tvdiff_100":
        r1 = rank_norm([e["bu"]["maxsw_twin_l2_100"] for e in pool])
        r2 = rank_norm([e["bu"]["tv_diff_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "diff_tvdiff_100":
        r1 = rank_norm([e["bu"]["maxsw_twin_diff_100"] for e in pool])
        r2 = rank_norm([e["bu"]["tv_diff_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "maxsw_l1_tvdiff":
        r1 = rank_norm([e["bu"]["maxsw_twin_l1_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_tv_diff_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "maxsw_twin_tvdiff":
        r1 = rank_norm([e["bu"]["maxsw_twin_l2_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_tv_diff_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "maxsw_diff_tvdiff":
        r1 = rank_norm([e["bu"]["maxsw_twin_diff_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_tv_diff_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "diff_tvdiff_twin":
        r1 = rank_norm([e["bu"]["maxsw_twin_l2_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_twin_diff_100"] for e in pool])
        r3 = rank_norm([e["bu"]["tv_diff_100"] for e in pool])
        return [(r1[i] + r2[i] + r3[i]) / 3.0 for i in range(n)]
    if bu_kind == "step_twin_tv":
        r1 = rank_norm([e["bu"]["maxsw_step_l2_10"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_twin_l2_100"] for e in pool])
        r3 = rank_norm([e["bu"]["maxsw_tv_100"] for e in pool])
        return [(r1[i] + r2[i] + r3[i]) / 3.0 for i in range(n)]
    if bu_kind == "diff_tv_sat":
        r1 = rank_norm([e["bu"]["maxsw_twin_diff_100"] for e in pool])
        r2 = rank_norm([e["bu"]["maxsw_tv_100"] for e in pool])
        r3 = rank_norm([e["bu"]["maxsw_sat_100"] for e in pool])
        return [0.40 * r1[i] + 0.40 * r2[i] + 0.20 * r3[i] for i in range(n)]
    if bu_kind == "dx_early200":
        r1 = rank_norm([e["dx"]["tilt_200"] for e in pool])
        r2 = rank_norm([e["dx"]["omega_200"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if bu_kind == "dx_early100":
        r1 = rank_norm([e["dx"]["tilt_100"] for e in pool])
        r2 = rank_norm([e["dx"]["omega_100"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    raise ValueError(f"Unknown bu_kind={bu_kind}")


# ---------------- Candidate H_x Formulations (Pure External 6-DoF State) ----------------
def _softmin4(d: dict, beta: float = 5.0) -> float:
    if d.get("hard_fail", False):
        return -1.0
    vals = [d["rho_z"], d["rho_xy"], d["rho_theta"], d["rho_omega"]]
    m = min(vals)
    # Numerically stable log-sum-exp softmin
    s = sum(math.exp(-beta * (v - m)) for v in vals)
    return m - math.log(s / 4.0) / beta


def _raw_hx_prod(e: dict) -> float:
    c, h = e["classic"], e["handover"]
    sd = (
        max(0.0, c["rho_z"] - h["rho_z"])
        + max(0.0, c["rho_xy"] - h["rho_xy"])
        + max(0.0, c["rho_theta"] - h["rho_theta"])
        + max(0.0, c["rho_omega"] - h["rho_omega"])
    )
    return sd * max(0.0, 1.0 - h["rho_6dof"])


def compute_hx_vector(pool: List[dict], hx_kind: str) -> List[float]:
    """Return rank-normalized [0, 1] downstream 6-DoF degradation score per valid seed."""
    n = len(pool)
    if hx_kind == "none":
        return [0.0] * n
    if hx_kind == "neg_rho_n":
        return rank_norm([-e["handover"]["rho_6dof"] for e in pool])
    if hx_kind == "diff_only":
        return rank_norm([max(0.0, e["classic"]["rho_6dof"] - e["handover"]["rho_6dof"]) for e in pool])
    if hx_kind == "draft_lam05":
        vals = [
            max(0.0, e["classic"]["rho_6dof"] - e["handover"]["rho_6dof"])
            + 0.5 * max(0.0, 1.0 - e["handover"]["rho_6dof"])
            for e in pool
        ]
        return rank_norm(vals)
    if hx_kind == "draft_lam10":
        vals = [
            max(0.0, e["classic"]["rho_6dof"] - e["handover"]["rho_6dof"])
            + 1.0 * max(0.0, 1.0 - e["handover"]["rho_6dof"])
            for e in pool
        ]
        return rank_norm(vals)
    if hx_kind == "rel_loss":
        vals = []
        for e in pool:
            rc = e["classic"]["rho_6dof"]
            rn = e["handover"]["rho_6dof"]
            if rn > 0.0:
                vals.append((rc - rn) / max(rc, 0.15))
            else:
                vals.append(1.0 + 0.5 * rc - 0.5 * rn)
        return rank_norm(vals)
    if hx_kind == "rank_pair":
        r1 = rank_norm([-e["handover"]["rho_6dof"] for e in pool])
        r2 = rank_norm([e["classic"]["rho_6dof"] - e["handover"]["rho_6dof"] for e in pool])
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if hx_kind == "softmin4":
        vals = []
        for e in pool:
            sc = _softmin4(e["classic"], 5.0)
            sn = _softmin4(e["handover"], 5.0)
            vals.append(max(0.0, sc - sn) + 0.5 * max(0.0, 1.0 - sn))
        return rank_norm(vals)
    if hx_kind == "softmin4_rel":
        vals = []
        for e in pool:
            sc = _softmin4(e["classic"], 5.0)
            sn = _softmin4(e["handover"], 5.0)
            if e["handover"]["rho_6dof"] > 0.0:
                vals.append((sc - sn) / max(sc, 0.15))
            else:
                vals.append(1.5 + 0.5 * sc - 0.5 * sn)
        return rank_norm(vals)
    if hx_kind == "mod_sum_deg":
        sum_deg = []
        for e in pool:
            c, h = e["classic"], e["handover"]
            sd = (
                max(0.0, c["rho_z"] - h["rho_z"])
                + max(0.0, c["rho_xy"] - h["rho_xy"])
                + max(0.0, c["rho_theta"] - h["rho_theta"])
                + max(0.0, c["rho_omega"] - h["rho_omega"])
            )
            sum_deg.append(sd)
        r1 = rank_norm([-e["handover"]["rho_6dof"] for e in pool])
        r2 = rank_norm(sum_deg)
        return [0.5 * r1[i] + 0.5 * r2[i] for i in range(n)]
    if hx_kind == "mod_sum_prod":
        vals = [_raw_hx_prod(e) for e in pool]
        return rank_norm(vals)
    if hx_kind == "mod_sum_prod_nc":
        # Parameter-free rank fusion of 4-modality degradation product + late-window twin non-contraction (nc_tail)
        r_hx = rank_norm([_raw_hx_prod(e) for e in pool])
        r_nc = rank_norm([e["nc"]["nc_tail"] for e in pool])
        return [0.5 * r_hx[i] + 0.5 * r_nc[i] for i in range(n)]
    if hx_kind == "mod_sum_prod_nc_k":
        # Cross-platform unified Q(c): 4-modality degradation product + within-K ranked late-window non-contraction
        r_hx = rank_norm([_raw_hx_prod(e) for e in pool])
        r_nc_global = rank_norm([e["nc"]["nc_tail"] for e in pool])
        r_nc = list(r_nc_global)
        for k_val in (1, 2):
            idxs = [i for i, e in enumerate(pool) if (2 if e["cfg"]["n_switches"] >= 2 else 1) == k_val]
            if len(idxs) >= 3:
                rk = rank_norm([pool[i]["nc"]["nc_tail"] for i in idxs])
                for pos_j, i in enumerate(idxs):
                    r_nc[i] = rk[pos_j]
        return [0.5 * r_hx[i] + 0.5 * r_nc[i] for i in range(n)]
    raise ValueError(f"Unknown hx_kind={hx_kind}")


# ---------------- Mutation Operators (Pure Domain-General Continuous Fuzzing) ----------------
def mutate_cfg(
    parent_ev: dict,
    rng: random.Random,
    regime: str,
    mut_kind: str = "block_4dim",
    mate_ev: Optional[dict] = None,
) -> dict:
    bounds = get_bounds(regime)
    cfg = copy.deepcopy(parent_ev["cfg"])

    # Crossover option (when mate_ev is explicitly supplied by xover_baton or crossover_havoc)
    if mate_ev is not None and (mut_kind == "crossover_havoc" or rng.random() < 0.85):
        mcfg = mate_ev["cfg"]
        # Cross switch timing & wind blocks from high-B_u mate onto high-H_x parent
        for bname in ("switch", "wind"):
            if rng.random() < 0.60:
                for k in BLOCKS[bname]:
                    cfg[k] = mcfg[k]
        if rng.random() < 0.50:
            cfg["n_switches"] = mcfg["n_switches"]

    if mut_kind == "all_gauss":
        for k, (lo, hi) in bounds.items():
            cfg[k] += rng.gauss(0.0, 0.12 * (hi - lo))
        if rng.random() < 0.15:
            cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "sparse_k3":
        k_num = rng.randint(2, 5)
        chosen = rng.sample(ALL_CONT_KEYS, k_num)
        for k in chosen:
            lo, hi = bounds[k]
            cfg[k] += rng.gauss(0.0, 0.22 * (hi - lo))
        if rng.random() < 0.18:
            cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "block_4dim":
        n_blk = 1 if rng.random() < 0.60 else 2
        blks = rng.sample(list(BLOCKS.keys()), n_blk)
        for b in blks:
            keys = BLOCKS[b]
            m = min(len(keys), rng.randint(1, max(2, len(keys) // 2)))
            for k in rng.sample(keys, m):
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, 0.22 * (hi - lo))
            if b == "switch" and rng.random() < 0.35:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind in ("multiscale_havoc", "crossover_havoc"):
        u = rng.random()
        if u < 0.45:
            # Fine local refinement
            chosen = rng.sample(ALL_CONT_KEYS, rng.randint(2, 4))
            for k in chosen:
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, 0.09 * (hi - lo))
        elif u < 0.82:
            # Medium structured block move
            blks = rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.55 else 2)
            for b in blks:
                keys = BLOCKS[b]
                for k in rng.sample(keys, rng.randint(1, min(4, len(keys)))):
                    lo, hi = bounds[k]
                    cfg[k] += rng.gauss(0.0, 0.24 * (hi - lo))
                if b == "switch" and rng.random() < 0.35:
                    cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
        else:
            # Exploratory block jump / reset
            b = rng.choice(list(BLOCKS.keys()))
            for k in rng.sample(BLOCKS[b], rng.randint(1, min(5, len(BLOCKS[b])))):
                lo, hi = bounds[k]
                if rng.random() < 0.5:
                    cfg[k] = rng.uniform(lo, hi)
                else:
                    cfg[k] += rng.gauss(0.0, 0.40 * (hi - lo))
            if rng.random() < 0.30:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "full_block":
        # Perturb ALL dims in 1-2 chosen physical blocks simultaneously (avoids 31-D coordinate crawl)
        n_blk = 1 if rng.random() < 0.45 else 2
        blks = rng.sample(list(BLOCKS.keys()), n_blk)
        for b in blks:
            for k in BLOCKS[b]:
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, 0.28 * (hi - lo))
            if b == "switch" and rng.random() < 0.40:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "adaptive_block":
        # Margin-adaptive full-block mutation: aggressive multi-block exploration in mild plateau,
        # surgical single-block refinement near the safety boundary (rho_N -> 0) to avoid INVALID cliffs!
        rn = parent_ev["handover"]["rho_6dof"]
        if rn > 0.35:
            # Mild plateau: wide exploratory move across 2-3 blocks (or uniform block reset)
            if rng.random() < 0.30:
                for b in rng.sample(list(BLOCKS.keys()), 2):
                    for k in BLOCKS[b]:
                        lo, hi = bounds[k]
                        cfg[k] = rng.uniform(lo, hi)
            else:
                for b in rng.sample(list(BLOCKS.keys()), rng.choice([2, 3])):
                    for k in BLOCKS[b]:
                        lo, hi = bounds[k]
                        cfg[k] += rng.gauss(0.0, 0.38 * (hi - lo))
            if rng.random() < 0.35:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
        elif rn > 0.0:
            # Approaching boundary: medium-fine 1-2 block perturbation
            for b in rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.6 else 2):
                for k in BLOCKS[b]:
                    lo, hi = bounds[k]
                    cfg[k] += rng.gauss(0.0, 0.20 * (hi - lo))
            if rng.random() < 0.25:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
        else:
            # Already a FAILURE: medium 1-2 block jump to discover adjacent/new failure modes
            for b in rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.5 else 2):
                for k in BLOCKS[b]:
                    lo, hi = bounds[k]
                    cfg[k] += rng.gauss(0.0, 0.25 * (hi - lo))
            if rng.random() < 0.30:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "adaptive_momentum":
        # AdaptiveBlock + 30% zero-order improving-direction momentum when parent improved over grandparent
        delta = parent_ev.get("imp_delta")
        rn = parent_ev["handover"]["rho_6dof"]
        if delta is not None and rn > 0.0 and rng.random() < 0.35:
            step_mult = rng.uniform(0.7, 1.35)
            for k, dv in delta.items():
                if k in bounds:
                    lo, hi = bounds[k]
                    cfg[k] += step_mult * dv + rng.gauss(0.0, 0.06 * (hi - lo))
            # Perturb 1 extra block lightly for diversity
            b = rng.choice(list(BLOCKS.keys()))
            for k in BLOCKS[b]:
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, 0.12 * (hi - lo))
        else:
            if rn > 0.35:
                if rng.random() < 0.30:
                    for b in rng.sample(list(BLOCKS.keys()), 2):
                        for k in BLOCKS[b]:
                            lo, hi = bounds[k]
                            cfg[k] = rng.uniform(lo, hi)
                else:
                    for b in rng.sample(list(BLOCKS.keys()), rng.choice([2, 3])):
                        for k in BLOCKS[b]:
                            lo, hi = bounds[k]
                            cfg[k] += rng.gauss(0.0, 0.38 * (hi - lo))
                if rng.random() < 0.35:
                    cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
            elif rn > 0.0:
                for b in rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.6 else 2):
                    for k in BLOCKS[b]:
                        lo, hi = bounds[k]
                        cfg[k] += rng.gauss(0.0, 0.20 * (hi - lo))
                if rng.random() < 0.25:
                    cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
            else:
                for b in rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.5 else 2):
                    for k in BLOCKS[b]:
                        lo, hi = bounds[k]
                        cfg[k] += rng.gauss(0.0, 0.25 * (hi - lo))
                if rng.random() < 0.30:
                    cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "adaptive_step":
        # Margin-adaptive step scale: wider steps in mild plateau (rho_N > 0.4), finer steps near cliff
        rn = parent_ev["handover"]["rho_6dof"]
        if rn > 0.45:
            scale, k_num, p_jump = 0.30, rng.randint(3, 6), 0.25
        elif rn > 0.15:
            scale, k_num, p_jump = 0.18, rng.randint(2, 4), 0.12
        else:
            scale, k_num, p_jump = 0.09, rng.randint(1, 3), 0.05
        if rng.random() < p_jump:
            b = rng.choice(list(BLOCKS.keys()))
            for k in rng.sample(BLOCKS[b], rng.randint(1, min(4, len(BLOCKS[b])))):
                lo, hi = bounds[k]
                cfg[k] = rng.uniform(lo, hi)
        else:
            blks = rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.5 else 2)
            cand_keys = [k for b in blks for k in BLOCKS[b]]
            for k in rng.sample(cand_keys, min(len(cand_keys), k_num)):
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, scale * (hi - lo))
        if rng.random() < 0.22:
            cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1

    elif mut_kind == "momentum":
        # Zero-order parent->child improving direction momentum + orthogonal jitter
        delta = parent_ev.get("imp_delta")
        if delta is not None and rng.random() < 0.45:
            step_mult = rng.uniform(0.6, 1.4)
            for k, dv in delta.items():
                if k in bounds:
                    lo, hi = bounds[k]
                    cfg[k] += step_mult * dv + rng.gauss(0.0, 0.06 * (hi - lo))
            # Also perturb 1-2 fresh dimensions
            for k in rng.sample(ALL_CONT_KEYS, 2):
                lo, hi = bounds[k]
                cfg[k] += rng.gauss(0.0, 0.14 * (hi - lo))
        else:
            blks = rng.sample(list(BLOCKS.keys()), 1 if rng.random() < 0.55 else 2)
            for b in blks:
                keys = BLOCKS[b]
                for k in rng.sample(keys, rng.randint(1, min(4, len(keys)))):
                    lo, hi = bounds[k]
                    cfg[k] += rng.gauss(0.0, 0.22 * (hi - lo))
            if rng.random() < 0.20:
                cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
    else:
        raise ValueError(f"Unknown mut_kind={mut_kind}")

    return clip_cfg(cfg, regime)


# ---------------- Parent Selection & Fusion / Scheduling Engine ----------------
def _decay(n_sel: int, decay_kind: str) -> float:
    if decay_kind == "none":
        return 1.0
    if decay_kind == "lin025":
        return 1.0 / (1.0 + 0.25 * n_sel)
    if decay_kind == "lin050":
        return 1.0 / (1.0 + 0.50 * n_sel)
    if decay_kind == "lin100":
        return 1.0 / (1.0 + 1.00 * n_sel)
    if decay_kind == "sqrt":
        return 1.0 / math.sqrt(1.0 + n_sel)
    if decay_kind == "exp03":
        return math.exp(-0.30 * n_sel)
    raise ValueError(decay_kind)


def _pick_argmax(scores: List[float], rng: random.Random) -> int:
    best_s = -1e18
    best_i = 0
    for i, sc in enumerate(scores):
        if sc > best_s + 1e-12:
            best_s = sc
            best_i = i
        elif abs(sc - best_s) <= 1e-12 and rng.random() < 0.5:
            best_i = i
    return best_i


def _pareto_front(a: List[float], b: List[float]) -> List[int]:
    n = len(a)
    front = []
    for i in range(n):
        dom = False
        for j in range(n):
            if i == j:
                continue
            if a[j] >= a[i] and b[j] >= b[i] and (a[j] > a[i] or b[j] > b[i]):
                dom = True
                break
        if not dom:
            front.append(i)
    return front if front else list(range(n))


@dataclass
class FuzzerSpec:
    name: str
    mode: str = "guided"        # random | safuzz | notwin_state | guided
    bu_kind: str = "diff_tv_twin"
    hx_kind: str = "rank_pair"
    fuse_kind: str = "fixed_35_65"
    mut_kind: str = "block_4dim"
    decay_kind: str = "lin050"
    fail_policy: str = "keep"   # keep | penalize | exclude
    init_mode: str = "benign3"  # benign3 | lhs6 | lhs8 | lhs10
    p_explore: float = 0.0      # optional global uniform restart probability
    pure_mom: bool = False      # strict non-regressing momentum purity gate


def run_fuzz_trial(testbed_name: str, spec: FuzzerSpec, seed: int, budget: int = 80) -> dict:
    stack_id, regime = TESTBEDS[testbed_name]
    rng = random.Random(det_seed(seed, f"{testbed_name}"))
    worker = get_worker()

    valid_pool: List[dict] = []
    all_evals: List[dict] = []
    fail_pool: List[dict] = []
    steps_used = 0

    # Meta-scheduler state
    rr_tick = 0
    stagnation = 0
    best_hx_raw = -1e9
    bandit_n = [1, 1]
    bandit_r = [0.5, 0.5]
    # QD 16-cell interface coverage archive state
    cell_members: Dict[int, List[dict]] = {}
    cell_visits: Dict[int, int] = {}
    cov_stag = 0
    # SA-TaLiRo simulated annealing state
    sa_curr_ev: Optional[dict] = None
    sa_curr_obj: float = 1e9
    sa_t0: float = 0.25
    sa_tmin: float = 0.01

    # Step 1: Initial seed corpus (paired RNG across methods!)
    if spec.init_mode == "benign3":
        init_seeds = make_benign_seeds(stack_id)
    elif spec.init_mode.startswith("lhs"):
        n_init = int(spec.init_mode[3:])
        init_seeds = make_lhs_seeds(stack_id, regime, n_init, rng)
    else:
        raise ValueError(spec.init_mode)

    if spec.mode not in ("random", "sa_taliro", "sa_taliro_notwin"):
        for scfg in init_seeds:
            if steps_used >= budget:
                break
            steps_used += 1
            ev = worker.eval(scfg)
            ev["step"] = steps_used
            ev["n_sel"] = 0
            ev["imp_delta"] = None
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                ev["cell"] = interface_cell(ev, regime)
                valid_pool.append(ev)
                g = ev["cell"]
                cell_members.setdefault(g, []).append(ev)
                cell_visits.setdefault(g, 0)
                if ev["verdict"] == "FAILURE":
                    fail_pool.append(ev)
                rn = ev["handover"]["rho_6dof"]
                if -rn > best_hx_raw:
                    best_hx_raw = -rn

    # Main fuzzing loop
    r1_safuzz = int(round(0.60 * budget))
    while steps_used < budget:
        chosen_arm = -1
        parent_ev: Optional[dict] = None
        is_cov_step = False

        if spec.mode == "random" or (spec.mode not in ("sa_taliro", "sa_taliro_notwin") and not valid_pool) or (spec.p_explore > 0.0 and rng.random() < spec.p_explore):
            cand = sample_uniform_cfg(rng, stack_id, regime)

        elif spec.mode in ("sa_taliro", "sa_taliro_notwin"):
            # Standard S-TaLiRo Simulated Annealing falsifier minimizing single-run rho_6dof(tau_N)
            if sa_curr_ev is None:
                cand = sample_uniform_cfg(rng, stack_id, regime)
            else:
                bounds = get_bounds(regime)
                cfg = copy.deepcopy(sa_curr_ev["cfg"])
                # Perturb normalized continuous vector (cooling scale from 0.22 -> 0.08)
                frac = steps_used / max(1, budget)
                sig = 0.22 * (1.0 - 0.60 * frac)
                for k, (lo, hi) in bounds.items():
                    cfg[k] += rng.gauss(0.0, sig * (hi - lo))
                if rng.random() < 0.15:
                    cfg["n_switches"] = 2 if cfg["n_switches"] == 1 else 1
                cand = clip_cfg(cfg, regime)

        elif spec.mode == "safuzz":
            # SaFUZZ-style: Phase 1 stratified/context sampling of switch timings & maneuvers;
            # Phase 2 exploit discovered failures with local mutation
            if steps_used < r1_safuzz or not fail_pool:
                cand = sample_uniform_cfg(rng, stack_id, regime)
                # Stratified switch count and timing quantile across steps
                cand["n_switches"] = 1 if (steps_used % 2 == 0) else 2
                lo_t, hi_t = get_bounds(regime)["t_sw1"]
                q = ((steps_used * 7) % 10 + rng.random()) / 10.0
                cand["t_sw1"] = lo_t + q * (hi_t - lo_t)
            else:
                parent_ev = rng.choice(fail_pool)
                cand = mutate_cfg(parent_ev, rng, regime, spec.mut_kind)

        elif spec.mode == "notwin_state":
            # Single-trajectory state-only fuzzer (uses ALL runs including INVALID, ranks strictly by -rho_N)
            # Note: still evaluated by exact 6-DoF twin Oracle for fair apples-to-apples scoring!
            non_pre = [e for e in all_evals if not e.get("pre_crashed", False)]
            if not non_pre:
                cand = sample_uniform_cfg(rng, stack_id, regime)
            else:
                r_neg = rank_norm([-e["handover"]["rho_6dof"] for e in non_pre])
                sc = [r_neg[i] * _decay(non_pre[i]["n_sel"], spec.decay_kind) for i in range(len(non_pre))]
                idx = _pick_argmax(sc, rng)
                parent_ev = non_pre[idx]
                parent_ev["n_sel"] += 1
                cand = mutate_cfg(parent_ev, rng, regime, spec.mut_kind)

        elif spec.mode == "qd_icov2":
            # Cross-platform unified Non-Crushing QD Interface Coverage Scheduler (100% aligned with PX4 Phase 2):
            # F(c) = [Q(c) + beta_cov(A) / (1 + n_cell(Phi(c)))] / (1 + 0.25 * n_sel(c))
            q_vec = compute_hx_vector(valid_pool, spec.hx_kind)
            n_cov = len(cell_members)
            beta_cov = 0.35 * (1.0 - n_cov / 16.0) + 0.15
            scores = []
            for i, e in enumerate(valid_pool):
                g = e["cell"]
                nov = beta_cov / (1.0 + cell_visits[g])
                sc_i = (q_vec[i] + nov) * _decay(e["n_sel"], spec.decay_kind)
                scores.append(sc_i)
            idx = _pick_argmax(scores, rng)
            parent_ev = valid_pool[idx]
            chosen_g = parent_ev["cell"]
            parent_ev["n_sel"] += 1
            cell_visits[chosen_g] += 1
            cand = mutate_cfg(parent_ev, rng, regime, spec.mut_kind)

        elif spec.mode == "qd_icov":
            # Dual-drive 16-cell Physical Handover Interface Coverage Map x Dynamics Quality (MAP-Elites / QD)
            q_vec = compute_hx_vector(valid_pool, spec.hx_kind)
            q_map = {id(valid_pool[i]): q_vec[i] for i in range(len(valid_pool))}

            # Self-adapting coverage expansion probability: high when few cells covered, auto-tapers when reachable map saturates
            n_cov = len(cell_members)
            p_cov = (0.50 * (1.0 - n_cov / 16.0)) / (1.0 + 0.35 * cov_stag)
            is_cov_step = (n_cov < 16) and (rng.random() < p_cov)

            # Evaluate per-cell elite (highest decayed quality within each covered cell, fail_policy=keep)
            cells = list(cell_members.keys())
            cell_best_ev: Dict[int, dict] = {}
            cell_best_q: Dict[int, float] = {}
            for g in cells:
                best_ev_g = None
                best_sc_g = -1e18
                for e_g in cell_members[g]:
                    sc_e = q_map[id(e_g)] * _decay(e_g["n_sel"], spec.decay_kind)
                    if sc_e > best_sc_g + 1e-12 or (abs(sc_e - best_sc_g) <= 1e-12 and rng.random() < 0.5):
                        best_sc_g = sc_e
                        best_ev_g = e_g
                assert best_ev_g is not None
                cell_best_ev[g] = best_ev_g
                cell_best_q[g] = best_sc_g

            if is_cov_step:
                # Coverage-expansion drive: prioritize least-visited cells (tie-break by elite quality) + cross-block exploration
                c_scores = [(0.50 + 0.50 * cell_best_q[g]) / (1.0 + cell_visits[g]) for g in cells]
                chosen_g = cells[_pick_argmax(c_scores, rng)]
                parent_ev = cell_best_ev[chosen_g]
                parent_ev["n_sel"] += 1
                cell_visits[chosen_g] += 1
                cand = mutate_cov_expand(parent_ev, rng, regime)
            else:
                # Quality-frontier drive: push high-quality elites across diverse cells without single-peak camping
                c_scores = [cell_best_q[g] / (1.0 + 0.15 * cell_visits[g]) for g in cells]
                chosen_g = cells[_pick_argmax(c_scores, rng)]
                parent_ev = cell_best_ev[chosen_g]
                parent_ev["n_sel"] += 1
                cell_visits[chosen_g] += 1
                cand = mutate_cfg(parent_ev, rng, regime, spec.mut_kind)

        else:
            # Guided forward fuzzer operating strictly on VALID seeds (rho_C >= 0.05)
            cand_pool = valid_pool
            if spec.fail_policy == "exclude":
                non_f = [e for e in valid_pool if e["verdict"] == "PASS"]
                if non_f:
                    cand_pool = non_f

            n = len(cand_pool)
            r_bu = compute_bu_vector(cand_pool, spec.bu_kind)
            r_hx = compute_hx_vector(cand_pool, spec.hx_kind)

            def fail_mult(e: dict) -> float:
                if spec.fail_policy == "penalize" and e["verdict"] == "FAILURE":
                    return 0.55
                return 1.0

            fk = spec.fuse_kind
            mate_ev = None
            if fk == "bu_only":
                sc = [r_bu[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "hx_only":
                sc = [r_hx[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "fixed_20_80":
                sc = [(0.20 * r_bu[i] + 0.80 * r_hx[i]) * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "fixed_35_65":
                sc = [(0.35 * r_bu[i] + 0.65 * r_hx[i]) * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "fixed_50_50":
                sc = [(0.50 * r_bu[i] + 0.50 * r_hx[i]) * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "margin_gate":
                # Corpus-level adaptive gate: high w_u in mild plateau (min_rn large), shifts to H_x near redline
                min_rn = min(e["handover"]["rho_6dof"] for e in cand_pool)
                w_u = max(0.15, min(0.70, min_rn))
                sc = [(w_u * r_bu[i] + (1.0 - w_u) * r_hx[i]) * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk in ("seed_gate", "sg_00_40", "sg_00_55", "sg_00_70", "sg_quad_70",
                        "sg_boost_35", "sg_boost_50", "sg_boost_75", "sg_boost_100",
                        "sg_plateau_55", "sg_flat_adapt",
                        "sg_corpus_35", "sg_corpus_p20_35", "sg_exphx_35", "sg_corpus_exphx_35"):
                # Per-seed & corpus physics-gated cross-timescale fusion:
                pass_rns = [e["handover"]["rho_6dof"] for e in cand_pool if e["handover"]["rho_6dof"] > 0.0]
                min_rn_all = min(e["handover"]["rho_6dof"] for e in cand_pool)
                max_hx_raw = max(_raw_hx_prod(e) for e in cand_pool)
                std_pass = float(np.std(pass_rns)) if len(pass_rns) >= 4 else 0.0
                # Flatness factor in [0, 1]: high when no failure yet (min_rn>0.15) or PASS margins are tightly compressed
                flat_factor = 1.0 if min_rn_all > 0.15 else max(0.0, min(1.0, (0.22 - std_pass) / 0.15))
                sc = []
                for i in range(n):
                    rn_i = cand_pool[i]["handover"]["rho_6dof"]
                    rn_pos = max(0.0, min(1.0, rn_i))
                    if fk == "seed_gate":
                        w_i = max(0.05, min(0.70, rn_i))
                        base_f = w_i * r_bu[i] + (1.0 - w_i) * r_hx[i]
                    elif fk == "sg_00_40":
                        w_i = min(0.40, rn_pos)
                        base_f = w_i * r_bu[i] + (1.0 - w_i) * r_hx[i]
                    elif fk == "sg_00_55":
                        w_i = min(0.55, rn_pos)
                        base_f = w_i * r_bu[i] + (1.0 - w_i) * r_hx[i]
                    elif fk == "sg_00_70":
                        w_i = min(0.70, rn_pos)
                        base_f = w_i * r_bu[i] + (1.0 - w_i) * r_hx[i]
                    elif fk == "sg_quad_70":
                        w_i = 0.70 * (rn_pos * rn_pos)
                        base_f = w_i * r_bu[i] + (1.0 - w_i) * r_hx[i]
                    elif fk == "sg_plateau_55":
                        # Plateau-only lift: strictly zero below rho_N <= 0.30, smooth lift above 0.30
                        w_i = max(0.0, min(0.55, rn_pos - 0.30))
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    elif fk == "sg_flat_adapt":
                        w_i = min(0.70, rn_pos) * flat_factor
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    elif fk == "sg_corpus_35":
                        # Dimensionless corpus-margin gate: full lift in safe interior, strictly 0 once any failure found!
                        w_i = max(0.0, min(0.35, min_rn_all)) if rn_i > 0.0 else 0.0
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    elif fk == "sg_corpus_p20_35":
                        # Dimensionless corpus-plateau gate: strictly 0 once corpus reaches cliff (rho_min <= 0.20)
                        w_i = max(0.0, min(0.35, min_rn_all - 0.20)) if rn_i > 0.0 else 0.0
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    elif fk == "sg_exphx_35":
                        # AGXThor proposal: per-seed exp(-H_x(c)/0.15)
                        hx_raw_i = _raw_hx_prod(cand_pool[i])
                        w_i = min(0.35, rn_pos) * math.exp(-hx_raw_i / 0.15)
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    elif fk == "sg_corpus_exphx_35":
                        # Corpus-level exp(-max_H_x/0.15): shuts down once corpus finds clear H_x gradient!
                        w_i = min(0.35, rn_pos) * math.exp(-max_hx_raw / 0.15)
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    else:
                        # Asymmetric Inertial-Masking Lift: F(c) = H_x(c) + w(c) * max(0, B_u(c) - H_x(c))
                        w_max = 0.35 if fk == "sg_boost_35" else (0.50 if fk == "sg_boost_50" else (0.75 if fk == "sg_boost_75" else 1.00))
                        w_i = min(w_max, rn_pos)
                        base_f = r_hx[i] + w_i * max(0.0, r_bu[i] - r_hx[i])
                    sc.append(base_f * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind))
                idx = _pick_argmax(sc, rng)
            elif fk == "rr_50_50":
                use_bu = (rr_tick % 2 == 0)
                rr_tick += 1
                base_r = r_bu if use_bu else r_hx
                sc = [base_r[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "rr_33_67":
                use_bu = (rr_tick % 3 == 0)
                rr_tick += 1
                base_r = r_bu if use_bu else r_hx
                sc = [base_r[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "rr_25_75":
                use_bu = (rr_tick % 4 == 0)
                rr_tick += 1
                base_r = r_bu if use_bu else r_hx
                sc = [base_r[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "soft_or":
                # Synergistic Soft-OR: high B_u boosts mild seeds without dragging down top H_x seeds
                sc = [
                    (1.0 - (1.0 - r_hx[i]) * (1.0 - 0.55 * r_bu[i]))
                    * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind)
                    for i in range(n)
                ]
                idx = _pick_argmax(sc, rng)
            elif fk == "max_rank":
                # Zero-dilution max-envelope: top B_u competes cleanly without diluting top H_x
                sc = [
                    max(r_hx[i], 0.85 * r_bu[i])
                    * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind)
                    for i in range(n)
                ]
                idx = _pick_argmax(sc, rng)
            elif fk == "scout_pass_bu":
                # Two-role decoupled scheduler:
                # 75% H_x exploitation across all valid seeds;
                # 25% (or on stagnation >= 3) B_u Scout strictly on PASS seeds (un-breached high-shock basins!)
                pass_idx = [i for i in range(n) if cand_pool[i]["verdict"] == "PASS"]
                do_scout = bool(pass_idx) and ((rr_tick % 4 == 0) or (stagnation >= 3))
                rr_tick += 1
                if do_scout:
                    sc = [r_bu[i] * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in pass_idx]
                    idx = pass_idx[_pick_argmax(sc, rng)]
                else:
                    sc = [r_hx[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                    idx = _pick_argmax(sc, rng)
            elif fk == "scout_surplus":
                # Inertial-Masking Surplus Scout: targets PASS seeds with HIGH B_u yet still-low H_x!
                pass_idx = [i for i in range(n) if cand_pool[i]["verdict"] == "PASS"]
                do_scout = bool(pass_idx) and ((rr_tick % 4 == 0) or (stagnation >= 3))
                rr_tick += 1
                if do_scout:
                    sc = [
                        (r_bu[i] * (1.0 - 0.5 * r_hx[i])) * _decay(cand_pool[i]["n_sel"], spec.decay_kind)
                        for i in pass_idx
                    ]
                    idx = pass_idx[_pick_argmax(sc, rng)]
                else:
                    sc = [r_hx[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                    idx = _pick_argmax(sc, rng)
            elif fk == "baton_scout":
                # Pure Two-Stage Cross-Timescale Baton:
                # Phase 1 (mild plateau, min_rn > 0.25): 0.55 B_u + 0.45 H_x breaks inertial masking;
                # Phase 2 (red-line zone, min_rn <= 0.25): 80% pure H_x push + 20% PASS-seed B_u scout!
                min_rn = min(e["handover"]["rho_6dof"] for e in cand_pool)
                pass_idx = [i for i in range(n) if cand_pool[i]["verdict"] == "PASS"]
                rr_tick += 1
                if min_rn > 0.25:
                    sc = [(0.55 * r_bu[i] + 0.45 * r_hx[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                    idx = _pick_argmax(sc, rng)
                elif pass_idx and ((rr_tick % 5 == 0) or (stagnation >= 4)):
                    sc = [r_bu[i] * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in pass_idx]
                    idx = pass_idx[_pick_argmax(sc, rng)]
                else:
                    sc = [r_hx[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                    idx = _pick_argmax(sc, rng)
            elif fk == "xover_baton":
                # Baton-Scout + 25% cross-timescale recombination (cross H_x parent with top-B_u mate!)
                min_rn = min(e["handover"]["rho_6dof"] for e in cand_pool)
                pass_idx = [i for i in range(n) if cand_pool[i]["verdict"] == "PASS"]
                rr_tick += 1
                if min_rn > 0.25:
                    sc = [(0.55 * r_bu[i] + 0.45 * r_hx[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                    idx = _pick_argmax(sc, rng)
                elif pass_idx and ((rr_tick % 5 == 0) or (stagnation >= 4)):
                    sc = [r_bu[i] * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in pass_idx]
                    idx = pass_idx[_pick_argmax(sc, rng)]
                else:
                    sc = [r_hx[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                    idx = _pick_argmax(sc, rng)
                if n >= 2 and rng.random() < 0.25:
                    m_idx = _pick_argmax(r_bu, rng)
                    if m_idx != idx:
                        mate_ev = cand_pool[m_idx]
            elif fk == "pareto":
                # 2D Pareto front over decayed (B_u, H_x)
                du = [r_bu[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                dh = [r_hx[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                front = _pareto_front(du, dh)
                idx = rng.choice(front)
            elif fk == "bandit_ucb":
                tot_n = bandit_n[0] + bandit_n[1]
                ucb = [bandit_r[a] / bandit_n[a] + 0.6 * math.sqrt(math.log(tot_n + 1.0) / bandit_n[a]) for a in (0, 1)]
                chosen_arm = 0 if ucb[0] >= ucb[1] else 1
                base_r = r_bu if chosen_arm == 0 else r_hx
                sc = [base_r[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "stag_switch":
                use_bu = (stagnation >= 3) or (min(e["handover"]["rho_6dof"] for e in cand_pool) > 0.35 and rr_tick % 2 == 0)
                rr_tick += 1
                base_r = r_bu if use_bu else r_hx
                sc = [base_r[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            elif fk == "corr_guard":
                # Adaptive correlation-weighted fusion: weights B_u proportional to positive correlation with H_x
                if n >= 6:
                    c_bh = spearman_corr(np.asarray(r_bu), np.asarray(r_hx))
                    w_u = max(0.15, min(0.50, 0.25 + 0.40 * max(0.0, c_bh))) if c_bh >= -0.05 else 0.0
                else:
                    w_u = 0.40
                if w_u > 0.0:
                    sc = [(w_u * r_bu[i] + (1.0 - w_u) * r_hx[i]) * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                else:
                    # Fallback to periodic decoupled B_u exploration without poisoning H_x
                    base_r = r_bu if (rr_tick % 4 == 0) else r_hx
                    rr_tick += 1
                    sc = [base_r[i] * fail_mult(cand_pool[i]) * _decay(cand_pool[i]["n_sel"], spec.decay_kind) for i in range(n)]
                idx = _pick_argmax(sc, rng)
            else:
                raise ValueError(f"Unknown fuse_kind={fk}")

            parent_ev = cand_pool[idx]
            parent_ev["n_sel"] += 1
            if spec.mut_kind == "crossover_havoc" and n >= 2:
                # Pair top-B_u or top-H_x seed as mate
                other_r = r_hx if (rr_tick % 2 == 0) else r_bu
                m_idx = _pick_argmax(other_r, rng)
                if m_idx == idx:
                    m_idx = rng.randrange(n)
                mate_ev = cand_pool[m_idx]
            cand = mutate_cfg(parent_ev, rng, regime, spec.mut_kind, mate_ev=mate_ev)

        steps_used += 1
        ev = worker.eval(cand)
        ev["step"] = steps_used
        ev["n_sel"] = 0
        ev["imp_delta"] = None
        all_evals.append(ev)

        # SA-TaLiRo Metropolis acceptance step
        if spec.mode in ("sa_taliro", "sa_taliro_notwin"):
            eligible = (ev["verdict"] != "INVALID") if spec.mode == "sa_taliro" else (not ev.get("pre_crashed", False))
            if eligible:
                obj = float(ev["handover"]["rho_6dof"])
                if sa_curr_ev is None:
                    sa_curr_ev = ev
                    sa_curr_obj = obj
                else:
                    frac = steps_used / max(1, budget)
                    temp = sa_t0 * ((sa_tmin / sa_t0) ** frac)
                    delta = obj - sa_curr_obj
                    if delta <= 0.0 or rng.random() < math.exp(-delta / max(temp, 1e-6)):
                        sa_curr_ev = ev
                        sa_curr_obj = obj

        improved = False
        if ev["verdict"] != "INVALID":
            ev["cell"] = interface_cell(ev, regime)
            g = ev["cell"]
            is_new_cell = g not in cell_members
            cell_members.setdefault(g, []).append(ev)
            cell_visits.setdefault(g, 0)
            if spec.mode == "qd_icov":
                if is_new_cell:
                    cov_stag = 0
                elif is_cov_step:
                    cov_stag += 1
            valid_pool.append(ev)
            rn = ev["handover"]["rho_6dof"]
            if ev["verdict"] == "FAILURE":
                fail_pool.append(ev)
                improved = True
            if -rn > best_hx_raw + 0.01:
                best_hx_raw = -rn
                improved = True
            if parent_ev is not None:
                p_rn = parent_ev["handover"]["rho_6dof"]
                if spec.pure_mom:
                    hx_c = _raw_hx_prod(ev)
                    hx_p = _raw_hx_prod(parent_ev)
                    hx_imp = (hx_c > hx_p + 1e-4) or (rn < p_rn - 0.015)
                    nc_imp = False
                    if "nc" in spec.hx_kind and hx_c >= 0.90 * hx_p and rn <= p_rn + 0.05:
                        nc_imp = ev["nc"]["nc_tail"] > 1.15 * parent_ev["nc"]["nc_tail"]
                    bu_imp = False
                    min_rn_now = min(e["handover"]["rho_6dof"] for e in valid_pool)
                    if spec.bu_kind != "none" and spec.fuse_kind != "hx_only" and spec.mode == "guided" and min_rn_now > 0.25 and hx_c >= 0.90 * hx_p and rn <= p_rn + 0.05:
                        if spec.bu_kind in ev["bu"]:
                            bu_imp = ev["bu"][spec.bu_kind] > 1.15 * parent_ev["bu"].get(spec.bu_kind, 0.0)
                    if hx_imp or nc_imp or bu_imp:
                        ev["imp_delta"] = {k: ev["cfg"][k] - parent_ev["cfg"][k] for k in ALL_CONT_KEYS}
                else:
                    bu_jump = False
                    if spec.bu_kind != "none" and spec.fuse_kind != "hx_only" and rn > 0.25:
                        if spec.bu_kind in ev["bu"]:
                            bu_jump = ev["bu"][spec.bu_kind] > 1.15 * parent_ev["bu"].get(spec.bu_kind, 0.0)
                        else:
                            bu_jump = (
                                ev["bu"].get("maxsw_tv_diff_100", 0.0) > 1.15 * parent_ev["bu"].get("maxsw_tv_diff_100", 0.0)
                                or ev["bu"].get("maxsw_twin_l1_100", 0.0) > 1.15 * parent_ev["bu"].get("maxsw_twin_l1_100", 0.0)
                                or ev["bu"].get("maxsw_twin_l2_100", 0.0) > 1.15 * parent_ev["bu"].get("maxsw_twin_l2_100", 0.0)
                            )
                    if rn < p_rn - 0.015 or bu_jump:
                        ev["imp_delta"] = {k: ev["cfg"][k] - parent_ev["cfg"][k] for k in ALL_CONT_KEYS}
        else:
            if spec.mode == "qd_icov" and is_cov_step:
                cov_stag += 1
        if improved:
            stagnation = 0
        else:
            stagnation += 1
        if chosen_arm in (0, 1):
            bandit_n[chosen_arm] += 1
            if improved:
                bandit_r[chosen_arm] += 1.0
            elif ev["verdict"] != "INVALID" and parent_ev is not None:
                # Small partial credit if child got worse margin than parent
                if ev["handover"]["rho_6dof"] < parent_ev["handover"]["rho_6dof"]:
                    bandit_r[chosen_arm] += 0.4

    # Compute pure-physics metrics
    n_inv = 0
    n_fail = 0
    ttff = budget + 1
    seen_sigs = set()
    seen_mods = set()
    seen_mechs = set()
    seen_mechs_dom = set()
    seen_cells = set()
    fail_cells = set()
    cell_counts: Dict[int, int] = {}
    n_valid_tot = 0
    single_run_fp = 0
    fail_curve = [0] * budget
    div_curve = [0] * budget

    for ev in all_evals:
        st = min(max(1, ev["step"]), budget)
        if ev["verdict"] == "INVALID":
            n_inv += 1
            if not ev.get("pre_crashed", False) and ev.get("handover", {}).get("rho_6dof", 1.0) <= 0.0:
                single_run_fp += 1
        else:
            n_valid_tot += 1
            if "cell" in ev:
                g = ev["cell"]
                seen_cells.add(g)
                cell_counts[g] = cell_counts.get(g, 0) + 1
            if ev["verdict"] == "FAILURE":
                n_fail += 1
                if "cell" in ev:
                    fail_cells.add(ev["cell"])
                if ttff > budget:
                    ttff = st
                sig = failure_signature(ev)
                if sig is not None:
                    seen_sigs.add(sig)
                pm = failure_primary_modality(ev)
                if pm is not None:
                    seen_mods.add(pm)
                m1, m2 = failure_mechanism(ev)
                if m1 is not None:
                    seen_mechs.add(m1)
                if m2 is not None:
                    seen_mechs_dom.add(m2)
        for j in range(st - 1, budget):
            fail_curve[j] = max(fail_curve[j], n_fail)
            div_curve[j] = max(div_curve[j], len(seen_sigs))

    top2_cnt = sum(sorted(cell_counts.values(), reverse=True)[:2]) if cell_counts else 0
    top2_share = top2_cnt / max(1, n_valid_tot)

    return {
        "testbed": testbed_name,
        "method": spec.name,
        "seed": seed,
        "budget": budget,
        "n_inv": n_inv,
        "single_run_fp": single_run_fp,
        "valid_rate": 1.0 - n_inv / budget,
        "n_fail": n_fail,
        "hit": 1 if n_fail > 0 else 0,
        "ttff": ttff,
        "div_sigs": len(seen_sigs),
        "div_mods": len(seen_mods),
        "mech": len(seen_mechs),
        "mech_dom": len(seen_mechs_dom),
        "mech_set": sorted(seen_mechs),
        "cell_cov": len(seen_cells),
        "fail_cells": len(fail_cells),
        "top2_share": top2_share,
        "auc_fail": float(np.mean(fail_curve)),
        "auc_div": float(np.mean(div_curve)),
    }
