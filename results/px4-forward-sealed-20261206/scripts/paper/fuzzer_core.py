#!/usr/bin/env python3
"""
Paper-Scale 5-Arm Closed-Loop Switching Fuzzer Core for PX4 x500 (`mc_nn_control` & `mc_raptor`).

5 Locked Paired Arms (identical 4D legal space, identical 3 mild cold-start seeds,
identical AdaptiveMomentum mutator, revisit decay lin025, and fail_policy=keep):
  1. Ours           : B_twin_L1(100ms, max_k) + H_mod_sum_prod + CorpP20 dimensionless corpus gating
                      w(P) = clip(rho_min(P) - 0.20, 0, 0.35) + non-regressive momentum purity.
  2. Abl-HardMin-STL: No B_u; downstream H_x reverts to traditional hard-min STL draft:
                      H_x_stl(c) = (rho_C - rho_N)_+ + 0.5 * (1 - rho_N)_+, pure H_x_stl momentum.
  3. Abl-Hx-Only    : No B_u; zero-hyperparameter 4-modality H_mod_sum_prod, pure H_x momentum.
  4. Abl-Bu-Only    : Pure B_twin_L1(100ms, max_k), pure B_u momentum.
  5. Random-Uniform : Uniform independent sampling across the exact same 4D legal space.
"""

from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

PAPER_ARMS = ("Ours", "Abl-HardMin-STL", "Abl-Hx-Only", "Abl-Bu-Only", "Random-Uniform")
GUIDED_ARMS = ("Ours", "Abl-HardMin-STL", "Abl-Hx-Only", "Abl-Bu-Only")
PAPER_SEEDS = (202612051, 202612052, 202612053, 202612054, 202612055)

GENOME_DIM = 21

BLOCK_NAMES = ("IN-1_maneuver", "IN-2_switching", "IN-3_wind_gust", "IN-4_payload_sag")
PHYSICAL_BLOCKS: tuple[tuple[int, ...], ...] = (
    (0, 1, 2, 3, 4, 5, 6),        # IN-1: maneuver, speed, turn_tight, turn_sign, climb_z, yaw_off, yaw_sweep
    (7, 8, 9, 10),                # IN-2: k_sw, tau_sw1, dwell, gap
    (11, 12, 13, 14, 15, 16),     # IN-3: wind_spd, wind_az, wind_vz, gust_spd, gust_az, gust_off
    (17, 18, 19, 20),             # IN-4: payload, cog_x, cog_y, thrust_sag
)
CIRCULAR_DIMS = frozenset({12, 15})  # wind_az_deg, gust_az_deg wrap mod 1.0

# Locked hyperparameters (synchronized across Crazyflie & PX4)
CORP_P20_MARGIN_FLOOR = 0.20
CORP_P20_W_MAX = 0.35
REVISIT_DECAY = 0.25
MOMENTUM_PROB = 0.35
MOMENTUM_QUEUE_CAP = 16
MOMENTUM_ALPHA_RANGE = (0.60, 1.20)
MOMENTUM_ETA_RATIO = 0.20

# Ours non-regressive momentum purity constants
V2_MOM_HX_EPS = 1e-4
V2_MOM_RHO_DROP = 0.015
V2_MOM_BU_RATIO = 1.15
V2_MOM_CORP_RHO_MIN = 0.25
V2_MOM_HX_KEEP_RATIO = 0.90
V2_MOM_RHO_TOL = 0.05

# Stack-calibrated legal 4D search space bounds (100% Valid% verified in Stage 2)
STACK_BOUNDS: dict[str, dict[str, Any]] = {
    "mc_nn_control": {
        "yaw_init_deg": 90.0,
        "speed_min": 0.4,
        "speed_max": 4.2,
        "radius_max": 6.5,
        "radius_min": 2.6,
        "max_centripetal_m_s2": 4.8,
        "climb_abs_max": 0.80,
        "yaw_off_abs_max": 60.0,
        "yaw_sweep_abs_max": 35.0,
        "tau_sw1_min": 1.20,
        "tau_sw1_max": 3.40,
        "dwell_min": 0.50,
        "dwell_max": 1.30,
        "gap_min": 0.40,
        "gap_max": 1.10,
        "wind_spd_max": 7.5,
        "wind_vz_abs_max": 0.80,
        "gust_spd_max": 6.5,
        "gust_off_min": -0.35,
        "gust_off_max": 0.45,
        "payload_max": 0.45,
        "cog_abs_max": 0.025,
        "sag_max": 0.16,
    },
    "mc_raptor": {
        "yaw_init_deg": 96.0,
        "speed_min": 0.4,
        "speed_max": 3.2,
        "radius_max": 5.0,
        "radius_min": 2.2,
        "max_centripetal_m_s2": 4.5,
        "climb_abs_max": 0.65,
        "yaw_off_abs_max": 60.0,
        "yaw_sweep_abs_max": 30.0,
        "tau_sw1_min": 1.20,
        "tau_sw1_max": 3.40,
        "dwell_min": 0.50,
        "dwell_max": 1.30,
        "gap_min": 0.40,
        "gap_max": 1.10,
        "wind_spd_max": 6.5,
        "wind_vz_abs_max": 0.60,
        "gust_spd_max": 6.0,
        "gust_off_min": -0.35,
        "gust_off_max": 0.45,
        "payload_max": 0.36,
        "cog_abs_max": 0.020,
        "sag_max": 0.14,
    },
}


def compute_hx_stl(rho_c: float, rho_n: float) -> float:
    """Traditional hard-min STL ablation feedback: (rho_C - rho_N)_+ + 0.5 * (1 - rho_N)_+."""
    return float(max(0.0, float(rho_c) - float(rho_n)) + 0.5 * max(0.0, 1.0 - float(rho_n)))


def _lerp(u: float, lo: float, hi: float) -> float:
    return float(lo + (hi - lo) * float(u))


def wrap_and_clip_genome(u: np.ndarray) -> np.ndarray:
    """Wrap circular azimuth dims mod 1.0 and clip all other dims to [0.0, 1.0]."""
    out = np.asarray(u, dtype=np.float64).copy()
    assert out.shape == (GENOME_DIM,), f"Expected shape ({GENOME_DIM},), got {out.shape}"
    for i in range(GENOME_DIM):
        if i in CIRCULAR_DIMS:
            out[i] = float(out[i] % 1.0)
        else:
            out[i] = float(np.clip(out[i], 0.0, 1.0))
    return out


def genome_delta(parent_u: np.ndarray, child_u: np.ndarray) -> np.ndarray:
    """Compute child - parent vector with shortest signed wrap on circular azimuth dims."""
    p = np.asarray(parent_u, dtype=np.float64)
    c = np.asarray(child_u, dtype=np.float64)
    d = c - p
    for i in CIRCULAR_DIMS:
        d[i] = ((c[i] - p[i] + 0.5) % 1.0) - 0.5
    return d


def cold_start_genomes() -> list[tuple[str, str, np.ndarray]]:
    """Exact 3 shared mild PASS cold-start seeds (straight K=1, 3D climb+turn K=1, mild K=2)."""
    i01 = np.array([
        0.15, 0.14, 0.10, 0.75, 0.50, 0.50, 0.50,
        0.20, 0.45, 0.50, 0.50,
        0.10, 0.25, 0.50, 0.00, 0.00, 0.50,
        0.00, 0.50, 0.50, 0.00,
    ], dtype=np.float64)
    i02 = np.array([
        0.50, 0.20, 0.15, 0.75, 0.65, 0.55, 0.60,
        0.25, 0.52, 0.50, 0.50,
        0.14, 0.50, 0.52, 0.08, 0.25, 0.55,
        0.10, 0.50, 0.50, 0.10,
    ], dtype=np.float64)
    i03 = np.array([
        0.15, 0.18, 0.10, 0.25, 0.40, 0.48, 0.48,
        0.78, 0.36, 0.50, 0.55,
        0.12, 0.75, 0.48, 0.06, 0.75, 0.50,
        0.06, 0.50, 0.50, 0.05,
    ], dtype=np.float64)
    return [
        ("I01_mild_straight", "cold_start_mild_straight_K1", i01),
        ("I02_mild_climb_turn", "cold_start_mild_3d_climb_turn_K1", i02),
        ("I03_mild_k2", "cold_start_mild_repeated_K2", i03),
    ]


def genome_to_scenario(
    stack: str,
    u: np.ndarray,
    pair_id: str,
    sim_seed: int,
    stratum: str = "paper",
) -> dict[str, Any]:
    """Deterministically decode normalized 21-D genome u in [0,1]^21 into a PX4 twin-pair scenario dict."""
    if stack not in STACK_BOUNDS:
        raise ValueError(f"Unknown stack: {stack}")
    b = STACK_BOUNDS[stack]
    u = wrap_and_clip_genome(u)

    if u[0] < 1.0 / 3.0:
        maneuver = "straight_3d"
    elif u[0] < 2.0 / 3.0:
        maneuver = "turn_3d"
    else:
        maneuver = "s_curve_3d"

    speed = round(_lerp(u[1], b["speed_min"], b["speed_max"]), 4)
    r_raw = _lerp(u[2], b["radius_max"], b["radius_min"])
    r_phys_min = (speed * speed) / float(b["max_centripetal_m_s2"])
    turn_radius = round(max(b["radius_min"], r_raw, r_phys_min), 4)
    turn_sign = 1.0 if u[3] >= 0.5 else -1.0
    climb_z = round(_lerp(u[4], -b["climb_abs_max"], b["climb_abs_max"]), 4)
    yaw_init = float(b["yaw_init_deg"])
    yaw_off = round(_lerp(u[5], -b["yaw_off_abs_max"], b["yaw_off_abs_max"]), 3)
    path_az = round((yaw_init + yaw_off) % 360.0, 3)
    yaw_sweep = round(_lerp(u[6], -b["yaw_sweep_abs_max"], b["yaw_sweep_abs_max"]), 3)

    k_sw = 2 if u[7] >= 0.50 else 1
    tau_sw1 = round(_lerp(u[8], b["tau_sw1_min"], b["tau_sw1_max"]), 4)
    dwell = round(_lerp(u[9], b["dwell_min"], b["dwell_max"]), 4)
    gap = round(_lerp(u[10], b["gap_min"], b["gap_max"]), 4)

    t_accel = 1.6
    t_turn_start = 1.8
    t_scurve_mid = 3.2
    if k_sw == 1:
        t_brake = max(4.8, round(tau_sw1 + 1.5, 4))
    else:
        tau_sw2 = tau_sw1 + dwell + gap
        t_brake = max(5.2, round(min(6.6, tau_sw2 + 0.9), 4))
    t_decel = 1.4

    wind_spd = round(_lerp(u[11], 0.0, b["wind_spd_max"]), 4)
    wind_az = round(float(u[12]) * 360.0, 3)
    wind_vz = round(_lerp(u[13], -b["wind_vz_abs_max"], b["wind_vz_abs_max"]), 4)
    gust_spd = round(_lerp(u[14], 0.0, b["gust_spd_max"]), 4)
    gust_az = round(float(u[15]) * 360.0, 3)
    gust_off = round(_lerp(u[16], b["gust_off_min"], b["gust_off_max"]), 4)
    gust_dur = 0.85 if gust_spd > 0.05 else 0.0

    payload = round(_lerp(u[17], 0.0, b["payload_max"]), 4)
    cog_x = round(_lerp(u[18], -b["cog_abs_max"], b["cog_abs_max"]), 5) if payload > 1e-4 else 0.0
    cog_y = round(_lerp(u[19], -b["cog_abs_max"], b["cog_abs_max"]), 5) if payload > 1e-4 else 0.0
    thrust_sag = round(_lerp(u[20], 0.0, b["sag_max"]), 4)

    sc: dict[str, Any] = {
        "pair_id": pair_id,
        "stratum": stratum,
        "maneuver": maneuver,
        "speed_m_s": speed,
        "t_accel_s": t_accel,
        "t_turn_start_s": t_turn_start,
        "turn_radius_m": turn_radius,
        "turn_sign": turn_sign,
        "t_scurve_mid_s": t_scurve_mid,
        "t_brake_s": t_brake,
        "t_decel_s": t_decel,
        "climb_z_m": climb_z,
        "yaw_init_deg": yaw_init,
        "path_az_deg": path_az,
        "yaw_sweep_deg": yaw_sweep,
        "k_switches": k_sw,
        "tau_sw1_s": tau_sw1,
        "eval_after_s": 4.0,
        "wind_speed_m_s": wind_spd,
        "wind_az_deg": wind_az,
        "wind_vz_m_s": wind_vz,
        "gust_speed_m_s": gust_spd,
        "gust_az_deg": gust_az,
        "gust_vz_m_s": 0.0,
        "gust_offset_s": gust_off,
        "gust_dur_s": gust_dur,
        "payload_mass_kg": payload,
        "cog_x_m": cog_x,
        "cog_y_m": cog_y,
        "thrust_sag": thrust_sag,
        "sim_seed": int(sim_seed),
        "genome": [round(float(x), 6) for x in u],
    }
    if k_sw == 2:
        sc["dwell_s"] = dwell
        sc["gap_s"] = gap
    return sc


def percentile_ranks(values: list[float] | np.ndarray) -> np.ndarray:
    """Tie-aware mid-rank percentile normalization to [0, 1]; returns [0.5] for N == 1."""
    arr = np.asarray(values, dtype=np.float64)
    n = len(arr)
    if n == 0:
        return np.zeros(0, dtype=np.float64)
    if n == 1:
        return np.array([0.5], dtype=np.float64)
    order = np.argsort(arr, kind="mergesort")
    ranks = np.empty(n, dtype=np.float64)
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(arr[order[j + 1]] - arr[order[i]]) <= 1e-12:
            j += 1
        avg_rank = 0.5 * (i + j)
        for k in range(i, j + 1):
            ranks[order[k]] = avg_rank / float(n - 1)
        i = j + 1
    return ranks


@dataclass
class CorpusEntry:
    iter_idx: int
    pair_id: str
    genome: np.ndarray
    verdict: str
    rho_C: float
    rho_N: float
    B_u: float
    H_x: float
    H_x_stl: float
    failure_signature: str | None
    n_sel: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "iter_idx": int(self.iter_idx),
            "pair_id": self.pair_id,
            "genome": [float(x) for x in self.genome],
            "verdict": self.verdict,
            "rho_C": float(self.rho_C),
            "rho_N": float(self.rho_N),
            "B_u": float(self.B_u),
            "H_x": float(self.H_x),
            "H_x_stl": float(self.H_x_stl),
            "failure_signature": self.failure_signature,
            "n_sel": int(self.n_sel),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "CorpusEntry":
        rc = float(d["rho_C"])
        rn = float(d["rho_N"])
        return cls(
            iter_idx=int(d["iter_idx"]),
            pair_id=str(d["pair_id"]),
            genome=np.asarray(d["genome"], dtype=np.float64),
            verdict=str(d["verdict"]),
            rho_C=rc,
            rho_N=rn,
            B_u=float(d["B_u"]),
            H_x=float(d["H_x"]),
            H_x_stl=float(d.get("H_x_stl", compute_hx_stl(rc, rn))),
            failure_signature=d.get("failure_signature"),
            n_sel=int(d.get("n_sel", 0)),
        )


def compute_priority_scores(
    corpus: list[CorpusEntry],
    arm: str,
    revisit_decay: float = REVISIT_DECAY,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Compute scheduling priority F(c) over valid corpus P_valid (PASS + FAILURE, fail_policy=keep).
    Returns (F_scores, primary_H_tilde, B_tilde, w_eff).
    """
    if not corpus:
        raise ValueError("Cannot compute priority scores on empty valid corpus")
    hx_vals = np.array([e.H_x for e in corpus], dtype=np.float64)
    hx_stl_vals = np.array([e.H_x_stl for e in corpus], dtype=np.float64)
    bu_vals = np.array([e.B_u for e in corpus], dtype=np.float64)
    rho_vals = np.array([e.rho_N for e in corpus], dtype=np.float64)
    nsel_vals = np.array([e.n_sel for e in corpus], dtype=np.float64)

    h_tilde = percentile_ranks(hx_vals)
    h_stl_tilde = percentile_ranks(hx_stl_vals)
    b_tilde = percentile_ranks(bu_vals)
    denom = 1.0 + float(revisit_decay) * nsel_vals

    if arm == "Ours":
        rho_min_corpus = float(np.min(rho_vals))
        w_corpus = float(np.clip(rho_min_corpus - CORP_P20_MARGIN_FLOOR, 0.0, CORP_P20_W_MAX))
        w_eff = np.where(rho_vals > 0.0, w_corpus, 0.0)
        num = h_tilde + w_eff * np.maximum(0.0, b_tilde - h_tilde)
        return num / denom, h_tilde, b_tilde, w_eff
    if arm == "Abl-HardMin-STL":
        w_eff = np.zeros_like(rho_vals)
        return h_stl_tilde / denom, h_stl_tilde, b_tilde, w_eff
    if arm == "Abl-Hx-Only":
        w_eff = np.zeros_like(rho_vals)
        return h_tilde / denom, h_tilde, b_tilde, w_eff
    if arm == "Abl-Bu-Only":
        w_eff = np.zeros_like(rho_vals)
        return b_tilde / denom, h_tilde, b_tilde, w_eff
    raise ValueError(f"compute_priority_scores called for non-guided arm: {arm}")


def select_parent(
    corpus: list[CorpusEntry],
    arm: str,
    rng: np.random.Generator,
    revisit_decay: float = REVISIT_DECAY,
) -> tuple[int, dict[str, Any]]:
    """Select parent index from P_valid maximizing F(c) (unbiased random tie-breaking)."""
    scores, h_tilde, b_tilde, w_eff = compute_priority_scores(corpus, arm, revisit_decay=revisit_decay)
    best_val = float(np.max(scores))
    best_indices = np.where(scores >= best_val - 1e-12)[0]
    chosen = int(rng.choice(best_indices))
    e = corpus[chosen]
    diag = {
        "parent_pair_id": e.pair_id,
        "parent_iter_idx": int(e.iter_idx),
        "parent_verdict": e.verdict,
        "parent_rho_N": round(e.rho_N, 5),
        "parent_H_x": round(e.H_x, 6),
        "parent_H_x_stl": round(e.H_x_stl, 6),
        "parent_B_u": round(e.B_u, 6),
        "parent_H_tilde": round(float(h_tilde[chosen]), 5),
        "parent_B_tilde": round(float(b_tilde[chosen]), 5),
        "parent_w_eff": round(float(w_eff[chosen]), 5),
        "corpus_rho_min": round(float(min(x.rho_N for x in corpus)), 5),
        "parent_F_score": round(float(scores[chosen]), 6),
        "parent_n_sel_before": int(e.n_sel),
        "corpus_size": len(corpus),
    }
    return chosen, diag


def adaptive_sigma_for_rho(rho_n: float, rng: np.random.Generator) -> tuple[float, str]:
    """Sample normalized [0,1] Gaussian step scale sigma according to parent safety margin rho_N."""
    if rho_n >= 0.50:
        return float(rng.uniform(0.25, 0.35)), "plateau"
    if rho_n > 0.15:
        return float(rng.uniform(0.15, 0.22)), "transition"
    return float(rng.uniform(0.08, 0.12)), "redline"


def mutate_adaptive_momentum(
    parent_u: np.ndarray,
    parent_rho_n: float,
    momentum_queue: deque[np.ndarray],
    rng: np.random.Generator,
) -> tuple[np.ndarray, dict[str, Any]]:
    """
    Locked AdaptiveMomentum mutation:
      - 35% (when queue non-empty): extrapolate along a recent valid delta_c with alpha in [0.6, 1.2] + mild noise.
      - 65% (or empty queue): perturb 2-3 randomly chosen physical blocks with rho_N-adaptive sigma.
    """
    parent_u = wrap_and_clip_genome(parent_u)
    sigma, regime = adaptive_sigma_for_rho(parent_rho_n, rng)

    use_momentum = (len(momentum_queue) > 0) and (float(rng.random()) < MOMENTUM_PROB)
    if use_momentum:
        q_idx = int(rng.integers(0, len(momentum_queue)))
        delta_c = momentum_queue[q_idx]
        alpha = float(rng.uniform(*MOMENTUM_ALPHA_RANGE))
        eta_sigma = MOMENTUM_ETA_RATIO * sigma
        eta = rng.normal(0.0, eta_sigma, size=GENOME_DIM)
        child_u = wrap_and_clip_genome(parent_u + alpha * delta_c + eta)
        meta = {
            "op": "momentum",
            "regime": regime,
            "sigma": round(sigma, 4),
            "alpha": round(alpha, 4),
            "eta_sigma": round(eta_sigma, 4),
            "queue_len": len(momentum_queue),
            "queue_idx": q_idx,
        }
        return child_u, meta

    n_blocks = int(rng.choice([2, 3]))
    chosen_blocks = sorted(int(b) for b in rng.choice(len(PHYSICAL_BLOCKS), size=n_blocks, replace=False))
    child_u = parent_u.copy()
    for b_idx in chosen_blocks:
        dims = PHYSICAL_BLOCKS[b_idx]
        child_u[list(dims)] += rng.normal(0.0, sigma, size=len(dims))
    child_u = wrap_and_clip_genome(child_u)
    meta = {
        "op": "adaptive_block",
        "regime": regime,
        "sigma": round(sigma, 4),
        "n_blocks": n_blocks,
        "blocks": chosen_blocks,
        "block_names": [BLOCK_NAMES[b] for b in chosen_blocks],
        "queue_len": len(momentum_queue),
    }
    return child_u, meta


def should_push_momentum(
    arm: str,
    parent: CorpusEntry,
    child_hx: float,
    child_hx_stl: float,
    child_bu: float,
    child_verdict: str,
    child_rho_n: float,
    corpus_rho_min: float,
) -> tuple[bool, str]:
    """Arm-specific momentum push rule (INVALID children NEVER enter the momentum queue)."""
    if child_verdict not in ("PASS", "FAILURE"):
        return False, "invalid"
    if arm == "Ours":
        hx_imp = (float(child_hx) > parent.H_x + V2_MOM_HX_EPS) or (
            float(child_rho_n) < parent.rho_N - V2_MOM_RHO_DROP
        )
        bu_gain = float(child_bu) > V2_MOM_BU_RATIO * parent.B_u
        corp_plateau = float(corpus_rho_min) > V2_MOM_CORP_RHO_MIN
        non_regressive = (float(child_hx) >= V2_MOM_HX_KEEP_RATIO * parent.H_x) and (
            float(child_rho_n) <= parent.rho_N + V2_MOM_RHO_TOL
        )
        bu_guarded = bu_gain and corp_plateau and non_regressive
        if hx_imp and bu_guarded:
            return True, "both_Hx_Bu"
        if hx_imp:
            return True, "Hx"
        if bu_guarded:
            return True, "Bu_guarded"
        return False, "none"
    if arm == "Abl-HardMin-STL":
        return (True, "Hx_stl") if (float(child_hx_stl) > parent.H_x_stl + 1e-9) else (False, "none")
    if arm == "Abl-Hx-Only":
        return (True, "Hx") if (float(child_hx) > parent.H_x + 1e-9) else (False, "none")
    if arm == "Abl-Bu-Only":
        return (True, "Bu") if (float(child_bu) > parent.B_u + 1e-9) else (False, "none")
    return False, "non_guided"


@dataclass
class CampaignState:
    stack: str
    arm: str
    seed: int
    budget: int
    corpus: list[CorpusEntry] = field(default_factory=list)
    history: list[dict[str, Any]] = field(default_factory=list)
    momentum_queue: deque[np.ndarray] = field(default_factory=lambda: deque(maxlen=MOMENTUM_QUEUE_CAP))
    invalid_count: int = 0
    rng_state: dict[str, Any] | None = None

    def save(self, path: Path, rng: np.random.Generator) -> None:
        self.rng_state = rng.bit_generator.state
        payload = {
            "stack": self.stack,
            "arm": self.arm,
            "seed": int(self.seed),
            "budget": int(self.budget),
            "invalid_count": int(self.invalid_count),
            "corpus": [e.to_dict() for e in self.corpus],
            "history": self.history,
            "momentum_queue": [[float(x) for x in d] for d in self.momentum_queue],
            "rng_state": self.rng_state,
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        tmp.replace(path)

    @classmethod
    def load(cls, path: Path) -> tuple["CampaignState", np.random.Generator]:
        raw = json.loads(path.read_text(encoding="utf-8"))
        st = cls(
            stack=str(raw["stack"]),
            arm=str(raw["arm"]),
            seed=int(raw["seed"]),
            budget=int(raw["budget"]),
            corpus=[CorpusEntry.from_dict(x) for x in raw["corpus"]],
            history=list(raw["history"]),
            momentum_queue=deque(
                [np.asarray(d, dtype=np.float64) for d in raw["momentum_queue"]],
                maxlen=MOMENTUM_QUEUE_CAP,
            ),
            invalid_count=int(raw["invalid_count"]),
            rng_state=raw.get("rng_state"),
        )
        rng = np.random.default_rng(st.seed)
        if st.rng_state is not None:
            rng.bit_generator.state = st.rng_state
        return st, rng
