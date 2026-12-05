#!/usr/bin/env python3
"""
Phase 2 Cross-Platform Unified QD + Non-Contraction Fuzzer Core (`ICov2-HxNC`).

Locked specification (ZERO multiplicative cell decay, ZERO extra random resets, ZERO B_u confusion):
  - 4 Guided Arms (all sharing identical paired LHS4 cold start t=1..4, AdaptiveMomentum, lin025, fail_policy=keep):
      1. SingleObj_Hx   : Q(c) = rank(H_x), beta_cov = 0, pure H_x momentum.
      2. SingleObj_HxNC : Q(c) = 0.5 * (rank(H_x) + rank_K(e_late)), beta_cov = 0, H_x + guarded e_late momentum.
      3. ICov2_Hx       : Q(c) = rank(H_x), additive ICov2 novelty bonus beta_cov(A)/(1+n_cell(Phi(c))), pure H_x momentum.
      4. ICov2_HxNC     : Q(c) = 0.5 * (rank(H_x) + rank_K(e_late)), additive ICov2 novelty bonus, H_x + guarded e_late momentum.
  - Same-topology percentile ranking rank_K(e_late):
      * K=1 and K=2 ranked independently when group size >= 3; falls back to global percentile rank when < 3.
  - Non-suppressive additive ICov2 priority:
      beta_cov(A) = 0.35 * (1 - |A| / 16) + 0.15
      F(c) = (Q(c) + beta_cov(A) / (1 + n_cell(Phi(c)))) / (1 + 0.25 * n_sel(c))
  - LHS4 paired cold start: 4-point Latin Hypercube over [0,1]^21 (guarantees exact 2xK1 + 2xK2 on dim 7).
  - Non-regressive pure momentum:
      * H_x strictly improved (child_Hx > parent.H_x + 1e-4) -> push.
      * For HxNC arms: e_late > 1.15 * parent.e_late ONLY IF non-regressive
        (child_Hx >= 0.90 * parent.H_x AND child_rho_N <= parent.rho_N + 0.05) -> push.
      * INVALID children never enter corpus, never count toward |A|, never enter momentum queue.
"""

from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from common_env import STACK_BOUNDS

PHASE2_GUIDED_ARMS = ("SingleObj_Hx", "SingleObj_HxNC", "ICov2_Hx", "ICov2_HxNC")
PHASE2_ALL_ARMS = ("ICov2_HxNC", "ICov2_Hx", "SingleObj_HxNC", "SingleObj_Hx", "Random-Uniform")
PHASE2_SEEDS = (202612051, 202612052, 202612053, 202612054, 202612055)

GENOME_DIM = 21
N_INTERFACE_CELLS = 16
LHS_COUNT = 4

BLOCK_NAMES = ("IN-1_maneuver", "IN-2_switching", "IN-3_wind_gust", "IN-4_payload_sag")
PHYSICAL_BLOCKS: tuple[tuple[int, ...], ...] = (
    (0, 1, 2, 3, 4, 5, 6),        # IN-1: maneuver, speed, turn_tight, turn_sign, climb_z, yaw_off, yaw_sweep
    (7, 8, 9, 10),                # IN-2: k_sw, tau_sw1, dwell, gap
    (11, 12, 13, 14, 15, 16),     # IN-3: wind_spd, wind_az, wind_vz, gust_spd, gust_az, gust_off
    (17, 18, 19, 20),             # IN-4: payload, cog_x, cog_y, thrust_sag
)
CIRCULAR_DIMS = frozenset({12, 15})  # wind_az_deg, gust_az_deg wrap mod 1.0

# Locked hyperparameters (synchronized with Crazyflie Exp 10b)
ICOV2_BETA_SPAN = 0.35
ICOV2_BETA_FLOOR = 0.15
REVISIT_DECAY = 0.25
MOMENTUM_PROB = 0.35
MOMENTUM_QUEUE_CAP = 16
MOMENTUM_ALPHA_RANGE = (0.60, 1.20)
MOMENTUM_ETA_RATIO = 0.20

MOM_HX_EPS = 1e-4
MOM_ELATE_RATIO = 1.15
MOM_HX_KEEP_RATIO = 0.90
MOM_RHO_TOL = 0.05


def _lerp(u: float, lo: float, hi: float) -> float:
    return float(lo + (hi - lo) * float(u))


def wrap_and_clip_genome(u: np.ndarray) -> np.ndarray:
    out = np.asarray(u, dtype=np.float64).copy()
    assert out.shape == (GENOME_DIM,), f"Expected shape ({GENOME_DIM},), got {out.shape}"
    for i in range(GENOME_DIM):
        if i in CIRCULAR_DIMS:
            out[i] = float(out[i] % 1.0)
        else:
            out[i] = float(np.clip(out[i], 0.0, 1.0))
    return out


def genome_delta(parent_u: np.ndarray, child_u: np.ndarray) -> np.ndarray:
    p = np.asarray(parent_u, dtype=np.float64)
    c = np.asarray(child_u, dtype=np.float64)
    d = c - p
    for i in CIRCULAR_DIMS:
        d[i] = ((c[i] - p[i] + 0.5) % 1.0) - 0.5
    return d


def generate_lhs4_genomes(seed: int) -> list[np.ndarray]:
    """
    Deterministic 4-point Latin Hypercube in [0,1]^21 for paired seed `seed`.
    Guarantees quartile coverage on every single dimension AND exact 2xK1 + 2xK2 on dim 7 (u_k_sw < 0.5 vs >= 0.5).
    """
    rng = np.random.default_rng(int(seed) * 7 + 13)
    mat = np.zeros((LHS_COUNT, GENOME_DIM), dtype=np.float64)
    for d in range(GENOME_DIM):
        strata = (np.arange(LHS_COUNT, dtype=np.float64) + rng.uniform(0.0, 1.0, size=LHS_COUNT)) / float(LHS_COUNT)
        rng.shuffle(strata)
        mat[:, d] = strata
    return [wrap_and_clip_genome(mat[i]) for i in range(LHS_COUNT)]


def genome_to_scenario(
    stack: str,
    u: np.ndarray,
    pair_id: str,
    sim_seed: int,
    stratum: str = "phase2_qd",
) -> dict[str, Any]:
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


def rank_k_e_late(e_late_vals: np.ndarray, k_vals: np.ndarray) -> np.ndarray:
    """
    Same-topology percentile rank rank_K(e_late):
      - Ranks K=1 entries strictly within K=1 and K=2 entries strictly within K=2.
      - For any topology group with < 3 samples, falls back to global percentile rank.
    """
    n = len(e_late_vals)
    if n == 0:
        return np.zeros(0, dtype=np.float64)
    global_r = percentile_ranks(e_late_vals)
    out = global_r.copy()
    for kval in (1, 2):
        idx = np.where(k_vals == kval)[0]
        if len(idx) >= 3:
            out[idx] = percentile_ranks(e_late_vals[idx])
    return out


@dataclass
class CorpusEntry:
    iter_idx: int
    pair_id: str
    genome: np.ndarray
    verdict: str
    rho_C: float
    rho_N: float
    H_x: float
    e_late: float
    k_switches: int
    cell_id: int
    cell_label: str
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
            "H_x": float(self.H_x),
            "e_late": float(self.e_late),
            "k_switches": int(self.k_switches),
            "cell_id": int(self.cell_id),
            "cell_label": self.cell_label,
            "failure_signature": self.failure_signature,
            "n_sel": int(self.n_sel),
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> "CorpusEntry":
        return cls(
            iter_idx=int(d["iter_idx"]),
            pair_id=str(d["pair_id"]),
            genome=np.asarray(d["genome"], dtype=np.float64),
            verdict=str(d["verdict"]),
            rho_C=float(d["rho_C"]),
            rho_N=float(d["rho_N"]),
            H_x=float(d["H_x"]),
            e_late=float(d["e_late"]),
            k_switches=int(d["k_switches"]),
            cell_id=int(d["cell_id"]),
            cell_label=str(d["cell_label"]),
            failure_signature=d.get("failure_signature"),
            n_sel=int(d.get("n_sel", 0)),
        )


def compute_priority_scores(
    corpus: list[CorpusEntry],
    arm: str,
    cell_sel_counts: dict[int, int],
    revisit_decay: float = REVISIT_DECAY,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]:
    """
    Compute locked Phase 2 priority F(c) over valid corpus P_valid (fail_policy = keep).
    Returns (F_scores, Q_scores, H_rank, elate_rank_K, novelty_bonus, beta_cov).
    """
    if not corpus:
        raise ValueError("Cannot compute priority scores on empty valid corpus")
    if arm not in PHASE2_GUIDED_ARMS:
        raise ValueError(f"Unknown guided arm: {arm}")

    hx_vals = np.array([e.H_x for e in corpus], dtype=np.float64)
    el_vals = np.array([e.e_late for e in corpus], dtype=np.float64)
    k_vals = np.array([e.k_switches for e in corpus], dtype=np.int32)
    nsel_vals = np.array([e.n_sel for e in corpus], dtype=np.float64)

    h_rank = percentile_ranks(hx_vals)
    el_rank_k = rank_k_e_late(el_vals, k_vals)

    if arm in ("SingleObj_HxNC", "ICov2_HxNC"):
        q_scores = 0.5 * (h_rank + el_rank_k)
    else:
        q_scores = h_rank.copy()

    covered_cells = {int(e.cell_id) for e in corpus}
    if arm in ("ICov2_Hx", "ICov2_HxNC"):
        beta_cov = float(ICOV2_BETA_SPAN * (1.0 - len(covered_cells) / float(N_INTERFACE_CELLS)) + ICOV2_BETA_FLOOR)
        ncell_arr = np.array([float(cell_sel_counts.get(int(e.cell_id), 0)) for e in corpus], dtype=np.float64)
        novelty = beta_cov / (1.0 + ncell_arr)
    else:
        beta_cov = 0.0
        novelty = np.zeros(len(corpus), dtype=np.float64)

    denom = 1.0 + float(revisit_decay) * nsel_vals
    f_scores = (q_scores + novelty) / denom
    return f_scores, q_scores, h_rank, el_rank_k, novelty, beta_cov


def select_parent(
    corpus: list[CorpusEntry],
    arm: str,
    cell_sel_counts: dict[int, int],
    rng: np.random.Generator,
    revisit_decay: float = REVISIT_DECAY,
) -> tuple[int, dict[str, Any]]:
    f_scores, q_scores, h_rank, el_rank_k, novelty, beta_cov = compute_priority_scores(
        corpus, arm, cell_sel_counts, revisit_decay=revisit_decay
    )
    best_val = float(np.max(f_scores))
    best_indices = np.where(f_scores >= best_val - 1e-12)[0]
    chosen = int(rng.choice(best_indices))
    e = corpus[chosen]
    diag = {
        "parent_pair_id": e.pair_id,
        "parent_iter_idx": int(e.iter_idx),
        "parent_verdict": e.verdict,
        "parent_rho_N": round(e.rho_N, 5),
        "parent_H_x": round(e.H_x, 6),
        "parent_e_late": round(e.e_late, 6),
        "parent_cell_id": int(e.cell_id),
        "parent_cell_label": e.cell_label,
        "parent_n_cell_before": int(cell_sel_counts.get(int(e.cell_id), 0)),
        "parent_n_sel_before": int(e.n_sel),
        "parent_H_rank": round(float(h_rank[chosen]), 5),
        "parent_e_late_rank_K": round(float(el_rank_k[chosen]), 5),
        "parent_Q": round(float(q_scores[chosen]), 5),
        "parent_novelty": round(float(novelty[chosen]), 5),
        "beta_cov": round(float(beta_cov), 5),
        "n_covered_cells": len({int(x.cell_id) for x in corpus}),
        "parent_F_score": round(float(f_scores[chosen]), 6),
        "corpus_size": len(corpus),
    }
    return chosen, diag


def adaptive_sigma_for_rho(rho_n: float, rng: np.random.Generator) -> tuple[float, str]:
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
    child_e_late: float,
    child_rho_n: float,
    child_verdict: str,
) -> tuple[bool, str]:
    """
    Non-regressive pure momentum push rule (0% reverse-to-safety guarantee):
      - INVALID children NEVER enter momentum queue.
      - All 4 arms: H_x strictly improves (> parent.H_x + 1e-4) -> push.
      - HxNC arms additionally allow e_late > 1.15 * parent.e_late ONLY IF non-regressive
        (child_Hx >= 0.90 * parent.H_x AND child_rho_N <= parent.rho_N + 0.05).
    """
    if child_verdict not in ("PASS", "FAILURE"):
        return False, "invalid"
    hx_imp = float(child_hx) > parent.H_x + MOM_HX_EPS
    if arm in ("SingleObj_HxNC", "ICov2_HxNC"):
        el_gain = float(child_e_late) > MOM_ELATE_RATIO * parent.e_late
        non_reg = (float(child_hx) >= MOM_HX_KEEP_RATIO * parent.H_x) and (
            float(child_rho_n) <= parent.rho_N + MOM_RHO_TOL
        )
        el_guarded = el_gain and non_reg
        if hx_imp and el_guarded:
            return True, "both_Hx_eLate"
        if hx_imp:
            return True, "Hx"
        if el_guarded:
            return True, "eLate_guarded"
        return False, "none"
    return (True, "Hx") if hx_imp else (False, "none")


@dataclass
class CampaignState:
    stack: str
    arm: str
    seed: int
    budget: int
    corpus: list[CorpusEntry] = field(default_factory=list)
    cell_sel_counts: dict[int, int] = field(default_factory=dict)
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
            "cell_sel_counts": {str(k): int(v) for k, v in self.cell_sel_counts.items()},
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
            cell_sel_counts={int(k): int(v) for k, v in raw.get("cell_sel_counts", {}).items()},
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
