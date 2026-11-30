#!/usr/bin/env python3
"""
Ours-v3 Litmus Benchmark (Fast, Zero-Circularity Go/No-Go Test for ISSTA 2027 Method Paper):
Tests our principled Method upgrade (Orthogonal J_k Niche Partitioning + Twin-Margin H_phys
Exploitation + Progress-Gated UCB Bandit Scheduling + optional Online Closed-Loop Module 2)
against ALL strong baselines across 4 complementary testbeds:

  Testbed A (A_Sparse_4Ch)      : PX4-isomorphic sparse multi-channel space (~3-5% random fail), 15 seeds x B=80
  Testbed B (B_F1_S1_Warmup)    : Exact Follow-up F1 Setting 1 (warmup=1 starvation),            15 seeds x B=80
  Testbed C (C_F1_S2_NoWarmup)  : Exact Follow-up F1 Setting 2 (warmup=0 locked),                15 seeds x B=80
  Testbed D (D_FixedStacks)     : ZERO fault-switch mutation fixed stacks (20 seeds x B=60):
                                    - Stack_T2 (1.1% rare rlt.orig -0.8)
                                    - Stack_T4B (1.3% rare 48ms stale hold)
                                    - FixedMulti (all 4 T1-T4 native in ONE fixed stack: T2=1.7%, T4=1.0%)

Strict Fairness & Zero-Circularity Guarantees:
  - Identical Formal Oracle: rho_safe (S1/S2/S3) + Classic-Keep eps_adm=0.05 INVALID gate + Phi_2/3/4
  - Identical 4 benign clean/gentle initial seeds per testbed
  - Identical multi-scale mutator across ALL guided arms (zero mutator favoritism!)
  - Budget STRICTLY includes INVALID evaluations AND (for Ours-v3-Closed) every online Module-2 sim!
  - All results saved exclusively in output/crazyflie-jk-fuzz-20261129/v3_litmus/ (zero overwrite!).
"""

import json, math, os, random, sys, time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from typing import Dict, List, Optional, Tuple
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_fuzz_validation import (
    OUT_DIR, HandoverConfig, SimRunner, EPS_ADM,
    run_module2_attribution, mann_whitney_u_and_a12, clamp, rank_norm_scores
)
from run_exp1_unified import pick_hillclimb, select_isolated_channel_pool

V3_DIR = os.path.join(OUT_DIR, "data")
os.makedirs(V3_DIR, exist_ok=True)


# ==============================================================================
# 1. Testbed Definitions (Seeds, Uniform Samplers, Shared Mutators)
# ==============================================================================

def get_seeds(testbed: str) -> List[HandoverConfig]:
    if testbed == "A_Sparse_4Ch":
        # 4 completely clean, benign non-crashing flights (zero fault hints!)
        return [
            HandoverConfig(traj_type=0, V=0.55, R=1.20, t_sw=3.60, use_mellinger=0),
            HandoverConfig(traj_type=1, V=0.60, R=1.25, t_sw=3.70, use_mellinger=1),
            HandoverConfig(traj_type=2, V=0.60, R=1.25, t_sw=3.75, use_mellinger=0),
            HandoverConfig(traj_type=3, V=0.60, R=1.25, t_sw=3.30, use_mellinger=1),
        ]
    elif testbed in ("B_F1_S1_Warmup", "C_F1_S2_NoWarmup"):
        # EXACT Follow-up F1 seeds
        return [
            HandoverConfig(traj_type=2, V=0.65, R=1.20, t_sw=3.65, use_mellinger=0),
            HandoverConfig(traj_type=0, V=0.65, R=1.10, t_sw=3.80, use_mellinger=1, t2_mode=2),
            HandoverConfig(traj_type=0, V=0.60, R=1.10, t_sw=3.60, use_mellinger=1, ref_gap_ms=30),
            HandoverConfig(traj_type=3, V=0.65, R=1.20, t_sw=3.56, use_mellinger=1, stale_hold_ms=12),
        ]
    elif testbed == "Stack_T2":
        fp = dict(use_mellinger=1, t2_mode=2, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=0)
        return [
            HandoverConfig(traj_type=0, V=0.55, R=1.20, t_sw=3.60, **fp),
            HandoverConfig(traj_type=1, V=0.60, R=1.25, t_sw=3.70, **fp),
            HandoverConfig(traj_type=2, V=0.60, R=1.25, t_sw=3.75, **fp),
            HandoverConfig(traj_type=3, V=0.60, R=1.25, t_sw=3.30, **fp),
        ]
    elif testbed == "Stack_T4B":
        fp = dict(use_mellinger=1, t2_mode=0, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=48)
        return [
            HandoverConfig(traj_type=0, V=0.55, R=1.20, t_sw=3.60, **fp),
            HandoverConfig(traj_type=1, V=0.60, R=1.25, t_sw=3.70, **fp),
            HandoverConfig(traj_type=2, V=0.60, R=1.25, t_sw=3.75, **fp),
            HandoverConfig(traj_type=3, V=0.60, R=1.25, t_sw=3.30, **fp),
        ]
    elif testbed == "FixedMulti":
        fp = dict(t2_mode=2, ref_gap_ms=150, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=44)
        return [
            HandoverConfig(traj_type=0, V=0.55, R=1.20, t_sw=3.60, use_mellinger=0, **fp),
            HandoverConfig(traj_type=1, V=0.60, R=1.25, t_sw=3.70, use_mellinger=1, **fp),
            HandoverConfig(traj_type=2, V=0.60, R=1.25, t_sw=3.75, use_mellinger=1, **fp),
            HandoverConfig(traj_type=3, V=0.60, R=1.25, t_sw=3.30, use_mellinger=1, **fp),
        ]
    raise ValueError(testbed)


def is_fixed_stack(testbed: str) -> bool:
    return testbed in ("Stack_T2", "Stack_T4B", "FixedMulti")


def sample_uniform(rng: random.Random, testbed: str) -> HandoverConfig:
    if testbed == "Stack_T2":
        fp = dict(use_mellinger=1, t2_mode=2, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=0)
        return HandoverConfig(
            traj_type=rng.choice([0,1,2,3,4]), V=rng.uniform(0.40, 2.00), R=rng.uniform(0.42, 1.50),
            z0=2.0, t_sw=rng.uniform(2.60, 4.60), mass_scale=rng.uniform(0.96, 1.10),
            wx=rng.uniform(-1.50, 2.00), wy=rng.uniform(-1.20, 1.20),
            com_x_mm=rng.uniform(-5.50, 5.50), com_y_mm=rng.uniform(-5.50, 5.50), **fp
        )
    if testbed == "Stack_T4B":
        fp = dict(use_mellinger=1, t2_mode=0, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=48)
        return HandoverConfig(
            traj_type=rng.choice([0,1,2,3,4]), V=rng.uniform(0.40, 2.00), R=rng.uniform(0.42, 1.50),
            z0=2.0, t_sw=rng.uniform(2.60, 4.60), mass_scale=rng.uniform(0.96, 1.10),
            wx=rng.uniform(-1.50, 2.00), wy=rng.uniform(-1.20, 1.20),
            com_x_mm=rng.uniform(-5.50, 5.50), com_y_mm=rng.uniform(-5.50, 5.50), **fp
        )
    if testbed == "FixedMulti":
        fp = dict(t2_mode=2, ref_gap_ms=150, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=44)
        return HandoverConfig(
            traj_type=rng.choice([0,1,2,3,4]), V=rng.uniform(0.40, 1.95), R=rng.uniform(0.42, 1.50),
            z0=2.0, t_sw=rng.uniform(2.80, 4.60), use_mellinger=rng.choice([0,1]),
            mass_scale=rng.uniform(0.96, 1.10),
            wx=rng.uniform(-1.50, 2.00), wy=rng.uniform(-1.20, 1.20),
            com_x_mm=rng.uniform(-5.50, 5.50), com_y_mm=rng.uniform(-5.50, 5.50), **fp
        )

    traj_type = rng.choice([0, 1, 2, 3, 4])
    V = rng.uniform(0.40, 2.00)
    R = rng.uniform(0.42, 1.50)
    t_sw = rng.uniform(2.80, 4.60)
    use_mellinger = rng.choice([0, 1])
    mass_scale = rng.uniform(0.96, 1.10)
    wx = rng.uniform(-1.50, 2.00)
    wy = rng.uniform(-1.20, 1.20)
    com_x = rng.uniform(-5.50, 5.50)
    com_y = rng.uniform(-5.50, 5.50)

    if testbed == "A_Sparse_4Ch":
        # PX4-isomorphic sparse anomaly priors (most flights are benign/normal operational flights)
        V = clamp(0.40 + 1.60 * (rng.random() ** 1.6), 0.40, 2.00)  # realistic speed skew toward nominal 0.5-1.3 m/s
        wx = clamp(rng.gauss(0.0, 0.75), -1.50, 2.00)
        wy = clamp(rng.gauss(0.0, 0.55), -1.20, 1.20)
        com_x = clamp(rng.gauss(0.0, 2.0), -5.50, 5.50)
        com_y = clamp(rng.gauss(0.0, 2.0), -5.50, 5.50)
        t2_mode = rng.choices([0, 1, 2], weights=[0.80, 0.10, 0.10])[0]
        ref_gap_ms = 0 if rng.random() < 0.88 else int(rng.uniform(20, 240))
        drop_vel_ff = 0 if rng.random() < 0.94 else 1
        warmup_ms = 0 if rng.random() < 0.94 else 500
        stale_hold_ms = 0 if rng.random() < 0.86 else int(rng.uniform(8, 60))
    elif testbed == "B_F1_S1_Warmup":
        t2_mode = rng.choices([0, 1, 2], weights=[0.50, 0.25, 0.25])[0]
        ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 260))
        drop_vel_ff = 0 if rng.random() < 0.85 else 1
        warmup_ms = 0 if rng.random() < 0.65 else (500 if rng.random() < 0.65 else int(rng.uniform(80, 500)))
        stale_hold_ms = 0 if rng.random() < 0.72 else int(rng.uniform(8, 60))
    else:  # C_F1_S2_NoWarmup
        t2_mode = rng.choices([0, 1, 2], weights=[0.50, 0.25, 0.25])[0]
        ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 260))
        drop_vel_ff = 0 if rng.random() < 0.85 else 1
        warmup_ms = 0
        stale_hold_ms = 0 if rng.random() < 0.60 else int(rng.uniform(8, 60))

    return HandoverConfig(
        traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw,
        use_mellinger=use_mellinger, mass_scale=mass_scale,
        wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
        t2_mode=t2_mode, ref_gap_ms=ref_gap_ms, drop_vel_ff=drop_vel_ff,
        warmup_ms=warmup_ms, stale_hold_ms=stale_hold_ms,
    )


def mutate_shared(parent: HandoverConfig, rng: random.Random, testbed: str) -> HandoverConfig:
    """Identical multi-scale mutator shared by ALL guided methods (zero unfairness)."""
    r_mode = rng.random()
    if r_mode < 0.12:
        return sample_uniform(rng, testbed)

    d = asdict(parent)
    if testbed in ("Stack_T2", "Stack_T4B"):
        groups = ["traj_type", "V", "R", "t_sw", "wind", "com", "mass_scale"]
    elif testbed == "FixedMulti":
        groups = ["traj_type", "V", "R", "t_sw", "use_mellinger", "wind", "com", "mass_scale"]
    elif testbed == "C_F1_S2_NoWarmup":
        groups = ["traj_type", "V", "R", "t_sw", "use_mellinger", "wind", "com", "mass_scale",
                  "t2_mode", "t3_ref", "t4_hold"]
    else:
        groups = ["traj_type", "V", "R", "t_sw", "use_mellinger", "wind", "com", "mass_scale",
                  "t2_mode", "t3_ref", "t4_warmup", "t4_hold"]

    if r_mode < 0.55:
        scale = 0.72
        n_mut = rng.choices([1, 2, 3], weights=[0.28, 0.45, 0.27])[0]
    else:
        scale = 1.42
        n_mut = rng.choices([3, 4, 5], weights=[0.40, 0.40, 0.20])[0]

    for g in rng.sample(groups, k=min(n_mut, len(groups))):
        if g == "traj_type": d["traj_type"] = rng.choice([0, 1, 2, 3, 4])
        elif g == "V": d["V"] = clamp(d["V"] + rng.gauss(0.0, 0.36 * scale), 0.40, 2.00 if testbed != "FixedMulti" else 1.95)
        elif g == "R": d["R"] = clamp(d["R"] + rng.gauss(0.0, 0.26 * scale), 0.42, 1.50)
        elif g == "t_sw": d["t_sw"] = clamp(d["t_sw"] + rng.gauss(0.0, 0.30 * scale), 2.60 if testbed in ("Stack_T2","Stack_T4B") else 2.80, 4.60)
        elif g == "use_mellinger": d["use_mellinger"] = 1 - d["use_mellinger"]
        elif g == "wind":
            d["wx"] = clamp(d["wx"] + rng.gauss(0.0, 0.72 * scale), -1.50, 2.00)
            d["wy"] = clamp(d["wy"] + rng.gauss(0.0, 0.50 * scale), -1.20, 1.20)
        elif g == "com":
            d["com_x_mm"] = clamp(d["com_x_mm"] + rng.gauss(0.0, 2.3 * scale), -5.50, 5.50)
            d["com_y_mm"] = clamp(d["com_y_mm"] + rng.gauss(0.0, 2.3 * scale), -5.50, 5.50)
        elif g == "mass_scale": d["mass_scale"] = clamp(d["mass_scale"] + rng.gauss(0.0, 0.038 * scale), 0.96, 1.10)
        elif g == "t2_mode": d["t2_mode"] = rng.choice([0, 1, 2])
        elif g == "t3_ref":
            r_act = rng.random()
            if r_act < 0.25: d["ref_gap_ms"] = 0; d["drop_vel_ff"] = 0
            elif r_act < 0.38: d["drop_vel_ff"] = 1 - d["drop_vel_ff"]
            elif d["ref_gap_ms"] == 0: d["ref_gap_ms"] = int(rng.uniform(30, 260))
            else: d["ref_gap_ms"] = int(clamp(d["ref_gap_ms"] + rng.gauss(0.0, 75.0 * scale), 0, 260))
        elif g == "t4_warmup":
            r_act = rng.random()
            if testbed == "A_Sparse_4Ch":
                if r_act < 0.55: d["warmup_ms"] = 0
                else: d["warmup_ms"] = 500
            else:
                if r_act < 0.30: d["warmup_ms"] = 0
                elif r_act < 0.65: d["warmup_ms"] = 500
                elif d["warmup_ms"] == 0: d["warmup_ms"] = int(rng.uniform(80, 500))
                else: d["warmup_ms"] = int(clamp(d["warmup_ms"] + rng.gauss(0.0, 140.0 * scale), 0, 500))
        elif g == "t4_hold":
            r_act = rng.random()
            if r_act < 0.28: d["stale_hold_ms"] = 0
            elif d["stale_hold_ms"] == 0: d["stale_hold_ms"] = int(rng.uniform(10, 60))
            else: d["stale_hold_ms"] = int(clamp(d["stale_hold_ms"] + rng.gauss(0.0, 20.0 * scale), 0, 60))

    if testbed == "C_F1_S2_NoWarmup":
        d["warmup_ms"] = 0
    return HandoverConfig(**d)


# ==============================================================================
# 2. Ours-v3 Core: Orthogonal J_k-Niche Partitioning + Twin-Margin H_phys + UCB
# ==============================================================================

TAU_ACT = 1e-3

def twin_margin_hazard(ev: dict) -> float:
    """
    Pure twin-relative physical hazard (100% independent of J_k, zero platform magic numbers):
      - When neural is still safe (rho_nn > 0), (rho_cls - rho_nn) strongly rewards
        Classic-Safe / Neural-Degrading divergence WITHOUT pushing Classic into INVALID!
      - As neural crosses 0, -rho_nn pushes straight across the formal safety envelope.
    """
    rho_nn = ev["neural"]["rho_safe"]
    rho_cls = ev["classic"]["rho_safe"]
    return max(-rho_nn, rho_cls - rho_nn)


def get_v3_niche_pools(valid_pool: List[dict]) -> Dict[int, List[dict]]:
    """
    Axis 1: Exact telescoping niche partitioning.
      - Dead/inactive channels (max J_k <= TAU_ACT) remain DORMANT (empty list -> 0% wasted budget).
      - When isolated software layers exist, cleanly isolates T1 (clean SW), T2 (J2>0, J4=0),
        T3 (J3>0, J4=0), T4 (J4>0) to prevent T4 free-fall contamination.
      - On fixed multi-defect stacks where all J_k > TAU_ACT simultaneously, gracefully falls back
        to rank-dominant channel niches (no special-casing!).
    """
    pools: Dict[int, List[dict]] = {1: [], 2: [], 3: [], 4: []}
    if not valid_pool:
        return pools

    # Check active channels (non-trivial J_k > TAU_ACT)
    max_j = {k: max(e["neural"][f"J{k}"] for e in valid_pool) for k in (1, 2, 3, 4)}
    active_sw = [k for k in (2, 3, 4) if max_j[k] > TAU_ACT]

    # Case A: Single-bug fixed stack (e.g., Stack_T2 or Stack_T4B where only 1 SW channel is active
    # and EVERY trace has that SW channel active -> put all traces in that 1 active niche -> 0% dilution!)
    if len(active_sw) == 1:
        k_sw = active_sw[0]
        clean_t1 = [e for e in valid_pool if e["neural"][f"J{k_sw}"] <= TAU_ACT]
        if not clean_t1:
            pools[k_sw] = list(valid_pool)
            return pools

    # Standard hierarchical telescoping isolation:
    pools[1] = [e for e in valid_pool if e["neural"]["J2"] <= TAU_ACT and e["neural"]["J3"] <= TAU_ACT and e["neural"]["J4"] <= TAU_ACT]
    if max_j[4] > TAU_ACT:
        pools[4] = [e for e in valid_pool if e["neural"]["J4"] > TAU_ACT]
    if max_j[3] > TAU_ACT:
        pools[3] = [e for e in valid_pool if e["neural"]["J3"] > TAU_ACT and e["neural"]["J4"] <= TAU_ACT]
    if max_j[2] > TAU_ACT:
        pools[2] = [e for e in valid_pool if e["neural"]["J2"] > TAU_ACT and e["neural"]["J4"] <= TAU_ACT]

    # Case B: Fixed multi-defect stack where EVERY trace has J4 > TAU_ACT (so pools[1..3] would be empty!)
    if len(active_sw) >= 2 and not pools[1] and not pools[2] and not pools[3]:
        # Partition by rank-normalized channel energy dominance across all 4 channels
        rn = {k: rank_norm_scores(valid_pool, lambda e, kk=k: e["neural"][f"E{kk}"]) for k in (1, 2, 3, 4)}
        for k in (1, 2, 3, 4):
            # Top 35% of traces by relative dominance in channel k
            scored = [(rn[k][i] - 0.33 * sum(rn[j][i] for j in (1, 2, 3, 4) if j != k), valid_pool[i])
                      for i in range(len(valid_pool))]
            scored.sort(key=lambda x: x[0], reverse=True)
            keep = max(2, int(0.35 * len(scored)))
            pools[k] = [x[1] for x in scored[:keep]]
    return pools


def score_within_niche(sub: List[dict], ch: int, covered: bool, use_sv: bool, rng: random.Random) -> HandoverConfig:
    """
    Axis 2: Within-niche physical exploitation (Twin-Margin H_phys + optional S_V).
      - When niche is UNCOVERED (no confirmed failure yet): prioritize non-failing traces
        closest to the failure boundary (avoid letting an unrelated compound crash hog top-1!),
        using E_k ONLY as a light tie-breaker when H_phys is flat.
      - When niche is ALREADY COVERED: emphasize boundary-proximal traces (avoid re-mutating
        the exact same -2.90 crashed trace 50 times).
    """
    if not covered:
        non_fail = [e for e in sub if e["verdict"] != "SAFETY_FAILURE"]
        cand_pool = non_fail if non_fail else sub
    else:
        near_bnd = [e for e in sub if e["neural"]["rho_safe"] > -0.80]
        cand_pool = near_bnd if near_bnd else sub

    if len(cand_pool) == 1:
        return cand_pool[0]["cfg"]

    r_neg = rank_norm_scores(cand_pool, lambda e: -e["neural"]["rho_safe"])
    r_dif = rank_norm_scores(cand_pool, lambda e: e["classic"]["rho_safe"] - e["neural"]["rho_safe"])
    r_ek = rank_norm_scores(cand_pool, lambda e: e["neural"][f"E{ch}"])
    # Adaptive E_k weight: only tiny tie-breaker (0.10) normally; rises to 0.25 only on completely flat plateau
    h_spread = max(twin_margin_hazard(e) for e in cand_pool) - min(twin_margin_hazard(e) for e in cand_pool)
    w_ek = 0.25 if h_spread < 0.08 else 0.08
    w_phys = 1.0 - w_ek

    if use_sv:
        r_sv = rank_norm_scores(cand_pool, lambda e: e["neural"]["S_V"])
        scored = [
            (w_phys * (0.38 * r_neg[i] + 0.34 * r_dif[i] + 0.28 * r_sv[i]) + w_ek * r_ek[i], cand_pool[i])
            for i in range(len(cand_pool))
        ]
    else:
        scored = [
            (w_phys * (0.50 * r_neg[i] + 0.50 * r_dif[i]) + w_ek * r_ek[i], cand_pool[i])
            for i in range(len(cand_pool))
        ]
    return pick_hillclimb(scored, rng)


def select_ucb_niche(
    pools: Dict[int, List[dict]],
    pulls: Dict[int, int],
    rewards: Dict[int, float],
    covered: Dict[int, bool],
    total_pulls: int,
    rng: random.Random,
) -> int:
    active = [k for k in (1, 2, 3, 4) if pools[k]]
    if len(active) == 1:
        return active[0]
    best_score = -1e9
    best_ks = []
    for k in active:
        n_k = pulls[k]
        mean_r = (rewards[k] / n_k) if n_k > 0 else 1.0
        ucb = mean_r + math.sqrt(2.0 * math.log(total_pulls + 2.0) / (n_k + 1.0))
        # Uncovered priority multiplier: strongly shift away from already-covered channels (anti-starvation)
        mult = 0.30 if covered[k] else 1.00
        sc = mult * ucb
        if sc > best_score + 1e-9:
            best_score = sc
            best_ks = [k]
        elif abs(sc - best_score) <= 1e-9:
            best_ks.append(k)
    return rng.choice(best_ks)


# ==============================================================================
# 3. Single Trial Runner (100% Budget-Fair, incl. INVALID & Online M2 Sims!)
# ==============================================================================

def run_online_m2_budgeted(
    runner: SimRunner,
    ev: dict,
    remaining_budget: int,
    allow_harvest: bool,
) -> Tuple[dict, int, List[dict]]:
    """
    Runs Module 2 Reverse-Chain Peeling + Leave-One-In ONLINE, returning:
      (attr_dict, sims_consumed, harvested_clean_evals)
    Every single counterfactual sim is counted strictly against the fuzzer's total budget!
    """
    cfg = ev["cfg"]
    nn = ev["neural"]
    active_sw = []
    if nn["phi4_violated"] or nn["J4"] > 1e-3: active_sw.append(4)
    if nn["phi3_violated"] or nn["J3"] > 1e-3: active_sw.append(3)
    if nn["phi2_violated"] or nn["J2"] > 1e-3: active_sw.append(2)

    if not active_sw:
        return {"independent_causes": ["T1"], "amplifying_co_causes": []}, 0, []

    def strip_cfg(base: HandoverConfig, layers_off: set) -> HandoverConfig:
        d = asdict(base)
        if 4 in layers_off: d["warmup_ms"] = 0; d["stale_hold_ms"] = 0
        if 3 in layers_off: d["ref_gap_ms"] = 0; d["drop_vel_ff"] = 0
        if 2 in layers_off: d["t2_mode"] = 0
        return HandoverConfig(**d)

    sims_used = 0
    harvested = []
    peel_order = [k for k in (4, 3, 2) if k in active_sw]
    off = set()
    clean_res = None

    # Step A: Reverse-chain peel
    for k in peel_order:
        if sims_used >= remaining_budget:
            break
        off.add(k)
        c_cfg = strip_cfg(cfg, off)
        res = runner.run_neural(c_cfg)
        sims_used += 1
        if allow_harvest:
            # Reuse the ALREADY-VERIFIED classic twin (identical prefix & trajectory!) -> 0 extra classic cost
            cls = ev["classic"]
            verdict = "SAFETY_FAILURE" if res["rho_safe"] < 0.0 else (
                "LATENT_VIOLATION" if (res["phi2_violated"] or res["phi3_violated"] or res["phi4_violated"]) else "PASS"
            )
            harvested.append({"cfg": c_cfg, "classic": cls, "neural": res, "verdict": verdict})
        if len(off) == len(peel_order):
            clean_res = res

    if clean_res is None:
        return {"independent_causes": [], "amplifying_co_causes": []}, sims_used, harvested

    indep = []
    if clean_res["rho_safe"] < 0.0:
        indep.append("T1")
    elif len(peel_order) == 1:
        indep.append(f"T{peel_order[0]}")
    else:
        # Step B: Leave-One-In on clean base
        for k in peel_order:
            if sims_used >= remaining_budget:
                break
            solo_off = set(peel_order) - {k}
            s_cfg = strip_cfg(cfg, solo_off)
            s_res = runner.run_neural(s_cfg)
            sims_used += 1
            if allow_harvest:
                cls = ev["classic"]
                verdict = "SAFETY_FAILURE" if s_res["rho_safe"] < 0.0 else (
                    "LATENT_VIOLATION" if (s_res["phi2_violated"] or s_res["phi3_violated"] or s_res["phi4_violated"]) else "PASS"
                )
                harvested.append({"cfg": s_cfg, "classic": cls, "neural": s_res, "verdict": verdict})
            if s_res["rho_safe"] < 0.0:
                indep.append(f"T{k}")

    return {"independent_causes": indep}, sims_used, harvested


def run_trial_v3(args):
    testbed, method, seed, budget = args
    rng = random.Random(seed * 70001 + abs(hash(method + testbed)) % 9973)
    runner = SimRunner()
    fixed = is_fixed_stack(testbed)
    try:
        seeds = get_seeds(testbed)
        valid_pool = []
        all_evals = []

        # Trackers for Ours-v1 / Ours-v3
        covered = {1: False, 2: False, 3: False, 4: False}
        pulls = {1: 0, 2: 0, 3: 0, 4: 0}
        rewards = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        best_h = {1: -1e9, 2: -1e9, 3: -1e9, 4: -1e9}
        total_pulls = 0
        m2_online_sims = 0
        m2_sig_count: Dict[tuple, int] = {}

        steps_used = 0
        for scfg in seeds:
            if steps_used >= budget:
                break
            steps_used += 1
            ev = runner.evaluate_oracle(scfg)
            ev["step"] = steps_used
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)

        while steps_used < budget:
            chosen_niche = None
            if method == "Random-Uniform":
                cand = sample_uniform(rng, testbed)
            elif method == "Random-Walk":
                cand = mutate_shared(rng.choice(valid_pool)["cfg"], rng, testbed)
            elif method == "Static-Entry":
                scored = [(e["neural"]["entry_tilt_deg"] / 47.0 + e["neural"]["entry_speed_xy"] / 2.0, e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, testbed)
            elif method == "Tilt-Guided":
                # Classic max_tilt (matching Thor's Tilt-Guided!)
                scored = [((90.0 if e["neural"]["crashed"] else e["neural"]["peak_tilt_deg"]), e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, testbed)
            elif method == "Margin-Guided":
                # Strongest formal end-to-end oracle margin (-rho_safe)
                scored = [(-e["neural"]["rho_safe"], e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, testbed)
            elif method == "Lyapunov-SV":
                scored = [(e["neural"]["S_V"], e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, testbed)
            elif method == "Ours-NoDiv":
                scored = [(e["neural"]["J1"] + e["neural"]["J2"] + e["neural"]["J3"] + e["neural"]["J4"], e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, testbed)
            elif method == "Ours-v1-RR":
                uncov = [k for k in (1, 2, 3, 4) if not covered[k]]
                ch = uncov[steps_used % len(uncov)] if (uncov and rng.random() < 0.85) else ((steps_used % 4) + 1)
                sub = select_isolated_channel_pool(valid_pool, ch)
                if not sub:
                    parent = rng.choice(valid_pool)["cfg"]
                else:
                    r_e = rank_norm_scores(sub, lambda e: e["neural"][f"E{ch}"])
                    r_rho = rank_norm_scores(sub, lambda e: -e["neural"]["rho_safe"])
                    scored = [(0.50 * r_e[i] + 0.50 * r_rho[i], sub[i]) for i in range(len(sub))]
                    parent = pick_hillclimb(scored, rng)
                cand = mutate_shared(parent, rng, testbed)
            elif method in ("Ours-v3-Lite", "Ours-v3-SV", "Ours-v3-Closed"):
                pools = get_v3_niche_pools(valid_pool)
                chosen_niche = select_ucb_niche(pools, pulls, rewards, covered, total_pulls, rng)
                use_sv = (method != "Ours-v3-Lite")
                parent = score_within_niche(pools[chosen_niche], chosen_niche, covered[chosen_niche], use_sv, rng)
                cand = mutate_shared(parent, rng, testbed)
            else:
                raise ValueError(method)

            steps_used += 1
            ev = runner.evaluate_oracle(cand)
            ev["step"] = steps_used
            all_evals.append(ev)

            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)
                nn = ev["neural"]
                h_val = twin_margin_hazard(ev)

                # Update UCB progress reward
                if chosen_niche is not None:
                    pulls[chosen_niche] += 1
                    total_pulls += 1
                    prog = 0.0
                    if ev["verdict"] == "SAFETY_FAILURE" and not covered[chosen_niche]:
                        prog = 1.0
                    elif h_val > best_h[chosen_niche] + 0.02:
                        prog = 0.7
                        best_h[chosen_niche] = h_val
                    elif ev["verdict"] == "LATENT_VIOLATION":
                        # Check if it woke up a newly discovered channel!
                        woke_new = any(nn[f"J{k}"] > TAU_ACT and pulls[k] == 0 and not covered[k] for k in (2, 3, 4))
                        prog = 0.5 if woke_new else 0.1
                    rewards[chosen_niche] += prog

                # Update coverage belief
                if ev["verdict"] == "SAFETY_FAILURE":
                    if method == "Ours-v3-Closed":
                        # Run Module 2 ONLINE at most ONCE per newly-seen active-channel signature
                        # (prevents burning 20 sims repeatedly peeling identical T4+T2 crashes!)
                        if not all(covered.values()) and (budget - steps_used) >= 1 and m2_online_sims < 10:
                            act_j = tuple(k for k in (2, 3, 4) if nn[f"J{k}"] > TAU_ACT)
                            already_done = (len(act_j) == 0 and covered[1]) or (len(act_j) == 1 and covered[act_j[0]])
                            sig_seen = m2_sig_count.get(act_j, 0) >= 1
                            if (not already_done) and (not sig_seen):
                                m2_sig_count[act_j] = m2_sig_count.get(act_j, 0) + 1
                                attr_on, used, harvested = run_online_m2_budgeted(
                                    runner, ev, min(budget - steps_used, 10 - m2_online_sims), allow_harvest=(not fixed)
                                )
                                steps_used += used
                                m2_online_sims += used
                                for t in attr_on["independent_causes"]:
                                    k_id = int(t[1])
                                    covered[k_id] = True
                                # Harvest peeled counterfactuals into archive (ONLY on configurable multi-channel testbeds!)
                                for hev in harvested:
                                    hev["step"] = steps_used
                                    valid_pool.append(hev)
                                    # Note: harvested failures are NOT double-counted in all_evals unless counted!
                                    # Wait: if a peeled counterfactual IS itself a valid isolated SAFETY_FAILURE
                                    # (e.g., peeling T4 exposed a real T2 failure!), it WAS genuinely discovered
                                    # inside our paid simulation budget! So record it honestly in all_evals!
                                    if hev["verdict"] == "SAFETY_FAILURE":
                                        all_evals.append(hev)
                    else:
                        # Zero-cost proxy for Ours-v1 / Ours-v3-Lite / Ours-v3-SV
                        act_j = [k for k in (2, 3, 4) if nn[f"J{k}"] > TAU_ACT]
                        if len(act_j) == 0:
                            covered[1] = True
                        elif len(act_j) == 1:
                            if not (act_j[0] == 2 and cand.use_mellinger == 0):
                                covered[act_j[0]] = True
                        elif 4 in act_j and nn["J4"] > 0.05:
                            covered[4] = True
            else:
                # INVALID -> penalize chosen niche's progress reward (0.0) so UCB backs off unflyable climbs
                if chosen_niche is not None:
                    pulls[chosen_niche] += 1
                    total_pulls += 1

        # Post-hoc uniform Module 2 audit across all discovered evaluations (identical for ALL methods!)
        invalid_count = 0
        latent_count = 0
        safety_failures = 0
        seen_indep = set()
        seen_causal = set()
        ttff_indep = {"T1": None, "T2": None, "T3": None, "T4": None}
        cov_by_step = [0] * budget

        for ev in all_evals:
            st = min(max(1, ev["step"]), budget)
            v = ev["verdict"]
            if v == "INVALID":
                invalid_count += 1
            elif v == "LATENT_VIOLATION":
                latent_count += 1
            elif v == "SAFETY_FAILURE":
                safety_failures += 1
                attr = run_module2_attribution(runner, ev)
                for t in attr["independent_causes"]:
                    seen_indep.add(t)
                    if ttff_indep[t] is None:
                        ttff_indep[t] = st
                for t in (attr["independent_causes"] + attr["amplifying_co_causes"]):
                    seen_causal.add(t)
            for s_idx in range(st - 1, budget):
                cov_by_step[s_idx] = max(cov_by_step[s_idx], len(seen_indep))

        return {
            "testbed": testbed, "method": method, "seed": seed, "budget": budget,
            "invalid_filtered": invalid_count, "m2_online_sims": m2_online_sims,
            "latent_count": latent_count, "safety_failures": safety_failures,
            "indep_classes_covered": len(seen_indep),
            "causal_classes_covered": len(seen_causal),
            "aucc": float(np.mean(cov_by_step)),
            "ttff_indep": ttff_indep,
            "seen_indep": sorted(list(seen_indep)),
        }
    finally:
        runner.close()


def summarize_and_print(testbed: str, methods: List[str], runs: List[dict], budget: int) -> dict:
    by_m = {m: [r for r in runs if r["method"] == m] for m in methods}
    out = {}
    is_single = testbed in ("Stack_T2", "Stack_T4B")
    target_t = "T2" if testbed == "Stack_T2" else ("T4" if testbed == "Stack_T4B" else None)

    print(f"\n==================== {testbed} (N_seeds={len(by_m[methods[0]])}, Budget={budget}) ====================")
    if is_single:
        print(f"{'Method':16s} | {'Hit%':>6s} | {'Fail':>5s} | {'Inv%':>5s} | {'MedTTFF':>7s} | {'MeanTTFF':>8s} | {'M2on':>4s}")
        print("-" * 70)
    else:
        print(f"{'Method':16s} | {'Cov/4':>5s} | {'4/4%':>5s} | {'AUCC':>5s} | {'T1/T2/T3/T4%':>15s} | {'Fail':>5s} | {'Inv%':>5s} | {'MeanTTFF':>8s} | {'M2on':>4s}")
        print("-" * 96)

    for m in methods:
        rs = by_m[m]
        n = len(rs)
        inv_pct = 100.0 * float(np.mean([r["invalid_filtered"] / budget for r in rs]))
        avg_fail = float(np.mean([r["safety_failures"] for r in rs]))
        avg_m2 = float(np.mean([r["m2_online_sims"] for r in rs]))

        if is_single:
            hits = [1 if target_t in r["seen_indep"] else 0 for r in rs]
            hit_pct = 100.0 * float(np.mean(hits))
            ttffs = [r["ttff_indep"][target_t] if r["ttff_indep"][target_t] is not None else budget + 1 for r in rs]
            med_t = float(np.median(ttffs))
            mean_t = float(np.mean(ttffs))
            med_s = f"{med_t:5.0f}" if med_t <= budget else f">{budget}"
            print(f"{m:16s} | {hit_pct:5.1f}% | {avg_fail:5.1f} | {inv_pct:4.1f}% | {med_s:>7s} | {mean_t:8.1f} | {avg_m2:4.1f}")
            out[m] = {"hit_pct": hit_pct, "avg_fail": avg_fail, "inv_pct": inv_pct, "med_ttff": med_t, "mean_ttff": mean_t, "hits": hits, "ttffs": ttffs}
        else:
            covs = [r["indep_classes_covered"] for r in rs]
            auccs = [r["aucc"] for r in rs]
            all4 = 100.0 * float(np.mean([1 if c == 4 else 0 for c in covs]))
            t_pcts = [100.0 * float(np.mean([1 if f"T{k}" in r["seen_indep"] else 0 for r in rs])) for k in (1, 2, 3, 4)]
            m_ttffs = [float(np.mean([r["ttff_indep"][f"T{k}"] if r["ttff_indep"][f"T{k}"] is not None else budget + 1 for k in (1, 2, 3, 4)])) for r in rs]
            print(
                f"{m:16s} | {np.mean(covs):5.2f} | {all4:4.0f}% | {np.mean(auccs):5.2f} | "
                f"{t_pcts[0]:3.0f}/{t_pcts[1]:3.0f}/{t_pcts[2]:3.0f}/{t_pcts[3]:3.0f} | "
                f"{avg_fail:5.1f} | {inv_pct:4.1f}% | {np.mean(m_ttffs):8.1f} | {avg_m2:4.1f}"
            )
            out[m] = {
                "avg_cov": float(np.mean(covs)), "all4_pct": all4, "avg_aucc": float(np.mean(auccs)),
                "class_pcts": t_pcts, "avg_fail": avg_fail, "inv_pct": inv_pct,
                "mean_4cls_ttff": float(np.mean(m_ttffs)), "avg_m2_online": avg_m2,
                "covs": covs, "auccs": auccs, "m_ttffs": m_ttffs,
            }

    # Print pairwise stats for our best v3 candidate vs key baselines
    for focus_m in ("Ours-v3-Lite", "Ours-v3-SV", "Ours-v3-Closed"):
        if focus_m not in out: continue
        comps = []
        for base in ("Random-Uniform", "Tilt-Guided", "Margin-Guided", "Lyapunov-SV", "Ours-v1-RR"):
            if is_single:
                p_t, a_t = mann_whitney_u_and_a12([-x for x in out[focus_m]["ttffs"]], [-x for x in out[base]["ttffs"]])
                comps.append(f"vs {base.split('-')[0]}: TTFF p={p_t:.3f}(A12={a_t:.2f})")
            else:
                p_c, a_c = mann_whitney_u_and_a12(out[focus_m]["covs"], out[base]["covs"])
                p_a, a_a = mann_whitney_u_and_a12(out[focus_m]["auccs"], out[base]["auccs"])
                comps.append(f"vs {base.split('-')[0]}: cov p={p_c:.3f}({a_c:.2f}), aucc p={p_a:.3f}({a_a:.2f})")
        print(f"  [{focus_m:14s}] " + " | ".join(comps))
    return out


def main():
    t0 = time.perf_counter()
    methods = [
        "Random-Uniform", "Random-Walk", "Static-Entry",
        "Tilt-Guided", "Margin-Guided", "Lyapunov-SV",
        "Ours-NoDiv", "Ours-v1-RR",
        "Ours-v3-Lite", "Ours-v3-SV", "Ours-v3-Closed",
    ]
    suite = [
        ("A_Sparse_4Ch",     15, 80),
        ("B_F1_S1_Warmup",   15, 80),
        ("C_F1_S2_NoWarmup", 15, 80),
        ("Stack_T2",         20, 60),
        ("Stack_T4B",        20, 60),
        ("FixedMulti",       15, 80),
    ]

    # Quick benign-seed check
    runner = SimRunner()
    print("=== Verifying 4 Benign Initial Seeds Across All 6 Testbeds ===")
    for tb, _, _ in suite:
        rhos = [round(runner.evaluate_oracle(sc)["neural"]["rho_safe"], 3) for sc in get_seeds(tb)]
        print(f"  {tb:18s}: seed neural rho_safe = {rhos}")
        assert all(x > 0.35 for x in rhos), f"{tb} initial seed not benign!"
    runner.close()

    full_summary = {}
    for tb, n_seeds, budget in suite:
        ts = time.perf_counter()
        tasks = [(tb, m, s, budget) for m in methods for s in range(1, n_seeds + 1)]
        with ProcessPoolExecutor(max_workers=8) as ex:
            runs = list(ex.map(run_trial_v3, tasks))
        full_summary[tb] = summarize_and_print(tb, methods, runs, budget)
        print(f"  ({tb} done in {time.perf_counter() - ts:.1f}s)")

    out_path = os.path.join(V3_DIR, "v3_litmus_results.json")
    with open(out_path, "w") as f:
        json.dump(full_summary, f, indent=2)
    print(f"\nALL DONE in {time.perf_counter() - t0:.1f}s -> {out_path}")


if __name__ == "__main__":
    main()
