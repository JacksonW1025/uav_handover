#!/usr/bin/env python3
"""
Faithful In-Domain Adaptation of SaFUZZ (Chambers et al., ICSE 2026) on the
Exact Crazyflie v3 Litmus Suite (6 Testbeds, identical seeds, budgets, Oracle,
and post-hoc Module-2 audit as v3_litmus_results.json).

Adaptation Rationale (strictly grounded in SaFUZZ ICSE 2026 §3-§4):
  1. Phase 1 / Round 1 (Stratified FSpec Combinatorial Exploration, ~65% budget):
     - Systematically stratifies discrete mission contexts (traj_type x classic controller),
       three handover timing bands (Short / Medium / Long t_sw), and discrete
       environmental disturbance tiers (none / low / medium / high wind, mass, CoM),
       matching SaFUZZ Table 3 FSpec grid without continuous closed-loop physical
       margin (-rho_safe, Delta_rho_twin, S_V) or actuation decomposition (J_k).
     - On configurable multi-channel testbeds (A/B/C), uses the exact same fault-prior
       rates as sample_uniform() so there is zero unfair privilege or handicap.
     - On zero-injection fixed stacks (Stack_T2, Stack_T4B, FixedMulti), all firmware
       fault flags remain strictly locked identically to every other arm.
  2. Phase 2 / Round 2 (Failure-Cluster Focused Timing/Context Fuzzing, ~35% budget):
     - Once SAFETY_FAILURE cases exist, selects representative failures via feature-space
       dispersion (alternating centroid-nearest and farthest failure in normalized
       config space, mirroring SaFUZZ Step 6-7 K-means representative selection) and
       performs focused local perturbations around their timing & environmental settings.
     - If no failure has been discovered yet, continues stratified FSpec exploration.

Outputs exclusively to output/crazyflie-jk-fuzz-20261129/v3_litmus/safuzz_style_results.json.
"""

import json
import math
import os
import random
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from typing import Dict, List, Tuple
import numpy as np

sys.path.insert(0, ".")
sys.path.insert(0, ".")

from run_fuzz_validation import (
    HandoverConfig,
    SimRunner,
    clamp,
    mann_whitney_u_and_a12,
    run_module2_attribution,
)
from run_v3_litmus import (
    V3_DIR,
    get_seeds,
    is_fixed_stack,
    mutate_shared,
)

# Normalized feature vector for SaFUZZ Step 6 failure representative selection
def cfg_feature_vec(cfg: HandoverConfig) -> np.ndarray:
    return np.array([
        cfg.traj_type / 4.0,
        (cfg.V - 0.40) / 1.60,
        (cfg.R - 0.42) / 1.08,
        (cfg.t_sw - 2.60) / 2.00,
        float(cfg.use_mellinger),
        (cfg.mass_scale - 0.96) / 0.14,
        (cfg.wx + 1.50) / 3.50,
        (cfg.wy + 1.20) / 2.40,
        (cfg.com_x_mm + 5.50) / 11.0,
        (cfg.com_y_mm + 5.50) / 11.0,
        cfg.t2_mode / 2.0,
        cfg.ref_gap_ms / 260.0,
        float(cfg.drop_vel_ff),
        cfg.warmup_ms / 500.0,
        cfg.stale_hold_ms / 60.0,
    ], dtype=float)


def sample_safuzz_stratified(rng: random.Random, testbed: str, stratum_idx: int) -> HandoverConfig:
    """
    Strictly faithful SaFUZZ (ICSE 2026 Table 3) FSpec stratification:
      - Flightplan / mission state: traj_type in {0..4} (stratified)
      - Switch timing interval: Short / Medium / Long t_sw (3 strata, Table 1)
      - Wind disturbance tier: none / low / medium / high (4 strata, Table 3)
      - Non-FSpec continuous physical parameters (V, R, mass_scale, com_x, com_y)
        and configurable fault priors follow the EXACT unbiased testbed prior from
        sample_uniform() — zero artificial multi-variable corner correlation!
    """
    traj_type = stratum_idx % 5
    timing_band = (stratum_idx // 5) % 3
    wind_tier = (stratum_idx // 15) % 4  # 0=none, 1=low, 2=med, 3=high (Table 3)

    t_min = 2.60 if testbed in ("Stack_T2", "Stack_T4B") else 2.80
    t_max = 4.60
    band_w = (t_max - t_min) / 3.0
    t_sw = rng.uniform(t_min + timing_band * band_w, t_min + (timing_band + 1) * band_w)

    v_max = 1.95 if testbed == "FixedMulti" else 2.00
    if testbed == "A_Sparse_4Ch":
        V = clamp(0.40 + 1.60 * (rng.random() ** 1.6), 0.40, 2.00)
        com_x = clamp(rng.gauss(0.0, 2.0), -5.50, 5.50)
        com_y = clamp(rng.gauss(0.0, 2.0), -5.50, 5.50)
    else:
        V = rng.uniform(0.40, v_max)
        com_x = rng.uniform(-5.50, 5.50)
        com_y = rng.uniform(-5.50, 5.50)
    R = rng.uniform(0.42, 1.50)
    mass_scale = rng.uniform(0.96, 1.10)

    # Discrete Wind disturbance tier (SaFUZZ Table 3: none | low / medium / high)
    if wind_tier == 0:
        wx, wy = 0.0, 0.0
    elif wind_tier == 1:
        wx = rng.uniform(-0.55, 0.70)
        wy = rng.uniform(-0.45, 0.45)
    elif wind_tier == 2:
        wx = rng.choice([-1, 1]) * rng.uniform(0.55, 1.30)
        wy = rng.uniform(-0.85, 0.85)
    else:
        wx = rng.uniform(1.10, 2.00) if rng.random() < 0.60 else rng.uniform(-1.50, -0.95)
        wy = rng.uniform(-1.20, 1.20)

    wx = clamp(wx, -1.50, 2.00)
    wy = clamp(wy, -1.20, 1.20)

    if testbed == "Stack_T2":
        return HandoverConfig(
            traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw, use_mellinger=1,
            mass_scale=mass_scale, wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
            t2_mode=2, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=0,
        )
    if testbed == "Stack_T4B":
        return HandoverConfig(
            traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw, use_mellinger=1,
            mass_scale=mass_scale, wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
            t2_mode=0, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=48,
        )
    if testbed == "FixedMulti":
        use_mellinger = (stratum_idx // 3) % 2
        return HandoverConfig(
            traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw, use_mellinger=use_mellinger,
            mass_scale=mass_scale, wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
            t2_mode=2, ref_gap_ms=150, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=44,
        )

    use_mellinger = (stratum_idx // 3) % 2
    if testbed == "A_Sparse_4Ch":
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
        traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw, use_mellinger=use_mellinger,
        mass_scale=mass_scale, wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
        t2_mode=t2_mode, ref_gap_ms=ref_gap_ms, drop_vel_ff=drop_vel_ff,
        warmup_ms=warmup_ms, stale_hold_ms=stale_hold_ms,
    )


def select_safuzz_failure_rep(failures: List[dict], step: int, rng: random.Random) -> HandoverConfig:
    """
    Mirrors SaFUZZ Step 6-7 representative failure selection (alternating closest-to-centroid
    and farthest-from-centroid in feature space) without using any physical margin or J_k.
    """
    if len(failures) == 1:
        return failures[0]["cfg"]
    vecs = np.stack([cfg_feature_vec(f["cfg"]) for f in failures], axis=0)
    centroid = np.mean(vecs, axis=0)
    dists = np.linalg.norm(vecs - centroid, axis=1)
    mode = step % 3
    if mode == 0:
        idx = int(np.argmin(dists))
    elif mode == 1:
        idx = int(np.argmax(dists))
    else:
        idx = rng.randrange(len(failures))
    return failures[idx]["cfg"]


def run_trial_safuzz(args):
    testbed, seed, budget = args
    rng = random.Random(seed * 70001 + abs(hash("SaFUZZ-Style" + testbed)) % 9973)
    runner = SimRunner()
    try:
        seeds = get_seeds(testbed)
        all_evals = []
        fail_pool = []
        steps_used = 0

        for scfg in seeds:
            if steps_used >= budget:
                break
            steps_used += 1
            ev = runner.evaluate_oracle(scfg)
            ev["step"] = steps_used
            all_evals.append(ev)
            if ev["verdict"] == "SAFETY_FAILURE":
                fail_pool.append(ev)

        round1_limit = int(round(budget * 0.65))
        # Permuted FSpec stratum indices for unbiased combinatorial traversal
        stratum_order = list(range(budget * 2))
        rng.shuffle(stratum_order)
        stratum_ptr = 0

        while steps_used < budget:
            if steps_used < round1_limit or not fail_pool:
                # Round 1 (FSpec Stratified Mode-Timing & Env Grid)
                s_idx = stratum_order[stratum_ptr % len(stratum_order)]
                stratum_ptr += 1
                cand = sample_safuzz_stratified(rng, testbed, s_idx)
            else:
                # Round 2 (Focused Timing/Context Fuzzing around Failed Representatives)
                rep = select_safuzz_failure_rep(fail_pool, steps_used, rng)
                cand = mutate_shared(rep, rng, testbed)

            steps_used += 1
            ev = runner.evaluate_oracle(cand)
            ev["step"] = steps_used
            all_evals.append(ev)
            if ev["verdict"] == "SAFETY_FAILURE":
                fail_pool.append(ev)

        # Identical post-hoc Module 2 audit as run_v3_litmus.py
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
            "testbed": testbed,
            "method": "SaFUZZ-Style",
            "seed": seed,
            "budget": budget,
            "invalid_filtered": invalid_count,
            "latent_count": latent_count,
            "safety_failures": safety_failures,
            "indep_classes_covered": len(seen_indep),
            "causal_classes_covered": len(seen_causal),
            "aucc": float(np.mean(cov_by_step)),
            "ttff_indep": ttff_indep,
            "seen_indep": sorted(list(seen_indep)),
        }
    finally:
        runner.close()


def main():
    t0 = time.perf_counter()
    v3_path = os.path.join(V3_DIR, "v3_litmus_results.json")
    v3_ref = json.load(open(v3_path))

    suite = [
        ("A_Sparse_4Ch",     15, 80),
        ("B_F1_S1_Warmup",   15, 80),
        ("C_F1_S2_NoWarmup", 15, 80),
        ("Stack_T2",         20, 60),
        ("Stack_T4B",        20, 60),
        ("FixedMulti",       15, 80),
    ]

    results = {}
    for tb, n_seeds, budget in suite:
        ts = time.perf_counter()
        tasks = [(tb, s, budget) for s in range(1, n_seeds + 1)]
        with ProcessPoolExecutor(max_workers=8) as ex:
            rs = list(ex.map(run_trial_safuzz, tasks))

        is_single = tb in ("Stack_T2", "Stack_T4B")
        target_t = "T2" if tb == "Stack_T2" else ("T4" if tb == "Stack_T4B" else None)
        inv_pct = 100.0 * float(np.mean([r["invalid_filtered"] / budget for r in rs]))
        avg_fail = float(np.mean([r["safety_failures"] for r in rs]))
        ours = v3_ref[tb]["Ours-v3-SV"]

        if is_single:
            hits = [1 if target_t in r["seen_indep"] else 0 for r in rs]
            hit_pct = 100.0 * float(np.mean(hits))
            ttffs = [r["ttff_indep"][target_t] if r["ttff_indep"][target_t] is not None else budget + 1 for r in rs]
            med_t = float(np.median(ttffs))
            mean_t = float(np.mean(ttffs))
            p_t, a_t = mann_whitney_u_and_a12([-x for x in ours["ttffs"]], [-x for x in ttffs])
            results[tb] = {
                "hit_pct": hit_pct,
                "avg_fail": avg_fail,
                "inv_pct": inv_pct,
                "med_ttff": med_t,
                "mean_ttff": mean_t,
                "hits": hits,
                "ttffs": ttffs,
                "vs_ours_ttff_p": p_t,
                "vs_ours_ttff_a12": a_t,
            }
            print(
                f"[{tb:16s}] SaFUZZ-Style: Hit={hit_pct:5.1f}% (Ours={ours['hit_pct']:5.1f}%) "
                f"| MedTTFF={med_t:4.1f} (Ours={ours['med_ttff']:4.1f}) "
                f"| Fail={avg_fail:4.1f} | Inv={inv_pct:4.1f}% (Ours={ours['inv_pct']:4.1f}%) "
                f"| Ours>SaFUZZ TTFF p={p_t:.4f}, A12={a_t:.2f} ({time.perf_counter()-ts:.1f}s)"
            )
        else:
            covs = [r["indep_classes_covered"] for r in rs]
            auccs = [r["aucc"] for r in rs]
            all4 = 100.0 * float(np.mean([1 if c == 4 else 0 for c in covs]))
            t_pcts = [100.0 * float(np.mean([1 if f"T{k}" in r["seen_indep"] else 0 for r in rs])) for k in (1, 2, 3, 4)]
            m_ttffs = [float(np.mean([r["ttff_indep"][f"T{k}"] if r["ttff_indep"][f"T{k}"] is not None else budget + 1 for k in (1, 2, 3, 4)])) for r in rs]
            p_c, a_c = mann_whitney_u_and_a12(ours["covs"], covs)
            p_a, a_a = mann_whitney_u_and_a12(ours["auccs"], auccs)
            results[tb] = {
                "avg_cov": float(np.mean(covs)),
                "all4_pct": all4,
                "avg_aucc": float(np.mean(auccs)),
                "class_pcts": t_pcts,
                "avg_fail": avg_fail,
                "inv_pct": inv_pct,
                "mean_4cls_ttff": float(np.mean(m_ttffs)),
                "covs": covs,
                "auccs": auccs,
                "m_ttffs": m_ttffs,
                "vs_ours_cov_p": p_c,
                "vs_ours_cov_a12": a_c,
                "vs_ours_aucc_p": p_a,
                "vs_ours_aucc_a12": a_a,
            }
            print(
                f"[{tb:16s}] SaFUZZ-Style: Cov={np.mean(covs):.2f}/4 (Ours={ours['avg_cov']:.2f}) "
                f"| 4/4={all4:4.1f}% (Ours={ours['all4_pct']:4.1f}%) "
                f"| AUCC={np.mean(auccs):.2f} (Ours={ours['avg_aucc']:.2f}) "
                f"| T1-4={[round(x) for x in t_pcts]} (Ours={[round(x) for x in ours['class_pcts']]}) "
                f"| Inv={inv_pct:4.1f}% (Ours={ours['inv_pct']:4.1f}%) "
                f"| p_cov={p_c:.3f}(A12={a_c:.2f}) p_aucc={p_a:.3f}(A12={a_a:.2f}) ({time.perf_counter()-ts:.1f}s)"
            )

    out_path = os.path.join(V3_DIR, "safuzz_style_results.json")
    with open(out_path, "w") as f:
        json.dump(results, f, indent=2)
    print(f"\nDONE in {time.perf_counter() - t0:.1f}s -> {out_path}")


if __name__ == "__main__":
    main()
