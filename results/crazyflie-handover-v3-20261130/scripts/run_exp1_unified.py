#!/usr/bin/env python3
"""
Experiment 1 (Full 20-Seed Statistical Validation):
Unified 4-Channel Crazyflie 2.1 Handover Fuzzing (Budget = 60, starting from 4 benign seeds)
with Formal Zero-Circularity Oracle (rho_safe + Classic-Keep eps_adm=0.05 + Phi_2/3/4)
and Module 2 Reverse-Chain Counterfactual Peeling + Leave-One-In Attribution.

Compares 10 methods under an IDENTICAL multi-scale greybox mutator & (1+1)-biased optimizer
(plus 1 variant with channel-preserving mutation clearly separated as an ablation):
  1. Random-Uniform      : Pure uniform random sampling across the search space
  2. Random-Walk         : Uniform parent selection from valid pool + shared mutator
  3. Tilt-Guided         : Classic end-to-end safety fuzzing (peak_tilt_deg)
  4. Margin-Guided       : Stronger end-to-end safety fuzzing (-rho_safe = tilt + rel alt drop + crash)
  5. Static-Heuristic    : Pre-switch open-loop state heuristic (entry_tilt + entry_speed)
  6. Lyapunov-SV         : Short-window closed-loop Lyapunov residual S_V (single archive)
  7. J_total-Guided      : Undecomposed total actuation impulse ||A - E||_2 dt (ablation)
  8. Ours-Jk-Pure        : 4-channel isolated J_k/E_k archives ranked purely by E_k (shared mutator)
  9. Ours-Decomp+Margin  : 4-channel isolated J_k archives + (-rho_safe, E_k) + uncovered priority (shared mutator!)
 10. Ours-Decomp+SV      : 4-channel isolated J_k archives + (S_V, -rho_safe) + uncovered priority (shared mutator!)
 11. Ours-Decomp+SV+ChMut: Same as #10 with channel-preserving mutation (ablation showing isolation mutator gain)
"""

import json, math, os, random, sys, time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
from typing import Dict, List, Optional, Tuple
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_fuzz_validation import (
    OUT_DIR, HandoverConfig, SimRunner, EPS_ADM,
    get_initial_seeds, run_module2_attribution,
    mann_whitney_u_and_a12, clamp, rank_norm_scores
)


def sample_uniform_unified(rng: random.Random, regime: str) -> HandoverConfig:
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

    if regime == "C_native_modeA":
        t2_mode = rng.choices([0, 1, 2], weights=[0.50, 0.25, 0.25])[0]
        ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 200))
        drop_vel_ff = 0 if rng.random() < 0.85 else 1
        warmup_ms = 0 if rng.random() < 0.70 else 500
        stale_hold_ms = 0
    elif regime == "D_sparse_realistic":
        # Realistic rare-anomaly operational space (no inflated 30% 500ms warmups)
        t2_mode = rng.choices([0, 1, 2], weights=[0.70, 0.15, 0.15])[0]
        ref_gap_ms = 0 if rng.random() < 0.85 else int(rng.uniform(20, 240))
        drop_vel_ff = 0 if rng.random() < 0.92 else 1
        warmup_ms = 0 if rng.random() < 0.88 else (500 if rng.random() < 0.30 else int(rng.uniform(40, 450)))
        stale_hold_ms = 0 if rng.random() < 0.85 else int(rng.uniform(8, 60))
    else:
        # Regimes A_benign_latent and B_zero_hint_clean
        t2_mode = rng.choices([0, 1, 2], weights=[0.50, 0.25, 0.25])[0]
        ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 260))
        drop_vel_ff = 0 if rng.random() < 0.85 else 1
        warmup_ms = 0 if rng.random() < 0.72 else (500 if rng.random() < 0.25 else int(rng.uniform(40, 500)))
        stale_hold_ms = 0 if rng.random() < 0.68 else int(rng.uniform(8, 60))

    return HandoverConfig(
        traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw,
        use_mellinger=use_mellinger, mass_scale=mass_scale,
        wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
        t2_mode=t2_mode, ref_gap_ms=ref_gap_ms, drop_vel_ff=drop_vel_ff,
        warmup_ms=warmup_ms, stale_hold_ms=stale_hold_ms,
    )


def mutate_shared(parent: HandoverConfig, rng: random.Random, regime: str) -> HandoverConfig:
    """
    Identical multi-scale greybox mutator shared across ALL methods #2..#10.
    """
    r_mode = rng.random()
    if r_mode < 0.12:
        return sample_uniform_unified(rng, regime)

    d = asdict(parent)
    if regime == "C_native_modeA":
        groups = [
            "traj_type", "V", "R", "t_sw", "use_mellinger",
            "wind", "com", "mass_scale",
            "t2_mode", "t3_ref", "t4_warmup",
        ]
    else:
        groups = [
            "traj_type", "V", "R", "t_sw", "use_mellinger",
            "wind", "com", "mass_scale",
            "t2_mode", "t3_ref", "t4_warmup", "t4_hold",
        ]

    if r_mode < 0.55:
        scale = 0.75
        n_mut = rng.choices([1, 2, 3], weights=[0.25, 0.45, 0.30])[0]
    else:
        scale = 1.45
        n_mut = rng.choices([3, 4, 5], weights=[0.40, 0.40, 0.20])[0]

    for g in rng.sample(groups, k=min(n_mut, len(groups))):
        if g == "traj_type":
            d["traj_type"] = rng.choice([0, 1, 2, 3, 4])
        elif g == "V":
            d["V"] = clamp(d["V"] + rng.gauss(0.0, 0.38 * scale), 0.40, 2.00)
        elif g == "R":
            d["R"] = clamp(d["R"] + rng.gauss(0.0, 0.28 * scale), 0.42, 1.50)
        elif g == "t_sw":
            d["t_sw"] = clamp(d["t_sw"] + rng.gauss(0.0, 0.32 * scale), 2.80, 4.60)
        elif g == "use_mellinger":
            d["use_mellinger"] = 1 - d["use_mellinger"]
        elif g == "wind":
            d["wx"] = clamp(d["wx"] + rng.gauss(0.0, 0.75 * scale), -1.50, 2.00)
            d["wy"] = clamp(d["wy"] + rng.gauss(0.0, 0.50 * scale), -1.20, 1.20)
        elif g == "com":
            d["com_x_mm"] = clamp(d["com_x_mm"] + rng.gauss(0.0, 2.4 * scale), -5.50, 5.50)
            d["com_y_mm"] = clamp(d["com_y_mm"] + rng.gauss(0.0, 2.4 * scale), -5.50, 5.50)
        elif g == "mass_scale":
            d["mass_scale"] = clamp(d["mass_scale"] + rng.gauss(0.0, 0.04 * scale), 0.96, 1.10)
        elif g == "t2_mode":
            d["t2_mode"] = rng.choice([0, 1, 2])
        elif g == "t3_ref":
            max_gap = 200 if regime == "C_native_modeA" else 260
            r_act = rng.random()
            if r_act < 0.25:
                d["ref_gap_ms"] = 0
                d["drop_vel_ff"] = 0
            elif r_act < 0.38:
                d["drop_vel_ff"] = 1 - d["drop_vel_ff"]
            else:
                if d["ref_gap_ms"] == 0:
                    d["ref_gap_ms"] = int(rng.uniform(30, max_gap))
                else:
                    d["ref_gap_ms"] = int(clamp(d["ref_gap_ms"] + rng.gauss(0.0, 75.0 * scale), 0, max_gap))
        elif g == "t4_warmup":
            if regime == "C_native_modeA":
                d["warmup_ms"] = 500 if d["warmup_ms"] == 0 else 0
            else:
                r_act = rng.random()
                if r_act < 0.30:
                    d["warmup_ms"] = 0
                elif r_act < 0.50:
                    d["warmup_ms"] = 500
                elif d["warmup_ms"] == 0:
                    d["warmup_ms"] = int(rng.uniform(50, 500))
                else:
                    d["warmup_ms"] = int(clamp(d["warmup_ms"] + rng.gauss(0.0, 140.0 * scale), 0, 500))
        elif g == "t4_hold":
            if regime != "C_native_modeA":
                r_act = rng.random()
                if r_act < 0.30:
                    d["stale_hold_ms"] = 0
                elif d["stale_hold_ms"] == 0:
                    d["stale_hold_ms"] = int(rng.uniform(10, 60))
                else:
                    d["stale_hold_ms"] = int(clamp(d["stale_hold_ms"] + rng.gauss(0.0, 20.0 * scale), 0, 60))
    return HandoverConfig(**d)


def mutate_channel_preserving(parent: HandoverConfig, ch: int, rng: random.Random, regime: str) -> HandoverConfig:
    """
    Channel-preserving multi-scale mutator for ablation #11:
    Keeps non-target software channels j != ch clean (preventing T4 free-fall bleed-over)
    and mutates general flight/env parameters + channel ch's context using the exact same step scales.
    """
    d = asdict(parent)
    if ch != 2: d["t2_mode"] = 0
    if ch != 3: d["ref_gap_ms"] = 0; d["drop_vel_ff"] = 0
    if ch != 4: d["warmup_ms"] = 0; d["stale_hold_ms"] = 0

    mission_groups = ["traj_type", "V", "R", "t_sw", "use_mellinger", "wind", "com", "mass_scale"]
    ch_groups = {
        1: [],
        2: ["t2_mode"],
        3: ["t3_ref"],
        4: ["t4_warmup"] if regime == "C_native_modeA" else ["t4_warmup", "t4_hold"],
    }[ch]

    # Global jump within target channel with 15% probability
    if rng.random() < 0.15:
        u = asdict(sample_uniform_unified(rng, regime))
        if ch != 2: u["t2_mode"] = 0
        if ch != 3: u["ref_gap_ms"] = 0; u["drop_vel_ff"] = 0
        if ch != 4: u["warmup_ms"] = 0; u["stale_hold_ms"] = 0
        if ch == 2 and u["t2_mode"] == 0: u["t2_mode"] = rng.choice([1, 2])
        if ch == 3 and u["ref_gap_ms"] == 0: u["ref_gap_ms"] = int(rng.uniform(40, 200 if regime == "C_native_modeA" else 260))
        if ch == 4 and u["warmup_ms"] == 0 and u["stale_hold_ms"] == 0:
            if regime == "C_native_modeA": u["warmup_ms"] = 500
            elif rng.random() < 0.5: u["warmup_ms"] = int(rng.uniform(80, 500))
            else: u["stale_hold_ms"] = int(rng.uniform(16, 60))
        return HandoverConfig(**u)

    must_activate = (
        (ch == 2 and d["t2_mode"] == 0)
        or (ch == 3 and d["ref_gap_ms"] == 0 and d["drop_vel_ff"] == 0)
        or (ch == 4 and d["warmup_ms"] == 0 and d["stale_hold_ms"] == 0)
    )

    scale = 0.8 if rng.random() < 0.50 else 1.5
    pool = mission_groups + ch_groups
    n_mut = rng.choices([2, 3, 4], weights=[0.30, 0.45, 0.25])[0]
    chosen = rng.sample(pool, k=min(n_mut, len(pool)))
    if must_activate and ch_groups:
        g_act = rng.choice(ch_groups)
        if g_act not in chosen:
            chosen[0] = g_act

    for g in chosen:
        if g == "traj_type": d["traj_type"] = rng.choice([0, 1, 2, 3, 4])
        elif g == "V": d["V"] = clamp(d["V"] + rng.gauss(0.0, 0.40 * scale), 0.40, 2.00)
        elif g == "R": d["R"] = clamp(d["R"] + rng.gauss(0.0, 0.28 * scale), 0.42, 1.50)
        elif g == "t_sw": d["t_sw"] = clamp(d["t_sw"] + rng.gauss(0.0, 0.32 * scale), 2.80, 4.60)
        elif g == "use_mellinger": d["use_mellinger"] = 1 - d["use_mellinger"]
        elif g == "wind":
            d["wx"] = clamp(d["wx"] + rng.gauss(0.0, 0.78 * scale), -1.50, 2.00)
            d["wy"] = clamp(d["wy"] + rng.gauss(0.0, 0.52 * scale), -1.20, 1.20)
        elif g == "com":
            d["com_x_mm"] = clamp(d["com_x_mm"] + rng.gauss(0.0, 2.5 * scale), -5.50, 5.50)
            d["com_y_mm"] = clamp(d["com_y_mm"] + rng.gauss(0.0, 2.5 * scale), -5.50, 5.50)
        elif g == "mass_scale": d["mass_scale"] = clamp(d["mass_scale"] + rng.gauss(0.0, 0.04 * scale), 0.96, 1.10)
        elif g == "t2_mode": d["t2_mode"] = rng.choice([1, 2])
        elif g == "t3_ref":
            max_gap = 200 if regime == "C_native_modeA" else 260
            if d["ref_gap_ms"] == 0: d["ref_gap_ms"] = int(rng.uniform(40, max_gap))
            else: d["ref_gap_ms"] = int(clamp(d["ref_gap_ms"] + rng.gauss(0.0, 80.0 * scale), 20, max_gap))
        elif g == "t4_warmup":
            if regime == "C_native_modeA": d["warmup_ms"] = 500
            else:
                d["warmup_ms"] = 500 if rng.random() < 0.30 else int(clamp(
                    (rng.uniform(60, 500) if d["warmup_ms"] == 0 else d["warmup_ms"] + rng.gauss(0.0, 150.0 * scale)), 20, 500
                ))
        elif g == "t4_hold":
            if regime != "C_native_modeA":
                d["stale_hold_ms"] = int(clamp(
                    (rng.uniform(12, 60) if d["stale_hold_ms"] == 0 else d["stale_hold_ms"] + rng.gauss(0.0, 22.0 * scale)), 8, 60
                ))
    return HandoverConfig(**d)


def pick_hillclimb(scored: List[Tuple[float, dict]], rng: random.Random) -> HandoverConfig:
    scored.sort(key=lambda x: x[0], reverse=True)
    r = rng.random()
    if r < 0.65:
        return scored[0][1]["cfg"]
    elif r < 0.85:
        return rng.choice(scored[:min(3, len(scored))])[1]["cfg"]
    else:
        return rng.choice(scored)[1]["cfg"]


def select_isolated_channel_pool(valid_pool: List[dict], ch: int) -> List[dict]:
    """
    Purely uses actuation decomposition (J1..J4) to partition valid runs into 4 isolated channel archives,
    preventing downstream T4 free-fall from contaminating Q1, Q2, Q3.
    """
    eps_on = 1e-4
    eps_off = 1e-3
    if ch == 1:
        sub = [e for e in valid_pool if (e["neural"]["J2"] + e["neural"]["J3"] + e["neural"]["J4"]) < eps_off]
        return sub if sub else valid_pool
    elif ch == 2:
        sub = [e for e in valid_pool if e["neural"]["J2"] > eps_on and e["neural"]["J4"] < eps_off and e["neural"]["J3"] < eps_off]
        if not sub:
            sub = [e for e in valid_pool if e["neural"]["J2"] > eps_on and e["neural"]["J4"] < eps_off]
        return sub
    elif ch == 3:
        sub = [e for e in valid_pool if e["neural"]["J3"] > eps_on and e["neural"]["J4"] < eps_off and e["neural"]["J2"] < eps_off]
        if not sub:
            sub = [e for e in valid_pool if e["neural"]["J3"] > eps_on and e["neural"]["J4"] < eps_off]
        return sub
    else:
        sub = [e for e in valid_pool if e["neural"]["J4"] > eps_on and e["neural"]["J2"] < eps_off and e["neural"]["J3"] < eps_off]
        if not sub:
            sub = [e for e in valid_pool if e["neural"]["J4"] > eps_on]
        return sub


def run_trial_exp1(args):
    regime, method, seed, budget = args
    rng = random.Random(seed * 30011 + abs(hash(method + regime)) % 9973)
    runner = SimRunner()
    try:
        seed_regime = "A_benign_latent" if regime == "A_benign_latent" else "B_zero_hint_clean"
        seeds = get_initial_seeds(seed_regime)
        valid_pool: List[dict] = []
        all_evals: List[dict] = []
        # Online zero-cost channel coverage proxy (uses ONLY J_k isolation + safety verdict, ZERO extra sims!)
        covered_proxy = {1: False, 2: False, 3: False, 4: False}

        for idx, scfg in enumerate(seeds):
            ev = runner.evaluate_oracle(scfg)
            ev["step"] = idx + 1
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)

        for step in range(len(seeds) + 1, budget + 1):
            if method == "Random-Uniform":
                cand = sample_uniform_unified(rng, regime)
            elif method == "Random-Walk":
                cand = mutate_shared(rng.choice(valid_pool)["cfg"], rng, regime)
            elif method == "Tilt-Guided":
                scored = [((90.0 if e["neural"]["crashed"] else e["neural"]["peak_tilt_deg"]), e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, regime)
            elif method == "Margin-Guided":
                scored = [(-e["neural"]["rho_safe"], e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, regime)
            elif method == "Static-Heuristic":
                scored = [(e["neural"]["entry_tilt_deg"] / 47.0 + e["neural"]["entry_speed_xy"] / 2.0, e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, regime)
            elif method == "Lyapunov-SV":
                scored = [(e["neural"]["S_V"], e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, regime)
            elif method == "J_total-Guided":
                scored = [(e["neural"]["J_total"], e) for e in valid_pool]
                cand = mutate_shared(pick_hillclimb(scored, rng), rng, regime)
            elif method in ("Ours-Jk-Pure", "Ours-Decomp+Margin", "Ours-Decomp+SV", "Ours-Decomp+SV+ChMut"):
                uncov = [k for k in (1, 2, 3, 4) if not covered_proxy[k]]
                if method == "Ours-Jk-Pure":
                    ch = (step % 4) + 1
                elif uncov and rng.random() < 0.90:
                    ch = uncov[step % len(uncov)]
                else:
                    ch = (step % 4) + 1

                sub = select_isolated_channel_pool(valid_pool, ch)
                if not sub:
                    parent = rng.choice(valid_pool)["cfg"]
                elif method == "Ours-Jk-Pure":
                    ek = f"E{ch}"
                    scored = [(e["neural"][ek], e) for e in sub]
                    parent = pick_hillclimb(scored, rng)
                elif method == "Ours-Decomp+Margin":
                    ek = f"E{ch}"
                    r_e = rank_norm_scores(sub, lambda e: e["neural"][ek])
                    r_rho = rank_norm_scores(sub, lambda e: -e["neural"]["rho_safe"])
                    # Prefer near-failure / severe non-failed or diverse candidates within isolated channel ch
                    scored = [(0.35 * r_e[i] + 0.65 * r_rho[i], sub[i]) for i in range(len(sub))]
                    parent = pick_hillclimb(scored, rng)
                else:
                    # Ours-Decomp+SV & Ours-Decomp+SV+ChMut:
                    # Exact telescoping J_k partitions isolated channel archives Q1..Q4,
                    # while closed-loop energy S_V + safety margin -rho_safe + E_k guide escalation inside Qk!
                    ek = f"E{ch}"
                    r_e = rank_norm_scores(sub, lambda e: e["neural"][ek])
                    r_sv = rank_norm_scores(sub, lambda e: e["neural"]["S_V"])
                    r_rho = rank_norm_scores(sub, lambda e: -e["neural"]["rho_safe"])
                    scored = [(0.25 * r_e[i] + 0.40 * r_sv[i] + 0.35 * r_rho[i], sub[i]) for i in range(len(sub))]
                    parent = pick_hillclimb(scored, rng)

                if method == "Ours-Decomp+SV+ChMut":
                    cand = mutate_channel_preserving(parent, ch, rng, regime)
                else:
                    cand = mutate_shared(parent, rng, regime)
            else:
                raise ValueError(method)

            ev = runner.evaluate_oracle(cand)
            ev["step"] = step
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)
                if ev["verdict"] == "SAFETY_FAILURE":
                    nn = ev["neural"]
                    active_j = [k for k in (2, 3, 4) if nn[f"J{k}"] > 1e-3]
                    if len(active_j) == 0:
                        covered_proxy[1] = True
                    elif len(active_j) == 1:
                        k_only = active_j[0]
                        # For T2 on PID, be conservative: only mark T2 covered if E1 is not huge T1-dominated
                        if k_only == 2 and cand.use_mellinger == 0:
                            pass
                        else:
                            covered_proxy[k_only] = True
                    elif 4 in active_j and nn["J4"] > 0.05:
                        covered_proxy[4] = True

        # Post-hoc Module 2 Reverse-Chain Counterfactual Attribution on EVERY SAFETY_FAILURE
        invalid_count = 0
        pass_count = 0
        latent_count = 0
        latent_types = {2: 0, 3: 0, 4: 0}
        safety_failures = 0
        indep_counts = {"T1": 0, "T2": 0, "T3": 0, "T4": 0}
        causal_counts = {"T1": 0, "T2": 0, "T3": 0, "T4": 0}
        ttff_any = None
        ttff_indep = {"T1": None, "T2": None, "T3": None, "T4": None}
        cov_curve_indep = []
        seen_indep, seen_causal = set(), set()
        masking_cases, synergistic_cases, non_causal_count = 0, 0, 0
        m2_sims = []
        max_tel_err = 0.0

        for ev in all_evals:
            v = ev["verdict"]
            if v == "INVALID":
                invalid_count += 1
            else:
                nn = ev["neural"]
                max_tel_err = max(max_tel_err, nn["max_telescoping_err"])
                if v == "PASS":
                    pass_count += 1
                elif v == "LATENT_VIOLATION":
                    latent_count += 1
                    if nn["phi2_violated"]: latent_types[2] += 1
                    if nn["phi3_violated"]: latent_types[3] += 1
                    if nn["phi4_violated"]: latent_types[4] += 1
                elif v == "SAFETY_FAILURE":
                    safety_failures += 1
                    if ttff_any is None:
                        ttff_any = ev["step"]
                    attr = run_module2_attribution(runner, ev)
                    m2_sims.append(attr["extra_sims"])
                    if attr["masking_observed"]: masking_cases += 1
                    if attr["synergistic_compound"]: synergistic_cases += 1
                    non_causal_count += len(attr["non_causal_violations"])
                    for t in attr["independent_causes"]:
                        indep_counts[t] += 1
                        seen_indep.add(t)
                        if ttff_indep[t] is None:
                            ttff_indep[t] = ev["step"]
                    for t in (attr["independent_causes"] + attr["amplifying_co_causes"]):
                        causal_counts[t] += 1
                        seen_causal.add(t)
            cov_curve_indep.append(len(seen_indep))

        # Area Under Coverage Curve (AUCC, normalized in [0, 4]) captures BOTH coverage AND speed!
        aucc = float(np.mean(cov_curve_indep))

        return {
            "regime": regime, "method": method, "seed": seed, "budget": budget,
            "invalid_filtered": invalid_count, "valid_evals": budget - invalid_count,
            "pass_count": pass_count, "latent_count": latent_count,
            "latent_types_covered": sum(1 for k in (2, 3, 4) if latent_types[k] > 0),
            "safety_failures": safety_failures,
            "indep_classes_covered": len(seen_indep),
            "causal_classes_covered": len(seen_causal),
            "aucc": aucc,
            "indep_counts": indep_counts,
            "causal_counts": causal_counts,
            "ttff_any": ttff_any,
            "ttff_indep": ttff_indep,
            "cov_curve_indep": cov_curve_indep,
            "masking_cases": masking_cases,
            "synergistic_cases": synergistic_cases,
            "non_causal_count": non_causal_count,
            "m2_avg_sims": float(np.mean(m2_sims)) if m2_sims else 0.0,
            "max_tel_err": max_tel_err,
        }
    finally:
        runner.close()


if __name__ == "__main__":
    n_seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 20
    budget = int(sys.argv[2]) if len(sys.argv) > 2 else 60
    regimes = sys.argv[3].split(",") if len(sys.argv) > 3 else [
        "A_benign_latent",
        "B_zero_hint_clean",
        "C_native_modeA",
        "D_sparse_realistic",
    ]
    methods = [
        "Random-Uniform", "Random-Walk", "Tilt-Guided", "Margin-Guided",
        "Static-Heuristic", "Lyapunov-SV", "J_total-Guided",
        "Ours-Jk-Pure", "Ours-Decomp+Margin", "Ours-Decomp+SV", "Ours-Decomp+SV+ChMut"
    ]

    all_out = {"n_seeds": n_seeds, "budget": budget, "methods": methods, "regimes": {}}
    t_all = time.perf_counter()

    for reg in regimes:
        t0 = time.perf_counter()
        tasks = [(reg, m, s, budget) for m in methods for s in range(1, n_seeds + 1)]
        with ProcessPoolExecutor(max_workers=8) as ex:
            results = list(ex.map(run_trial_exp1, tasks))
        all_out["regimes"][reg] = results

        print(f"\n{'='*130}")
        print(f"EXP 1 UNIFIED | REGIME: {reg} (Budget={budget} incl. INVALID, Seeds={n_seeds}, {time.perf_counter()-t0:.1f}s)")
        print(f"{'='*130}")
        hdr = (
            f"{'Method':21s} | {'Val':>4s} {'Inv':>4s} | {'Fail':>5s} | "
            f"{'IndepCov':>8s} {'4/4%':>5s} {'AUCC':>5s} | {'T1%':>4s} {'T2%':>4s} {'T3%':>4s} {'T4%':>4s} | "
            f"{'CausCov':>7s} | {'Lat':>4s} | {'TTFF(1/2/3/4)':>14s}"
        )
        print(hdr); print("-" * len(hdr))
        by_m = {m: [r for r in results if r["method"] == m] for m in methods}
        for m in methods:
            rs = by_m[m]
            ic = np.mean([r["indep_classes_covered"] for r in rs])
            all4 = 100.0 * np.mean([1 if r["indep_classes_covered"] == 4 else 0 for r in rs])
            aucc = np.mean([r["aucc"] for r in rs])
            tr = [100.0 * np.mean([1 if r["indep_counts"][f"T{k}"] > 0 else 0 for r in rs]) for k in (1,2,3,4)]
            cc = np.mean([r["causal_classes_covered"] for r in rs])
            med = []
            for k in (1,2,3,4):
                vals = [r["ttff_indep"][f"T{k}"] for r in rs if r["ttff_indep"][f"T{k}"] is not None]
                med.append(f"{int(np.median(vals)):2d}" if len(vals) >= n_seeds // 2 else "--")
            print(
                f"{m:21s} | {np.mean([r['valid_evals'] for r in rs]):4.1f} {np.mean([r['invalid_filtered'] for r in rs]):4.1f} | "
                f"{np.mean([r['safety_failures'] for r in rs]):5.1f} | {ic:5.2f}/4  {all4:4.0f}% {aucc:5.2f} | "
                f"{tr[0]:3.0f}% {tr[1]:3.0f}% {tr[2]:3.0f}% {tr[3]:3.0f}% | {cc:4.2f}/4  | {np.mean([r['latent_count'] for r in rs]):4.1f} | {'/'.join(med):>14s}"
            )

        for ours in ["Ours-Decomp+SV", "Ours-Decomp+SV+ChMut"]:
            x_cov = [r["indep_classes_covered"] for r in by_m[ours]]
            x_aucc = [r["aucc"] for r in by_m[ours]]
            print(f"\n  [Stats: {ours} vs Baselines (IndepCov & AUCC)]")
            for b in ["Random-Uniform", "Random-Walk", "Tilt-Guided", "Margin-Guided", "Lyapunov-SV", "J_total-Guided", "Ours-Jk-Pure"]:
                y_cov = [r["indep_classes_covered"] for r in by_m[b]]
                y_aucc = [r["aucc"] for r in by_m[b]]
                pc, a12c = mann_whitney_u_and_a12(x_cov, y_cov)
                pa, a12a = mann_whitney_u_and_a12(x_aucc, y_aucc)
                sc = "***" if pc < 0.001 else ("**" if pc < 0.01 else ("*" if pc < 0.05 else "ns"))
                sa = "***" if pa < 0.001 else ("**" if pa < 0.01 else ("*" if pa < 0.05 else "ns"))
                print(f"    vs {b:16s}: Cov {np.mean(x_cov):.2f} vs {np.mean(y_cov):.2f} (p={pc:.3g} {sc:3s}, A12={a12c:.2f}) | AUCC {np.mean(x_aucc):.2f} vs {np.mean(y_aucc):.2f} (p={pa:.3g} {sa:3s}, A12={a12a:.2f})")

    out_path = os.path.join(OUT_DIR, f"exp1_unified_b{budget}_s{n_seeds}.json")
    with open(out_path, "w") as f:
        json.dump(all_out, f, indent=2)
    print(f"\nSaved Exp 1 to {out_path} (total elapsed: {time.perf_counter()-t_all:.1f}s)")
