#!/usr/bin/env python3
"""
Follow-up Experiment F1 (Branch C Rigorous 10-Seed x 120-Budget Matrix):
Setting 1 (S1_native_warmup): Upstream default motor_warmup=1 (500ms) reachable -> tests T4-A starvation & multi-layer masking.
Setting 2 (S2_no_warmup)    : Warmup disabled (warmup_ms=0 ALWAYS) -> tests safe-zone flat-plateau breakout (T4 is ONLY subtle stale_hold 0..60ms!).

7 Arms (strictly identical formal zero-circularity Oracle: rho_safe + Classic-Keep eps_adm=0.05 + Phi_2/3/4):
  1. Random-Uniform    : Global uniform sampling across the search space
  2. Random-Walk       : Uniform parent selection from valid pool + shared multi-scale mutator
  3. Static-Entry      : Open-loop pre-switch heuristic (entry_tilt/47 + entry_speed/2) + shared mutator
  4. Tilt-Guided       : End-to-end safety margin (-rho_safe: tilt + rel alt drop + crash) + shared mutator
  5. Lyapunov-SV       : Short-window closed-loop energy growth S_V + shared mutator
  6. Ours-NoDiversity  : Scalar sum (J1 + J2 + J3 + J4) without 4-channel pools (ablation) + shared mutator
  7. Ours-4Ch-Jk       : 4-channel isolated J_k/E_k archives + shared mutator (zero circularity)

Also runs a 250-flight clean-T1 Spearman correlation audit across integration windows T_ho in {250, 500, 1000, 2400} ms.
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

FOLLOWUP_DIR = OUT_DIR
DATA_DIR = os.path.join(FOLLOWUP_DIR, "data")
os.makedirs(DATA_DIR, exist_ok=True)


def get_seeds_setting(setting: str) -> List[HandoverConfig]:
    """4 completely benign, non-crashing initial seeds (rho_safe > +0.60, Classic >= 0.85)."""
    if setting == "S1_native_warmup":
        # 4 gentle flights; S0 clean PID, S1 benign Mellinger rlt.orig, S2 benign 30ms gap, S3 benign 12ms hold
        return [
            HandoverConfig(traj_type=2, V=0.65, R=1.20, t_sw=3.65, use_mellinger=0),
            HandoverConfig(traj_type=0, V=0.65, R=1.10, t_sw=3.80, use_mellinger=1, t2_mode=2),
            HandoverConfig(traj_type=0, V=0.60, R=1.10, t_sw=3.60, use_mellinger=1, ref_gap_ms=30),
            HandoverConfig(traj_type=3, V=0.65, R=1.20, t_sw=3.56, use_mellinger=1, stale_hold_ms=12),
        ]
    else:  # S2_no_warmup (warmup_ms=0 strictly locked!)
        return [
            HandoverConfig(traj_type=2, V=0.65, R=1.20, t_sw=3.65, use_mellinger=0),
            HandoverConfig(traj_type=0, V=0.65, R=1.10, t_sw=3.80, use_mellinger=1, t2_mode=2),
            HandoverConfig(traj_type=0, V=0.60, R=1.10, t_sw=3.60, use_mellinger=1, ref_gap_ms=30),
            HandoverConfig(traj_type=3, V=0.65, R=1.20, t_sw=3.56, use_mellinger=1, stale_hold_ms=12),
        ]


def sample_uniform_setting(rng: random.Random, setting: str) -> HandoverConfig:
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

    t2_mode = rng.choices([0, 1, 2], weights=[0.50, 0.25, 0.25])[0]
    ref_gap_ms = 0 if rng.random() < 0.65 else int(rng.uniform(20, 260))
    drop_vel_ff = 0 if rng.random() < 0.85 else 1
    if setting == "S1_native_warmup":
        # Upstream default motor_warmup=1 (500ms) active with 35% probability (or partial warmup), plus subtle stale_hold
        warmup_ms = 0 if rng.random() < 0.65 else (500 if rng.random() < 0.65 else int(rng.uniform(80, 500)))
        stale_hold_ms = 0 if rng.random() < 0.72 else int(rng.uniform(8, 60))
    else:
        # S2_no_warmup: 500ms warmup STRICTLY OFF; T4 is purely subtle downstream differential hold 0..60ms
        warmup_ms = 0
        stale_hold_ms = 0 if rng.random() < 0.60 else int(rng.uniform(8, 60))

    return HandoverConfig(
        traj_type=traj_type, V=V, R=R, z0=2.0, t_sw=t_sw,
        use_mellinger=use_mellinger, mass_scale=mass_scale,
        wx=wx, wy=wy, com_x_mm=com_x, com_y_mm=com_y,
        t2_mode=t2_mode, ref_gap_ms=ref_gap_ms, drop_vel_ff=drop_vel_ff,
        warmup_ms=warmup_ms, stale_hold_ms=stale_hold_ms,
    )


def mutate_setting(parent: HandoverConfig, rng: random.Random, setting: str) -> HandoverConfig:
    r_mode = rng.random()
    if r_mode < 0.12:
        return sample_uniform_setting(rng, setting)

    d = asdict(parent)
    if setting == "S1_native_warmup":
        groups = ["traj_type", "V", "R", "t_sw", "use_mellinger", "wind", "com", "mass_scale",
                  "t2_mode", "t3_ref", "t4_warmup", "t4_hold"]
    else:
        groups = ["traj_type", "V", "R", "t_sw", "use_mellinger", "wind", "com", "mass_scale",
                  "t2_mode", "t3_ref", "t4_hold"]

    if r_mode < 0.55:
        scale = 0.75
        n_mut = rng.choices([1, 2, 3], weights=[0.25, 0.45, 0.30])[0]
    else:
        scale = 1.45
        n_mut = rng.choices([3, 4, 5], weights=[0.40, 0.40, 0.20])[0]

    for g in rng.sample(groups, k=min(n_mut, len(groups))):
        if g == "traj_type": d["traj_type"] = rng.choice([0, 1, 2, 3, 4])
        elif g == "V": d["V"] = clamp(d["V"] + rng.gauss(0.0, 0.38 * scale), 0.40, 2.00)
        elif g == "R": d["R"] = clamp(d["R"] + rng.gauss(0.0, 0.28 * scale), 0.42, 1.50)
        elif g == "t_sw": d["t_sw"] = clamp(d["t_sw"] + rng.gauss(0.0, 0.32 * scale), 2.80, 4.60)
        elif g == "use_mellinger": d["use_mellinger"] = 1 - d["use_mellinger"]
        elif g == "wind":
            d["wx"] = clamp(d["wx"] + rng.gauss(0.0, 0.75 * scale), -1.50, 2.00)
            d["wy"] = clamp(d["wy"] + rng.gauss(0.0, 0.50 * scale), -1.20, 1.20)
        elif g == "com":
            d["com_x_mm"] = clamp(d["com_x_mm"] + rng.gauss(0.0, 2.4 * scale), -5.50, 5.50)
            d["com_y_mm"] = clamp(d["com_y_mm"] + rng.gauss(0.0, 2.4 * scale), -5.50, 5.50)
        elif g == "mass_scale": d["mass_scale"] = clamp(d["mass_scale"] + rng.gauss(0.0, 0.04 * scale), 0.96, 1.10)
        elif g == "t2_mode": d["t2_mode"] = rng.choice([0, 1, 2])
        elif g == "t3_ref":
            r_act = rng.random()
            if r_act < 0.25: d["ref_gap_ms"] = 0; d["drop_vel_ff"] = 0
            elif r_act < 0.38: d["drop_vel_ff"] = 1 - d["drop_vel_ff"]
            elif d["ref_gap_ms"] == 0: d["ref_gap_ms"] = int(rng.uniform(30, 260))
            else: d["ref_gap_ms"] = int(clamp(d["ref_gap_ms"] + rng.gauss(0.0, 75.0 * scale), 0, 260))
        elif g == "t4_warmup":
            r_act = rng.random()
            if r_act < 0.30: d["warmup_ms"] = 0
            elif r_act < 0.65: d["warmup_ms"] = 500
            elif d["warmup_ms"] == 0: d["warmup_ms"] = int(rng.uniform(80, 500))
            else: d["warmup_ms"] = int(clamp(d["warmup_ms"] + rng.gauss(0.0, 140.0 * scale), 0, 500))
        elif g == "t4_hold":
            r_act = rng.random()
            if r_act < 0.28: d["stale_hold_ms"] = 0
            elif d["stale_hold_ms"] == 0: d["stale_hold_ms"] = int(rng.uniform(10, 60))
            else: d["stale_hold_ms"] = int(clamp(d["stale_hold_ms"] + rng.gauss(0.0, 20.0 * scale), 0, 60))

    if setting == "S2_no_warmup":
        d["warmup_ms"] = 0
    return HandoverConfig(**d)


def run_trial_f1(args):
    setting, method, seed, budget = args
    rng = random.Random(seed * 50021 + abs(hash(method + setting)) % 9973)
    runner = SimRunner()
    try:
        seeds = get_seeds_setting(setting)
        valid_pool = []
        all_evals = []
        covered_proxy = {1: False, 2: False, 3: False, 4: False}

        for idx, scfg in enumerate(seeds):
            ev = runner.evaluate_oracle(scfg)
            ev["step"] = idx + 1
            all_evals.append(ev)
            if ev["verdict"] != "INVALID":
                valid_pool.append(ev)

        for step in range(len(seeds) + 1, budget + 1):
            if method == "Random-Uniform":
                cand = sample_uniform_setting(rng, setting)
            elif method == "Random-Walk":
                cand = mutate_setting(rng.choice(valid_pool)["cfg"], rng, setting)
            elif method == "Static-Entry":
                scored = [(e["neural"]["entry_tilt_deg"] / 47.0 + e["neural"]["entry_speed_xy"] / 2.0, e) for e in valid_pool]
                cand = mutate_setting(pick_hillclimb(scored, rng), rng, setting)
            elif method == "Tilt-Guided":
                # Formal end-to-end safety severity (-rho_safe combining tilt + rel alt drop + crash)
                scored = [(-e["neural"]["rho_safe"], e) for e in valid_pool]
                cand = mutate_setting(pick_hillclimb(scored, rng), rng, setting)
            elif method == "Lyapunov-SV":
                scored = [(e["neural"]["S_V"], e) for e in valid_pool]
                cand = mutate_setting(pick_hillclimb(scored, rng), rng, setting)
            elif method == "Ours-NoDiversity":
                # Core ablation: scalar sum Sigma J_k without 4-channel pools
                scored = [(e["neural"]["J1"] + e["neural"]["J2"] + e["neural"]["J3"] + e["neural"]["J4"], e) for e in valid_pool]
                cand = mutate_setting(pick_hillclimb(scored, rng), rng, setting)
            elif method == "Ours-4Ch-Jk":
                # 4-channel isolated archives ranked by channel impulse E_k + margin proximity (shared mutator!)
                uncov = [k for k in (1, 2, 3, 4) if not covered_proxy[k]]
                ch = uncov[step % len(uncov)] if (uncov and rng.random() < 0.85) else ((step % 4) + 1)
                sub = select_isolated_channel_pool(valid_pool, ch)
                if not sub:
                    parent = rng.choice(valid_pool)["cfg"]
                else:
                    ek = f"E{ch}"
                    r_e = rank_norm_scores(sub, lambda e: e["neural"][ek])
                    r_rho = rank_norm_scores(sub, lambda e: -e["neural"]["rho_safe"])
                    scored = [(0.50 * r_e[i] + 0.50 * r_rho[i], sub[i]) for i in range(len(sub))]
                    parent = pick_hillclimb(scored, rng)
                cand = mutate_setting(parent, rng, setting)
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
                        if not (active_j[0] == 2 and cand.use_mellinger == 0):
                            covered_proxy[active_j[0]] = True
                    elif 4 in active_j and nn["J4"] > 0.05:
                        covered_proxy[4] = True

        # Post-hoc Module 2 evaluation across all 120 steps
        invalid_count = 0
        latent_count = 0
        latent_types = {2: 0, 3: 0, 4: 0}
        safety_failures = 0
        indep_counts = {"T1": 0, "T2": 0, "T3": 0, "T4": 0}
        causal_counts = {"T1": 0, "T2": 0, "T3": 0, "T4": 0}
        ttff_indep = {"T1": None, "T2": None, "T3": None, "T4": None}
        fail_curve = []
        cov_curve_indep = []
        cov_curve_causal = []
        seen_indep, seen_causal = set(), set()
        discovered_failures = []

        for ev in all_evals:
            v = ev["verdict"]
            if v == "INVALID":
                invalid_count += 1
            elif v == "LATENT_VIOLATION":
                latent_count += 1
                nn = ev["neural"]
                if nn["phi2_violated"]: latent_types[2] += 1
                if nn["phi3_violated"]: latent_types[3] += 1
                if nn["phi4_violated"]: latent_types[4] += 1
            elif v == "SAFETY_FAILURE":
                safety_failures += 1
                attr = run_module2_attribution(runner, ev)
                for t in attr["independent_causes"]:
                    indep_counts[t] += 1
                    seen_indep.add(t)
                    if ttff_indep[t] is None:
                        ttff_indep[t] = ev["step"]
                for t in (attr["independent_causes"] + attr["amplifying_co_causes"]):
                    causal_counts[t] += 1
                    seen_causal.add(t)
                # Save full failure record for 40-case benchmark pool & novel-bug catalog
                discovered_failures.append({
                    "step": ev["step"],
                    "cfg": asdict(ev["cfg"]),
                    "rho_classic": ev["classic"]["rho_safe"],
                    "rho_neural": ev["neural"]["rho_safe"],
                    "peak_tilt": ev["neural"]["peak_tilt_deg"],
                    "drop_cm": ev["neural"]["max_world_drop_cm"],
                    "crashed": ev["neural"]["crashed"],
                    "phi": [ev["neural"]["phi2_violated"], ev["neural"]["phi3_violated"], ev["neural"]["phi4_violated"]],
                    "J": [ev["neural"]["J1"], ev["neural"]["J2"], ev["neural"]["J3"], ev["neural"]["J4"], ev["neural"]["J_total"]],
                    "cancel_ratio": ev["neural"]["cancel_ratio"],
                    "indep": attr["independent_causes"],
                    "co": attr["amplifying_co_causes"],
                    "non_causal": attr["non_causal_violations"],
                    "masking": attr["masking_observed"],
                    "synergistic": attr["synergistic_compound"],
                })
            fail_curve.append(safety_failures)
            cov_curve_indep.append(len(seen_indep))
            cov_curve_causal.append(len(seen_causal))

        return {
            "setting": setting, "method": method, "seed": seed, "budget": budget,
            "invalid_filtered": invalid_count, "valid_evals": budget - invalid_count,
            "latent_count": latent_count, "latent_types": latent_types,
            "safety_failures": safety_failures,
            "indep_classes_covered": len(seen_indep),
            "causal_classes_covered": len(seen_causal),
            "aucc": float(np.mean(cov_curve_indep)),
            "indep_counts": indep_counts, "causal_counts": causal_counts,
            "ttff_indep": ttff_indep,
            "fail_curve": fail_curve,
            "cov_curve_indep": cov_curve_indep,
            "cov_curve_causal": cov_curve_causal,
            "discovered_failures": discovered_failures,
        }
    finally:
        runner.close()


def run_t1_window_correlation():
    """Diagnose J_pol vs -rho_safe across integration windows T_ho = {250, 500, 1000, 2400} ms on 250 clean T1 flights."""
    rng = random.Random(20261129)
    runner = SimRunner()
    windows = [250, 500, 1000, 2400]
    samples = []
    try:
        while len(samples) < 250:
            cfg = HandoverConfig(
                traj_type=rng.choice([0, 1, 2, 3, 4]),
                V=rng.uniform(0.45, 1.95), R=rng.uniform(0.42, 1.45),
                t_sw=rng.uniform(2.90, 4.40), use_mellinger=rng.choice([0, 1]),
                mass_scale=rng.uniform(0.96, 1.10),
                wx=rng.uniform(-1.4, 1.9), wy=rng.uniform(-1.0, 1.0),
                com_x_mm=rng.uniform(-5.2, 5.2), com_y_mm=rng.uniform(-5.2, 5.2),
            )
            cls = runner.run_classic(cfg)
            if cls["rho_safe"] < EPS_ADM:
                continue
            row = {"cls_rho": cls["rho_safe"]}
            for w in windows:
                cmd = cfg.to_cmd(1).replace("ho_window_ms=600", f"ho_window_ms={w}")
                runner.proc.stdin.write(cmd + "\n"); runner.proc.stdin.flush()
                res = json.loads(runner.proc.stdout.readline())
                row[f"J1_{w}"] = res["J1"]
                if w == 250:
                    row["nn_rho"] = res["rho_safe"]
                    row["E1_250"] = res["E1"]
                    row["peak_du1"] = res["peak_du1"]
                    row["SV"] = res["S_V"]
                    row["tilt"] = res["peak_tilt_deg"]
                    row["entry_static"] = res["entry_tilt_deg"] / 47.0 + res["entry_speed_xy"] / 2.0
            samples.append(row)
    finally:
        runner.close()

    def sp(a, b):
        a, b = np.asarray(a, float), np.asarray(b, float)
        return float(np.corrcoef(np.argsort(np.argsort(a)), np.argsort(np.argsort(b)))[0, 1])

    safe = [r for r in samples if r["nn_rho"] >= 0.0]
    out = {}
    print("\n=== T1 Integration Window Spearman Correlation Audit (N=250 clean T1 flights) ===")
    for k in ["J1_250", "J1_500", "J1_1000", "J1_2400", "E1_250", "peak_du1", "SV", "entry_static", "tilt"]:
        c_all = sp([r[k] for r in samples], [-r["nn_rho"] for r in samples])
        c_safe = sp([r[k] for r in safe], [-r["nn_rho"] for r in safe])
        c_diff = sp([r[k] for r in samples], [r["cls_rho"] - r["nn_rho"] for r in samples])
        out[k] = {"all_neg_rho": c_all, "safe_neg_rho": c_safe, "twin_delta_rho": c_diff}
        print(f"  {k:14s} | vs -rho(ALL)={c_all:+.3f} | vs -rho(SAFE)={c_safe:+.3f} | vs (cls-nn)={c_diff:+.3f}")
    return out


if __name__ == "__main__":
    n_seeds, budget = 10, 120
    methods = [
        "Random-Uniform", "Random-Walk", "Static-Entry",
        "Tilt-Guided", "Lyapunov-SV", "Ours-NoDiversity", "Ours-4Ch-Jk"
    ]
    settings = ["S1_native_warmup", "S2_no_warmup"]

    full_out = {"branch": "C", "n_seeds": n_seeds, "budget": budget, "methods": methods, "settings": {}}
    t_all = time.perf_counter()

    for st in settings:
        t0 = time.perf_counter()
        tasks = [(st, m, s, budget) for m in methods for s in range(1, n_seeds + 1)]
        with ProcessPoolExecutor(max_workers=8) as ex:
            results = list(ex.map(run_trial_f1, tasks))

        # Separate compact summary from discovered_failures pool
        failure_pool = []
        compact_results = []
        for r in results:
            for df in r["discovered_failures"]:
                df["setting"] = st
                df["method"] = r["method"]
                df["seed"] = r["seed"]
                failure_pool.append(df)
            rc = {k: v for k, v in r.items() if k != "discovered_failures"}
            compact_results.append(rc)

        full_out["settings"][st] = compact_results
        with open(os.path.join(DATA_DIR, f"failure_pool_{st}.json"), "w") as fp:
            json.dump(failure_pool, fp)

        print(f"\n{'='*130}")
        print(f"F1 10-SEED x 120-BUDGET | SETTING: {st} ({time.perf_counter()-t0:.1f}s, {len(failure_pool)} total valid failures logged)")
        print(f"{'='*130}")
        hdr = f"{'Method':18s} | {'Val':>5s} {'Inv':>4s} | {'Fail':>5s} | {'IndepCov':>8s} {'4/4%':>5s} {'AUCC':>5s} | {'T1%':>4s} {'T2%':>4s} {'T3%':>4s} {'T4%':>4s} | {'CausCov':>7s} | {'Lat':>5s} | {'MedTTFF(1/2/3/4)':>16s}"
        print(hdr); print("-" * len(hdr))
        by_m = {m: [r for r in compact_results if r["method"] == m] for m in methods}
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
                med.append(f"{int(np.median(vals)):3d}" if len(vals) >= n_seeds // 2 else " --")
            print(
                f"{m:18s} | {np.mean([r['valid_evals'] for r in rs]):5.1f} {np.mean([r['invalid_filtered'] for r in rs]):4.1f} | "
                f"{np.mean([r['safety_failures'] for r in rs]):5.1f} | {ic:5.2f}/4  {all4:4.0f}% {aucc:5.2f} | "
                f"{tr[0]:3.0f}% {tr[1]:3.0f}% {tr[2]:3.0f}% {tr[3]:3.0f}% | {cc:4.2f}/4  | {np.mean([r['latent_count'] for r in rs]):5.1f} | {'/'.join(med):>16s}"
            )
        # Pairwise stats: Ours-4Ch-Jk vs all other arms
        x_cov = [r["indep_classes_covered"] for r in by_m["Ours-4Ch-Jk"]]
        x_aucc = [r["aucc"] for r in by_m["Ours-4Ch-Jk"]]
        print("  [Stats: Ours-4Ch-Jk vs All Arms (IndepCov & AUCC)]")
        for b in ["Random-Uniform", "Random-Walk", "Static-Entry", "Tilt-Guided", "Lyapunov-SV", "Ours-NoDiversity"]:
            y_cov = [r["indep_classes_covered"] for r in by_m[b]]
            y_aucc = [r["aucc"] for r in by_m[b]]
            pc, a12c = mann_whitney_u_and_a12(x_cov, y_cov)
            pa, a12a = mann_whitney_u_and_a12(x_aucc, y_aucc)
            sc = "***" if pc < 0.001 else ("**" if pc < 0.01 else ("*" if pc < 0.05 else "ns"))
            sa = "***" if pa < 0.001 else ("**" if pa < 0.01 else ("*" if pa < 0.05 else "ns"))
            print(f"    vs {b:17s}: Cov {np.mean(x_cov):.2f} vs {np.mean(y_cov):.2f} (p={pc:.3g} {sc:3s}, A12={a12c:.2f}) | AUCC {np.mean(x_aucc):.2f} vs {np.mean(y_aucc):.2f} (p={pa:.3g} {sa:3s}, A12={a12a:.2f})")

    full_out["t1_window_corr"] = run_t1_window_correlation()

    out_path = os.path.join(DATA_DIR, "f1_10seed_b120_matrix.json")
    with open(out_path, "w") as f:
        json.dump(full_out, f, indent=2)
    print(f"\nSaved F1 matrix to {out_path} (total elapsed: {time.perf_counter()-t_all:.1f}s)")
