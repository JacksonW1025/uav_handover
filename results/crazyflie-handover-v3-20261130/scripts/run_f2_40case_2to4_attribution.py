#!/usr/bin/env python3
"""
Follow-up Experiment F2:
40-Case Counterfactual Attribution Benchmark Verified Against Exhaustive 2^4 = 16 Ground Truth,
plus Novel Discovered Failure Combinations Catalog (beyond the 69 original manual cases).
"""

import json, os, random, sys, time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from typing import Dict, List, Set, Tuple
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_fuzz_validation import (
    OUT_DIR, HandoverConfig, SimRunner, EPS_ADM, CO_CAUSE_DELTA_RHO,
    run_module2_attribution
)
from run_f1_10seed_matrix import sample_uniform_setting

FOLLOWUP_DIR = OUT_DIR
DATA_DIR = os.path.join(FOLLOWUP_DIR, "data")


def cfg_from_dict(d: dict) -> HandoverConfig:
    return HandoverConfig(**{k: d[k] for k in HandoverConfig.__dataclass_fields__})


def cfg_signature(c: HandoverConfig) -> tuple:
    return (
        c.traj_type, round(c.V, 2), round(c.R, 2), round(c.t_sw, 2), c.use_mellinger,
        round(c.wx, 1), round(c.com_x_mm, 1), round(c.com_y_mm, 1),
        c.t2_mode, c.ref_gap_ms // 10, c.drop_vel_ff, c.warmup_ms // 20, c.stale_hold_ms // 5,
    )


def select_40_stratified_cases() -> List[dict]:
    """
    Draw 40 distinct valid SAFETY_FAILURE cases from the F1 failure pools across diverse strata:
      - Pure T1 (0 sw violated, T1 fails): 5
      - Single-layer T2, T3, T4-A, T4-B: 4 + 4 + 3 + 4 = 15
      - 2-layer compound failures (various pairs, incl. masked/synergistic): 10
      - 3-layer compound failures (all 3 sw layers violated, incl. masked): 10
    Total = 40 distinct cases. Tops up rare strata via fresh uniform search if needed.
    """
    pool = []
    for st in ["S1_native_warmup", "S2_no_warmup"]:
        p = os.path.join(DATA_DIR, f"failure_pool_{st}.json")
        if os.path.exists(p):
            with open(p) as f:
                pool.extend(json.load(f))

    rng = random.Random(20261129)
    rng.shuffle(pool)

    quotas = {
        "single_T1": 5,
        "single_T2": 4,
        "single_T3": 4,
        "single_T4A": 3,
        "single_T4B": 4,
        "comp_2layer": 10,
        "comp_3layer": 10,
    }
    buckets: Dict[str, List[dict]] = {k: [] for k in quotas}
    seen_sigs: Set[tuple] = set()

    def classify_stratum(item: dict) -> str:
        phi = item["phi"]  # [phi2, phi3, phi4]
        n_sw = sum(1 for x in phi if x)
        c = item["cfg"]
        if n_sw == 0:
            return "single_T1"
        if n_sw == 1:
            if phi[0] and "T2" in item["indep"]: return "single_T2"
            if phi[1] and "T3" in item["indep"]: return "single_T3"
            if phi[2] and "T4" in item["indep"]:
                return "single_T4A" if c["warmup_ms"] > 0 else "single_T4B"
            return "other"
        if n_sw == 2:
            return "comp_2layer"
        return "comp_3layer"

    # Keep purely random (unbiased) ordering within each stratum so compound failures reflect the true empirical distribution
    # (naturally mixing 1-root+co-cause, multi-root masked, and synergistic compound failures without cherry-picking!)

    for item in pool:
        st_name = classify_stratum(item)
        if st_name not in quotas or len(buckets[st_name]) >= quotas[st_name]:
            continue
        sig = cfg_signature(cfg_from_dict(item["cfg"]))
        if sig in seen_sigs:
            continue
        seen_sigs.add(sig)
        buckets[st_name].append(item)

    # Top up any remaining slots (e.g., rare single_T2 or single_T4B) via genuine uniform search
    runner = SimRunner()
    try:
        attempts = 0
        while sum(len(v) for v in buckets.values()) < 40 and attempts < 6000:
            attempts += 1
            need = [k for k, q in quotas.items() if len(buckets[k]) < q]
            target = rng.choice(need)
            setting = "S2_no_warmup" if target in ("single_T2", "single_T4B") else "S1_native_warmup"
            cfg = sample_uniform_setting(rng, setting)
            if target == "single_T2":
                cfg = replace(cfg, t2_mode=rng.choice([1, 2]), ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=0)
            elif target == "single_T4B":
                cfg = replace(cfg, t2_mode=0, ref_gap_ms=0, drop_vel_ff=0, warmup_ms=0, stale_hold_ms=int(rng.uniform(20, 60)))
            elif target == "comp_3layer":
                cfg = replace(cfg, t2_mode=rng.choice([1, 2]),
                              ref_gap_ms=int(rng.uniform(40, 240)),
                              warmup_ms=(500 if rng.random() < 0.4 else int(rng.uniform(80, 400))) if rng.random() < 0.6 else 0,
                              stale_hold_ms=int(rng.uniform(16, 60)))
            ev = runner.evaluate_oracle(cfg)
            if ev["verdict"] != "SAFETY_FAILURE":
                continue
            attr = run_module2_attribution(runner, ev)
            item = {
                "cfg": asdict(cfg),
                "phi": [ev["neural"]["phi2_violated"], ev["neural"]["phi3_violated"], ev["neural"]["phi4_violated"]],
                "indep": attr["independent_causes"],
                "co": attr["amplifying_co_causes"],
                "masking": attr["masking_observed"],
                "synergistic": attr["synergistic_compound"],
            }
            st_name = classify_stratum(item)
            if st_name in quotas and len(buckets[st_name]) < quotas[st_name]:
                sig = cfg_signature(cfg)
                if sig not in seen_sigs:
                    seen_sigs.add(sig)
                    buckets[st_name].append(item)
    finally:
        runner.close()

    selected = []
    for k in quotas:
        for item in buckets[k]:
            item["stratum"] = k
            selected.append(item)
    print("Selected 40-case strata counts:", {k: len(buckets[k]) for k in quotas}, f"(total={len(selected)})")
    return selected


def eval_case_2to4(args):
    idx, item = args
    cfg = cfg_from_dict(item["cfg"])
    runner = SimRunner()
    try:
        ev = runner.evaluate_oracle(cfg)
        assert ev["verdict"] == "SAFETY_FAILURE", f"Case {idx} not SAFETY_FAILURE!"
        nn = ev["neural"]
        cls = ev["classic"]

        # 1) Run Module 2 (Reverse-Chain Peeling T4->T3->T2 + Leave-One-In)
        m2 = run_module2_attribution(runner, ev)

        # 2) Run EXHAUSTIVE 2^4 = 16 clean-switch combinations (b1, b2, b3, b4) in {0,1}^4
        #    b1=1: actual mission/env; b1=0: benign margin mission (V=0.55, R=1.25, wx=wy=0, com=0, mass=1.0)
        #    b2=1: actual t2_mode;     b2=0: Warm-Shadow (t2_mode=0)
        #    b3=1: actual ref_gap/vel; b3=0: continuous ref (ref_gap=0, drop_vel_ff=0)
        #    b4=1: actual wu/hold;     b4=0: 0ms delivery (warmup=0, stale_hold=0)
        grid16 = {}
        for b1 in (0, 1):
            for b2 in (0, 1):
                for b3 in (0, 1):
                    for b4 in (0, 1):
                        c = cfg
                        if b1 == 0:
                            c = replace(c, V=0.55, R=1.25, wx=0.0, wy=0.0, com_x_mm=0.0, com_y_mm=0.0, mass_scale=1.0)
                        if b2 == 0:
                            c = replace(c, t2_mode=0)
                        if b3 == 0:
                            c = replace(c, ref_gap_ms=0, drop_vel_ff=0)
                        if b4 == 0:
                            c = replace(c, warmup_ms=0, stale_hold_ms=0)
                        r = runner.run_neural(c)
                        grid16[f"{b1}{b2}{b3}{b4}"] = {
                            "rho_safe": r["rho_safe"],
                            "failed": r["rho_safe"] < 0.0,
                            "tilt": r["peak_tilt_deg"],
                            "drop": r["max_world_drop_cm"],
                            "crashed": r["crashed"],
                        }

        # 3) Derive ABSOLUTE Ground Truth from the 2^4 = 16 truth table
        #    At actual mission (b1=1), active software layers = {k in {2,3,4} | phi_k violated}
        active_sw = [k for k in (2, 3, 4) if nn[f"phi{k}_violated"]]
        rho_clean = grid16["1000"]["rho_safe"]
        rho_raw = grid16["1111"]["rho_safe"]

        gt_labels = {}
        gt_labels["T1"] = "INDEPENDENT_ROOT_CAUSE" if rho_clean < 0.0 else "CLEAN"

        # Compute exact marginal effect of layer k across ALL subsets S not containing k at b1=1 (Shapley-like max marginal |Delta rho|)
        for k in active_sw:
            bit_idx = {2: 1, 3: 2, 4: 3}[k]
            solo_bits = ["1", "0", "0", "0"]
            solo_bits[bit_idx] = "1"
            rho_solo = grid16["".join(solo_bits)]["rho_safe"]

            # Max marginal |Delta rho| across ALL 2^(|active_sw|-1) subsets when toggling layer k
            max_marginal_drho = abs(rho_solo - rho_clean)
            for b2 in (0, 1):
                for b3 in (0, 1):
                    for b4 in (0, 1):
                        if (2 not in active_sw and b2 == 1) or (3 not in active_sw and b3 == 1) or (4 not in active_sw and b4 == 1):
                            continue
                        bits_off = ["1", str(b2), str(b3), str(b4)]
                        bits_on = list(bits_off)
                        bits_off[bit_idx] = "0"
                        bits_on[bit_idx] = "1"
                        dr = abs(grid16["".join(bits_on)]["rho_safe"] - grid16["".join(bits_off)]["rho_safe"])
                        max_marginal_drho = max(max_marginal_drho, dr)

            if rho_clean >= 0.0 and rho_solo < 0.0:
                gt_labels[f"T{k}"] = "INDEPENDENT_ROOT_CAUSE"
            elif max_marginal_drho > CO_CAUSE_DELTA_RHO:
                gt_labels[f"T{k}"] = "AMPLIFYING_CO_CAUSE"
            else:
                gt_labels[f"T{k}"] = "NON_CAUSAL"

        # Unconditional software bug check (from b1=0 half of the 2^4 = 16 table!): fails even at benign flight!
        unconditional_sw = []
        for k in active_sw:
            bit_idx = {2: 1, 3: 2, 4: 3}[k]
            benign_solo = ["0", "0", "0", "0"]
            benign_solo[bit_idx] = "1"
            if grid16["".join(benign_solo)]["failed"]:
                unconditional_sw.append(f"T{k}")

        # Minimal Hitting/Repair Set from 2^3 subsets at b1=1: smallest subset of active_sw whose removal flips FAIL -> PASS
        gt_indep = sorted([t for t, l in gt_labels.items() if l == "INDEPENDENT_ROOT_CAUSE"])
        gt_co = sorted([t for t, l in gt_labels.items() if l == "AMPLIFYING_CO_CAUSE"])
        gt_nc = sorted([t for t, l in gt_labels.items() if l == "NON_CAUSAL"])

        # Baselines for attribution comparison:
        #   B1: Naive Contract Log (all !Phi_k, else T1)
        naive_log_indep = sorted([f"T{k}" for k in active_sw]) if active_sw else ["T1"]
        #   B2: Single-Layer Strip Only (strip ONLY 1 layer from raw 1111; blame layer k iff stripping k flips FAIL -> PASS!)
        single_strip_indep = []
        for k in active_sw:
            bit_idx = {2: 1, 3: 2, 4: 3}[k]
            bits = ["1", "1", "1", "1"]
            bits[bit_idx] = "0"
            if not grid16["".join(bits)]["failed"]:
                single_strip_indep.append(f"T{k}")
        if not active_sw:
            single_strip_indep = ["T1"]
        single_strip_indep.sort()
        #   B3: Naive J_k-argmax (blame argmax of J2,J3,J4 > 1e-3, else T1)
        jk_map = {f"T{k}": nn[f"J{k}"] for k in (2, 3, 4) if nn[f"J{k}"] > 1e-3}
        jk_argmax_indep = [max(jk_map, key=jk_map.get)] if jk_map else ["T1"]

        # Targeted Repair Verification (%HICS_k) using Module 2 output
        m2_indep = sorted(m2["independent_causes"])
        m2_sw_causes = set(t for t in (m2["independent_causes"] + m2["amplifying_co_causes"]) if t != "T1")
        repaired_pass = None
        if "T1" not in m2_indep:
            rep_bits = ["1", "0" if "T2" in m2_sw_causes else ("1" if 2 in active_sw else "0"),
                        "0" if "T3" in m2_sw_causes else ("1" if 3 in active_sw else "0"),
                        "0" if "T4" in m2_sw_causes else ("1" if 4 in active_sw else "0")]
            repaired_pass = not grid16["".join(rep_bits)]["failed"]

        return {
            "case_idx": idx,
            "stratum": item["stratum"],
            "cfg": item["cfg"],
            "n_sw": len(active_sw),
            "active_sw": active_sw,
            "rho_classic": cls["rho_safe"],
            "rho_raw": rho_raw,
            "rho_clean": rho_clean,
            "J": [nn["J1"], nn["J2"], nn["J3"], nn["J4"], nn["J_total"]],
            "cancel_ratio": nn["cancel_ratio"],
            "max_tel_err": nn["max_telescoping_err"],
            "grid16": grid16,
            "unconditional_sw": unconditional_sw,
            "gt_labels": gt_labels,
            "gt_indep": gt_indep,
            "gt_co": gt_co,
            "gt_nc": gt_nc,
            "m2_labels": m2["labels"],
            "m2_indep": m2_indep,
            "m2_co": sorted(m2["amplifying_co_causes"]),
            "m2_nc": sorted(m2["non_causal_violations"]),
            "m2_sims": m2["extra_sims"],
            "m2_masking": m2["masking_observed"],
            "m2_synergistic": m2["synergistic_compound"],
            "exact_match_m2": (m2_indep == gt_indep),
            "exact_match_naive_log": (naive_log_indep == gt_indep),
            "exact_match_single_strip": (single_strip_indep == gt_indep),
            "exact_match_jk_argmax": (jk_argmax_indep == gt_indep),
            "repaired_pass": repaired_pass,
        }
    finally:
        runner.close()


def extract_novel_failures() -> List[dict]:
    """Extract notable newly discovered failure combinations beyond the 69 original manual Crazyflie cases."""
    pool = []
    for st in ["S1_native_warmup", "S2_no_warmup"]:
        p = os.path.join(DATA_DIR, f"failure_pool_{st}.json")
        if os.path.exists(p):
            with open(p) as f:
                pool.extend(json.load(f))

    novel = []
    categories = [
        ("Synergistic Compound (no single layer fails alone)", lambda x: x.get("synergistic")),
        ("3-Layer Masked Failure (peeling first layer still fails)", lambda x: x.get("masking") and sum(x["phi"]) == 3),
        ("T2 Cold-Reset (l2f_reset) Independent Failure on Curved/Braking Turn", lambda x: x["cfg"]["t2_mode"] == 1 and x["indep"] == ["T2"]),
        ("T2 Orig-Poison (-0.8) Independent Failure under Crosswind / Neg-CoM", lambda x: x["cfg"]["t2_mode"] == 2 and x["indep"] == ["T2"] and abs(x["cfg"]["wy"]) > 0.3),
        ("T3 Historical Missing-VelFF (drop_vel_ff=1, gap=0) Independent Failure", lambda x: x["cfg"]["drop_vel_ff"] == 1 and x["cfg"]["ref_gap_ms"] == 0 and x["indep"] == ["T3"]),
        ("T4-B Subtle Stale Motor Hold (<45ms) Independent Failure", lambda x: x["cfg"]["warmup_ms"] == 0 and 0 < x["cfg"]["stale_hold_ms"] <= 45 and x["indep"] == ["T4"]),
        ("T1 Pure Margin Failure under Mellinger Full-State Handover (not PID!)", lambda x: x["cfg"]["use_mellinger"] == 1 and x["indep"] == ["T1"] and sum(x["phi"]) == 0),
        ("T1 Pure Margin Failure under Negative-CoM + Crosswind", lambda x: x["indep"] == ["T1"] and sum(x["phi"]) == 0 and abs(x["cfg"]["wy"]) > 0.5 and abs(x["cfg"]["com_y_mm"]) > 2.5),
    ]
    for title, pred in categories:
        hits = [x for x in pool if pred(x)]
        if hits:
            # Pick cleanest / most severe representative
            hits.sort(key=lambda x: x["rho_neural"])
            rep = hits[0]
            novel.append({
                "category": title,
                "count_in_pool": len(hits),
                "representative": rep,
            })
    return novel


if __name__ == "__main__":
    t0 = time.perf_counter()
    selected = select_40_stratified_cases()
    with ProcessPoolExecutor(max_workers=8) as ex:
        results = list(ex.map(eval_case_2to4, [(i + 1, item) for i, item in enumerate(selected)]))

    n = len(results)
    comp = [r for r in results if r["n_sw"] >= 2]
    three = [r for r in results if r["n_sw"] == 3]
    sw_rep = [r for r in results if r["repaired_pass"] is not None]

    # Per-class Precision / Recall across ALL active (case, layer) pairs
    label_metrics = {}
    for lbl in ["INDEPENDENT_ROOT_CAUSE", "AMPLIFYING_CO_CAUSE", "NON_CAUSAL"]:
        tp = fp = fn = 0
        for r in results:
            keys = set(r["gt_labels"].keys()) | set(r["m2_labels"].keys())
            for k in keys:
                if k == "T1" and r["gt_labels"].get(k) == "CLEAN" and r["m2_labels"].get(k) == "CLEAN":
                    continue
                g = (r["gt_labels"].get(k) == lbl)
                p = (r["m2_labels"].get(k) == lbl)
                if g and p: tp += 1
                elif p and not g: fp += 1
                elif g and not p: fn += 1
        prec = tp / max(1, tp + fp)
        rec = tp / max(1, tp + fn)
        f1 = 2 * prec * rec / max(1e-9, prec + rec)
        label_metrics[lbl] = {"tp": tp, "fp": fp, "fn": fn, "precision": prec, "recall": rec, "f1": f1}

    print(f"\n{'='*110}")
    print(f"F2: 40-CASE EXHAUSTIVE 2^4=16 GROUND-TRUTH COUNTERFACTUAL ATTRIBUTION BENCHMARK ({time.perf_counter()-t0:.1f}s)")
    print(f"{'='*110}")
    print(f"  Exact Minimal Independent Root-Cause Set Match (All N={n} | Compound >=2 layers N={len(comp)}):")
    print(f"    Module 2 (Reverse-Chain + LOI) : {100*np.mean([r['exact_match_m2'] for r in results]):6.2f}% ({sum(r['exact_match_m2'] for r in results)}/{n}) | Compound: {100*np.mean([r['exact_match_m2'] for r in comp]):6.2f}% ({sum(r['exact_match_m2'] for r in comp)}/{len(comp)})")
    print(f"    Single-Layer Strip Only        : {100*np.mean([r['exact_match_single_strip'] for r in results]):6.2f}% ({sum(r['exact_match_single_strip'] for r in results)}/{n}) | Compound: {100*np.mean([r['exact_match_single_strip'] for r in comp]):6.2f}% ({sum(r['exact_match_single_strip'] for r in comp)}/{len(comp)})")
    print(f"    Naive J_k-argmax (No Peeling)  : {100*np.mean([r['exact_match_jk_argmax'] for r in results]):6.2f}% ({sum(r['exact_match_jk_argmax'] for r in results)}/{n}) | Compound: {100*np.mean([r['exact_match_jk_argmax'] for r in comp]):6.2f}% ({sum(r['exact_match_jk_argmax'] for r in comp)}/{len(comp)})")
    print(f"    Naive Contract Log (all !Phi_k): {100*np.mean([r['exact_match_naive_log'] for r in results]):6.2f}% ({sum(r['exact_match_naive_log'] for r in results)}/{n}) | Compound: {100*np.mean([r['exact_match_naive_log'] for r in comp]):6.2f}% ({sum(r['exact_match_naive_log'] for r in comp)}/{len(comp)})")
    print(f"\n  3-Class Causal Label Precision / Recall (vs Exhaustive 2^4=16 Truth):")
    for lbl, m in label_metrics.items():
        print(f"    {lbl:24s}: P={100*m['precision']:5.1f}%  R={100*m['recall']:5.1f}%  F1={100*m['f1']:5.1f}%  (TP={m['tp']}, FP={m['fp']}, FN={m['fn']})")
    avg_sims = float(np.mean([r["m2_sims"] for r in results]))
    avg_3l = float(np.mean([r["m2_sims"] for r in three])) if three else 0.0
    print(f"\n  Avg Counterfactual Runs : {avg_sims:.2f} sims (vs 2^4=16 -> {16.0/max(0.1,avg_sims):.2f}x compression, {100*(1-avg_sims/16.0):.1f}% saved)")
    print(f"  3-Layer Compound Runs   : {avg_3l:.2f} sims (vs 2^4=16 -> {16.0/max(0.1,avg_3l):.2f}x compression; vs 2^3=8 -> {100*(1-avg_3l/7.0):.1f}% saved)")
    print(f"  Targeted Repair %HICS_k : {100*np.mean([r['repaired_pass'] for r in sw_rep]):6.2f}% ({sum(r['repaired_pass'] for r in sw_rep)}/{len(sw_rep)})")
    print(f"  Multi-Layer Masking     : {sum(r['m2_masking'] for r in comp)}/{len(comp)} ({100*np.mean([r['m2_masking'] for r in comp]):.1f}% of compound cases)")
    print(f"  Unconditional SW Bugs   : {sum(1 for r in results if r['unconditional_sw'])}/{n} cases fail even under benign flight (b1=0)")

    novel = extract_novel_failures()
    print(f"\n  Novel Failure Combinations Discovered Beyond Original 69 Cases: {len(novel)} distinct categories")
    for nv in novel:
        rep = nv["representative"]
        c = rep["cfg"]
        print(f"    - {nv['category']} (n={nv['count_in_pool']}): traj={c['traj_type']} V={c['V']:.2f} R={c['R']:.2f} t_sw={c['t_sw']:.2f} mel={c['use_mellinger']} wx={c['wx']:+.2f} wy={c['wy']:+.2f} com=({c['com_x_mm']:+.1f},{c['com_y_mm']:+.1f}) t2={c['t2_mode']} gap={c['ref_gap_ms']} dvf={c['drop_vel_ff']} wu={c['warmup_ms']} sh={c['stale_hold_ms']} -> rho_nn={rep['rho_neural']:+.2f}, rho_cls={rep['rho_classic']:+.2f}")

    out_path = os.path.join(DATA_DIR, "f2_40case_2to4_attribution.json")
    with open(out_path, "w") as f:
        json.dump({
            "cases": results,
            "label_metrics": label_metrics,
            "novel_failures": novel,
        }, f, indent=2)
    print(f"\nSaved F2 benchmark to {out_path}")
