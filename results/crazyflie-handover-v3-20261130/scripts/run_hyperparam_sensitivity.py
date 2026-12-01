#!/usr/bin/env python3
"""
Lightweight Hyperparameter Sensitivity Analysis (ISSTA Analysis 03):
  1) Module 2 co-cause threshold tau_co in {0.05, 0.10, 0.15}
     evaluated offline against the 40-case 2^4 = 16 exact ground-truth table.
  2) Axis 2 UCB covered-channel discount mult in {0.10, 0.30, 0.50}
     evaluated on Crazyflie C++ executor across A_Sparse_4Ch, FixedMulti,
     Stack_T2, and Stack_T4B (identical seeds, budgets, and Oracle as v3_litmus).

Zero mutation of existing frozen scripts or result JSONs.
Output: output/crazyflie-jk-fuzz-20261129/v3_litmus/hyperparam_sensitivity_results.json
"""

from __future__ import annotations

import json
import math
import random
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Dict, List

import numpy as np

ROOT = Path(".")
LITMUS_DIR = ROOT / "output/crazyflie-jk-fuzz-20261129/v3_litmus"
F2_JSON = ROOT / "output/crazyflie-jk-fuzz-20261129/followup/data/f2_40case_2to4_attribution.json"
V3_JSON = LITMUS_DIR / "v3_litmus_results.json"
OUT_JSON = LITMUS_DIR / "hyperparam_sensitivity_results.json"

sys.path.insert(0, str(LITMUS_DIR))
sys.path.insert(0, str(ROOT / "output/crazyflie-jk-fuzz-20261129/src"))
import run_fuzz_validation as rfv  # noqa: E402
import run_v3_litmus as lit  # noqa: E402


# ==============================================================================
# 1. Module 2 Co-Cause Threshold Sensitivity: tau_co in {0.05, 0.10, 0.15}
# ==============================================================================

def _eval_one_m2_case(c: dict) -> dict:
    """Match run_f2_40case_2to4_attribution.py: fresh SimRunner per case, exact deltas."""
    runner = rfv.SimRunner()
    try:
        cfg = rfv.HandoverConfig(**{k: c["cfg"][k] for k in rfv.HandoverConfig.__dataclass_fields__})
        ev = runner.evaluate_oracle(cfg)
        res = {}
        for tau in (0.05, 0.10, 0.15):
            rfv.CO_CAUSE_DELTA_RHO = tau
            res[f"{tau:.2f}"] = rfv.run_module2_attribution(runner, ev)["labels"]
        return res
    finally:
        runner.close()


def eval_m2_threshold_sweep() -> dict:
    f2 = json.loads(F2_JSON.read_text())
    cases = f2["cases"]

    with ProcessPoolExecutor(max_workers=8) as ex:
        per_case_m2 = list(ex.map(_eval_one_m2_case, cases))

    out = {}
    for tau in (0.05, 0.10, 0.15):
        tkey = f"{tau:.2f}"
        exact_indep = 0
        exact_indep_comp = 0
        n_comp = 0
        counts = {
            lbl: {"tp": 0, "fp": 0, "fn": 0}
            for lbl in ("INDEPENDENT_ROOT_CAUSE", "AMPLIFYING_CO_CAUSE", "NON_CAUSAL")
        }

        for c, m2_by_tau in zip(cases, per_case_m2):
            grid = c["grid16"]
            active_sw = sorted(c["active_sw"], reverse=True)
            rho_clean = grid["1000"]["rho_safe"]

            # Ground truth at threshold tau from full 2^4=16 table
            gt = {"T1": "INDEPENDENT_ROOT_CAUSE" if rho_clean < 0.0 else "CLEAN"}
            for k in active_sw:
                bit_idx = {2: 1, 3: 2, 4: 3}[k]
                solo_bits = ["1", "0", "0", "0"]
                solo_bits[bit_idx] = "1"
                rho_solo = grid["".join(solo_bits)]["rho_safe"]
                max_marginal = abs(rho_solo - rho_clean)
                for b2 in (0, 1):
                    for b3 in (0, 1):
                        for b4 in (0, 1):
                            if (2 not in active_sw and b2 == 1) or (3 not in active_sw and b3 == 1) or (4 not in active_sw and b4 == 1):
                                continue
                            boff = ["1", str(b2), str(b3), str(b4)]
                            bon = list(boff)
                            boff[bit_idx] = "0"
                            bon[bit_idx] = "1"
                            max_marginal = max(max_marginal, abs(grid["".join(bon)]["rho_safe"] - grid["".join(boff)]["rho_safe"]))
                if rho_clean >= 0.0 and rho_solo < 0.0:
                    gt[f"T{k}"] = "INDEPENDENT_ROOT_CAUSE"
                elif max_marginal > tau:
                    gt[f"T{k}"] = "AMPLIFYING_CO_CAUSE"
                else:
                    gt[f"T{k}"] = "NON_CAUSAL"

            m2 = m2_by_tau[tkey]

            gt_ind = sorted(t for t, l in gt.items() if l == "INDEPENDENT_ROOT_CAUSE")
            m2_ind = sorted(t for t, l in m2.items() if l == "INDEPENDENT_ROOT_CAUSE")
            if gt_ind == m2_ind:
                exact_indep += 1
            if len(active_sw) >= 2:
                n_comp += 1
                if gt_ind == m2_ind:
                    exact_indep_comp += 1

            for t in gt:
                gl, ml = gt[t], m2[t]
                for lbl in counts:
                    if gl == lbl and ml == lbl:
                        counts[lbl]["tp"] += 1
                    elif gl != lbl and ml == lbl:
                        counts[lbl]["fp"] += 1
                    elif gl == lbl and ml != lbl:
                        counts[lbl]["fn"] += 1

        metrics = {}
        for lbl, d in counts.items():
            tp, fp, fn = d["tp"], d["fp"], d["fn"]
            prec = tp / (tp + fp) if (tp + fp) else 1.0
            rec = tp / (tp + fn) if (tp + fn) else 1.0
            f1 = 2 * prec * rec / (prec + rec) if (prec + rec) else 1.0
            metrics[lbl] = {
                "tp": tp,
                "fp": fp,
                "fn": fn,
                "precision": round(prec, 4),
                "recall": round(rec, 4),
                "f1": round(f1, 4),
            }

        out[f"tau_{tau:.2f}"] = {
            "tau_co": tau,
            "exact_match_all40": exact_indep,
            "exact_match_pct": round(100.0 * exact_indep / len(cases), 2),
            "exact_match_compound": exact_indep_comp,
            "n_compound": n_comp,
            "label_metrics": metrics,
        }

    # Verify bit-exact replay at default 0.10 against frozen f2 JSON
    assert out["tau_0.10"]["exact_match_all40"] == 40
    assert out["tau_0.10"]["label_metrics"]["INDEPENDENT_ROOT_CAUSE"]["f1"] == 1.0
    assert out["tau_0.10"]["label_metrics"]["AMPLIFYING_CO_CAUSE"]["tp"] == f2["label_metrics"]["AMPLIFYING_CO_CAUSE"]["tp"]
    return out


# ==============================================================================
# 2. Axis 2 UCB Covered-Channel Discount Sweep: mult in {0.10, 0.30, 0.50}
# ==============================================================================

def _run_ucb_trial(args):
    testbed, seed, budget, ucb_mult = args

    def custom_select_ucb(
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
            mult = ucb_mult if covered[k] else 1.00
            sc = mult * ucb
            if sc > best_score + 1e-9:
                best_score = sc
                best_ks = [k]
            elif abs(sc - best_score) <= 1e-9:
                best_ks.append(k)
        return rng.choice(best_ks)

    lit.select_ucb_niche = custom_select_ucb
    res = lit.run_trial_v3((testbed, "Ours-v3-SV", seed, budget))
    res["ucb_mult"] = ucb_mult
    return res


def eval_ucb_discount_sweep() -> dict:
    v3 = json.loads(V3_JSON.read_text())
    testbeds = [
        ("A_Sparse_4Ch", 15, 80, "multi"),
        ("FixedMulti", 15, 80, "multi"),
        ("Stack_T2", 20, 60, "single"),
        ("Stack_T4B", 20, 60, "single"),
    ]
    tasks = []
    for tb, n_seeds, budget, _ in testbeds:
        for mult in (0.10, 0.50):
            for s in range(1, n_seeds + 1):
                tasks.append((tb, s, budget, mult))

    t0 = time.time()
    print(f"Running {len(tasks)} Crazyflie UCB-discount sensitivity trials (mult in {{0.10, 0.50}})...")
    with ProcessPoolExecutor(max_workers=8) as ex:
        results = list(ex.map(_run_ucb_trial, tasks))
    print(f"Completed {len(tasks)} UCB trials in {time.time() - t0:.1f}s")

    out = {}
    for tb, n_seeds, budget, kind in testbeds:
        tb_out = {}
        ref = v3[tb]["Ours-v3-SV"]
        if kind == "multi":
            tb_out["mult_0.30_default"] = {
                "ucb_mult": 0.30,
                "avg_cov": round(ref["avg_cov"], 3),
                "all4_pct": round(ref["all4_pct"], 2),
                "avg_aucc": round(ref["avg_aucc"], 3),
                "inv_pct": round(ref["inv_pct"], 2),
                "class_pcts": [round(x, 1) for x in ref["class_pcts"]],
            }
        else:
            tb_out["mult_0.30_default"] = {
                "ucb_mult": 0.30,
                "hit_pct": round(ref["hit_pct"], 2),
                "med_ttff": round(ref["med_ttff"], 2),
                "inv_pct": round(ref["inv_pct"], 2),
            }

        target_t = "T2" if tb == "Stack_T2" else ("T4" if tb == "Stack_T4B" else None)
        for mult in (0.10, 0.50):
            sub = [r for r in results if r["testbed"] == tb and abs(r["ucb_mult"] - mult) < 1e-6]
            key = f"mult_{mult:.2f}"
            if kind == "multi":
                covs = [r["indep_classes_covered"] for r in sub]
                auccs = [r["aucc"] for r in sub]
                invs = [100.0 * r["invalid_filtered"] / budget for r in sub]
                cls_pcts = [
                    round(100.0 * sum(1 for r in sub if r["ttff_indep"][f"T{k}"] is not None) / len(sub), 1)
                    for k in (1, 2, 3, 4)
                ]
                tb_out[key] = {
                    "ucb_mult": mult,
                    "avg_cov": round(float(np.mean(covs)), 3),
                    "all4_pct": round(100.0 * sum(1 for c in covs if c == 4) / len(sub), 2),
                    "avg_aucc": round(float(np.mean(auccs)), 3),
                    "inv_pct": round(float(np.mean(invs)), 2),
                    "class_pcts": cls_pcts,
                }
            else:
                hits = [1 if r["ttff_indep"][target_t] is not None else 0 for r in sub]
                ttffs = [r["ttff_indep"][target_t] if r["ttff_indep"][target_t] is not None else budget + 1 for r in sub]
                invs = [100.0 * r["invalid_filtered"] / budget for r in sub]
                tb_out[key] = {
                    "ucb_mult": mult,
                    "hit_pct": round(100.0 * float(np.mean(hits)), 2),
                    "med_ttff": round(float(np.median(ttffs)), 2),
                    "inv_pct": round(float(np.mean(invs)), 2),
                }
        out[tb] = tb_out
    return out


def main():
    m2_res = eval_m2_threshold_sweep()
    print("=== Module 2 Co-Cause Threshold Sensitivity ===")
    for k, v in m2_res.items():
        co = v["label_metrics"]["AMPLIFYING_CO_CAUSE"]
        nc = v["label_metrics"]["NON_CAUSAL"]
        print(
            f"  {k}: Exact={v['exact_match_all40']}/40 ({v['exact_match_pct']}%), "
            f"IndepF1={v['label_metrics']['INDEPENDENT_ROOT_CAUSE']['f1']:.3f}, "
            f"Co(P={co['precision']:.3f}, R={co['recall']:.3f}, F1={co['f1']:.3f}), "
            f"NC(P={nc['precision']:.3f}, R={nc['recall']:.3f}, F1={nc['f1']:.3f})"
        )

    ucb_res = eval_ucb_discount_sweep()
    print("=== Axis 2 UCB Discount Sensitivity ===")
    for tb, d in ucb_res.items():
        print(f"  [{tb}]")
        for k in ("mult_0.10", "mult_0.30_default", "mult_0.50"):
            print(f"    {k:18s}: {d[k]}")

    payload = {
        "module2_co_cause_threshold_sweep": m2_res,
        "axis2_ucb_discount_sweep": ucb_res,
    }
    OUT_JSON.write_text(json.dumps(payload, indent=2))
    print(f"Saved {OUT_JSON}")


if __name__ == "__main__":
    main()
