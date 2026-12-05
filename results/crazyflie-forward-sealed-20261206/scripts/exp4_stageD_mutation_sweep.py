#!/usr/bin/env python3
"""
Stage D: Continuous 4-Dim Mutation Operator Showdown.
Compares 7 domain-general continuous mutation strategies on the winning (B_u, H_x, Fusion) stack.
"""
from __future__ import annotations

import argparse
import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import List

import numpy as np

from fuzz_core import FuzzerSpec, init_worker_proc, run_fuzz_trial
from stats_utils import mann_whitney_a12

ROOT = Path("/Users/jacksonwang/Projects/flight-control-atlas/output/crazyflie-forward-fuzz-20261204")


def _run_one(args):
    tb, spec, seed, budget = args
    return run_fuzz_trial(tb, spec, seed, budget)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bu", default="diff_tv_twin")
    ap.add_argument("--hx", default="rel_loss")
    ap.add_argument("--fuse", default="margin_gate")
    ap.add_argument("--decay", default="lin050")
    ap.add_argument("--fail_policy", default="keep")
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--budget", type=int, default=80)
    args = ap.parse_args()

    t0 = time.perf_counter()
    testbeds = ["CF_OrigMel_Full", "CF_OrigINDI_Full", "CF_OrigPID_Sparse", "CF_OrigMel_Sparse"]

    muts = [
        ("Mut_AllGauss",      "all_gauss"),
        ("Mut_SparseK3",      "sparse_k3"),
        ("Mut_Block4Dim",     "block_4dim"),
        ("Mut_MultiScale",    "multiscale_havoc"),
        ("Mut_AdaptiveStep",  "adaptive_step"),
        ("Mut_Momentum",      "momentum"),
        ("Mut_Crossover",     "crossover_havoc"),
    ]
    specs: List[FuzzerSpec] = [
        FuzzerSpec(label, mode="guided", bu_kind=args.bu, hx_kind=args.hx, fuse_kind=args.fuse,
                   mut_kind=mk, decay_kind=args.decay, fail_policy=args.fail_policy)
        for label, mk in muts
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, args.budget) for sp in specs for s in range(1, args.seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}

            print(f"\n==================== STAGE D (Mutation Operators): {tb} (N={args.seeds}, B={args.budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>6s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'A12 vs AllGauss':>15s}")
            ref_fails = [r["n_fail"] for r in by_m["Mut_AllGauss"]]
            tb_sum = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                a12, p = mann_whitney_a12([r["n_fail"] for r in ms], ref_fails)
                print(f"  {sp.name:18s} | {hit:5.1f} | {ttff:6.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | A12={a12:.2f} p={p:.3f}")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val, "a12_vs_allg": a12, "p_vs_allg": p,
                }
            results_all[tb] = tb_sum

    print("\n==================== STAGE D OVERALL SUMMARY (Mean across 4 Testbeds) ====================")
    print(f"  {'Method':18s} | {'MeanHit%':>8s} | {'MeanTTFF':>8s} | {'MeanFail':>8s} | {'MeanDiv':>8s} | {'MeanAUCF':>8s} | {'MeanVal%':>8s}")
    agg = []
    for sp in specs:
        m = sp.name
        mh = float(np.mean([results_all[tb][m]["hit"] for tb in testbeds]))
        mt = float(np.mean([results_all[tb][m]["ttff"] for tb in testbeds]))
        mf = float(np.mean([results_all[tb][m]["n_fail"] for tb in testbeds]))
        md = float(np.mean([results_all[tb][m]["div_sigs"] for tb in testbeds]))
        ma = float(np.mean([results_all[tb][m]["auc_fail"] for tb in testbeds]))
        mv = float(np.mean([results_all[tb][m]["valid_rate"] for tb in testbeds]))
        agg.append((mf, md, -mt, m, mh, mt, ma, mv))
    agg.sort(reverse=True)
    for mf, md, _, m, mh, mt, ma, mv in agg:
        print(f"  {m:18s} | {mh:8.1f} | {mt:8.1f} | {mf:8.2f} | {md:8.2f} | {ma:8.2f} | {mv:8.1f}")

    out_path = ROOT / "exp4_stageD_mutation_sweep.json"
    out_path.write_text(json.dumps({
        "config": vars(args), "results": results_all
    }, indent=2))
    print(f"\nSaved Stage D to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
