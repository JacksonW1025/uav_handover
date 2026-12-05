#!/usr/bin/env python3
"""
Exp 1B: Mutation Scale & Initialization Bottleneck Diagnostic.
Tests why guided fuzzers crawled out of benign3 in 31D and compares
structured full-block, margin-adaptive block, multiscale, and LHS warm-start against Random.
"""
from __future__ import annotations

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
    t0 = time.perf_counter()
    testbeds = ["CF_OrigMel_Full", "CF_OrigINDI_Full", "CF_OrigPID_Sparse", "CF_OrigMel_Sparse"]
    n_seeds = 15
    budget = 80

    bu = "diff_tv_twin"
    hx = "rank_pair"
    fu = "fixed_35_65"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Random",             mode="random"),
        FuzzerSpec("B3_Block4Dim(old)",  mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="block_4dim",       init_mode="benign3"),
        FuzzerSpec("B3_AllGauss",        mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="all_gauss",        init_mode="benign3"),
        FuzzerSpec("B3_FullBlock",       mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="full_block",       init_mode="benign3"),
        FuzzerSpec("B3_AdaptiveBlock",   mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="adaptive_block",   init_mode="benign3"),
        FuzzerSpec("B3_MultiScale",      mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="multiscale_havoc", init_mode="benign3"),
        FuzzerSpec("B3_AdaptBlk+Exp15",  mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="adaptive_block",   init_mode="benign3", p_explore=0.15),
        FuzzerSpec("LHS8_Block4Dim",     mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="block_4dim",       init_mode="lhs8"),
        FuzzerSpec("LHS8_FullBlock",     mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="full_block",       init_mode="lhs8"),
        FuzzerSpec("LHS8_AdaptiveBlock", mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="adaptive_block",   init_mode="lhs8"),
        FuzzerSpec("LHS8_MultiScale",    mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="multiscale_havoc", init_mode="lhs8"),
        FuzzerSpec("LHS8_AdaptBlk+E15",  mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind=fu, mut_kind="adaptive_block",   init_mode="lhs8", p_explore=0.15),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            rnd_f = [r["n_fail"] for r in by_m["Random"]]
            rnd_d = [r["div_sigs"] for r in by_m["Random"]]

            print(f"\n==================== EXP 1B (Mutation & Init): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':19s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs Random (Fail / Div)':>24s}")
            tb_sum = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                a12_f, p_f = mann_whitney_a12([r["n_fail"] for r in ms], rnd_f)
                a12_d, p_d = mann_whitney_a12([r["div_sigs"] for r in ms], rnd_d)
                print(f"  {sp.name:19s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | F:{a12_f:.2f}({p_f:.3f}) D:{a12_d:.2f}({p_d:.3f})")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val, "a12_f_rnd": a12_f, "p_f_rnd": p_f,
                    "a12_d_rnd": a12_d, "p_d_rnd": p_d,
                }
            results_all[tb] = tb_sum

    print("\n==================== EXP 1B OVERALL SUMMARY (Mean across 4 Testbeds) ====================")
    print(f"  {'Method':19s} | {'MeanHit%':>8s} | {'MeanTTFF':>8s} | {'MeanFail':>8s} | {'MeanDiv':>8s} | {'MeanAUCF':>8s} | {'MeanVal%':>8s}")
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
        print(f"  {m:19s} | {mh:8.1f} | {mt:8.1f} | {mf:8.2f} | {md:8.2f} | {ma:8.2f} | {mv:8.1f}")

    out_path = ROOT / "exp1b_mutation_and_init.json"
    out_path.write_text(json.dumps(results_all, indent=2))
    print(f"\nSaved Exp 1B to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
