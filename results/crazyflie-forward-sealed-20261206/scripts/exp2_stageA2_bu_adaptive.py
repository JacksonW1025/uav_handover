#!/usr/bin/env python3
"""
Stage A2: High-Resolution B_u Formula & Window Showdown under AdaptiveBlock Mutation.
Starts strictly from 3 benign mild seeds (pure inertial-masking plateau escape test!)
and evaluates 12 pure-external B_u formulations standalone (and 4 top candidates fused
with H_x) across 4 multi-difficulty unmodified Crazyflie testbeds.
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
    mut = "adaptive_block"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Hx_Only(ref)",    mode="guided", bu_kind="none",           hx_kind="rank_pair", fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        # Pure standalone B_u formulations
        FuzzerSpec("Bu_Draft100",     mode="guided", bu_kind="draft_100",      hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_Twin50",       mode="guided", bu_kind="twin_l2_50",     hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_Twin100",      mode="guided", bu_kind="twin_l2_100",    hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_Twin200",      mode="guided", bu_kind="twin_l2_200",    hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_TwinDiff100",  mode="guided", bu_kind="twin_diff_100",  hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_TV100",        mode="guided", bu_kind="tv_100",         hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_TVDiff100",    mode="guided", bu_kind="tv_diff_100",    hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_DiffTV",       mode="guided", bu_kind="diff_tv_100",    hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_DiffTV_Twin",  mode="guided", bu_kind="diff_tv_twin",   hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_StepTwinTV",   mode="guided", bu_kind="step_twin_tv",   hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_DiffTV_Sat",   mode="guided", bu_kind="diff_tv_sat",    hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Dx_Early200",     mode="guided", bu_kind="dx_early200",    hx_kind="none",      fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            ref_f = [r["n_fail"] for r in by_m["Bu_Draft100"]]

            print(f"\n==================== STAGE A2 (B_u + AdaptiveBlock): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs Draft100':>15s}")
            tb_sum = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                a12, p = mann_whitney_a12([r["n_fail"] for r in ms], ref_f)
                print(f"  {sp.name:18s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | A12={a12:.2f} p={p:.3f}")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val, "a12_vs_draft100": a12, "p_vs_draft100": p,
                }
            results_all[tb] = tb_sum

    print("\n==================== STAGE A2 OVERALL SUMMARY (Mean across 4 Testbeds) ====================")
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

    out_path = ROOT / "exp2_stageA2_bu_adaptive.json"
    out_path.write_text(json.dumps(results_all, indent=2))
    print(f"\nSaved Stage A2 to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
