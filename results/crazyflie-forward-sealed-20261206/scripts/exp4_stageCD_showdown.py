#!/usr/bin/env python3
"""
Stage C3/D: Strict Apples-to-Apples Showdown of Asymmetric Inertial-Masking Lift (SG_Boost),
SeedGate, Multi-Switch TV_diff B_u, and Dual-Signal Adaptive Momentum vs Hx_Only (same decay & mut!)
under BOTH Benign3 cold-start AND LHS8 diverse-start across 6 Crazyflie testbeds.
"""
from __future__ import annotations

import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import List

import numpy as np

from fuzz_core import FuzzerSpec, init_worker_proc, run_fuzz_trial
from stats_utils import mann_whitney_a12, wilcoxon_paired_p

ROOT = Path("/Users/jacksonwang/Projects/flight-control-atlas/output/crazyflie-forward-fuzz-20261204")


def _run_one(args):
    tb, spec, seed, budget = args
    return run_fuzz_trial(tb, spec, seed, budget)


def main():
    t0 = time.perf_counter()
    testbeds = [
        "CF_OrigMel_Full",
        "CF_OrigINDI_Full",
        "CF_OrigMel_Sparse",
        "CF_PktPID_Calm",
        "CF_OrigPID_Calm",
        "CF_OrigINDI_Calm",
    ]
    n_seeds = 20
    budget = 80
    hx = "mod_sum_deg"
    dec = "lin025"

    specs: List[FuzzerSpec] = [
        # --- Regime 1: Benign3 Cold-Start (Pure Mild Plateau Escape, same decay=lin025!) ---
        FuzzerSpec("B3_HxOnly_Blk",     mode="guided", bu_kind="none",              hx_kind=hx, fuse_kind="hx_only",      mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_HxOnly_Mom",     mode="guided", bu_kind="none",              hx_kind=hx, fuse_kind="hx_only",      mut_kind="adaptive_momentum", decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_SG55_TVD",       mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_00_55",     mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_SG55_TwTVD",     mode="guided", bu_kind="maxsw_twin_tvdiff", hx_kind=hx, fuse_kind="sg_00_55",     mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Boost50_TVD",    mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_50",  mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Boost75_TVD",    mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Boost100_TVD",   mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_100", mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Boost75_TwTVD",  mode="guided", bu_kind="maxsw_twin_tvdiff", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Boost75_DiffTV", mode="guided", bu_kind="maxsw_diff_tvdiff", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_block",    decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Boost75_Mom",    mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_momentum", decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_BoostTw_Mom",    mode="guided", bu_kind="maxsw_twin_tvdiff", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_momentum", decay_kind=dec, init_mode="benign3"),
        # --- Regime 2: LHS8 Diverse-Start (10% LHS init, same decay=lin025!) ---
        FuzzerSpec("LHS8_HxOnly_Blk",   mode="guided", bu_kind="none",              hx_kind=hx, fuse_kind="hx_only",      mut_kind="adaptive_block",    decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("LHS8_Boost75_TVD",  mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_block",    decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("LHS8_Boost75_Mom",  mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_momentum", decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("LHS8_BoostTw_Mom",  mode="guided", bu_kind="maxsw_twin_tvdiff", hx_kind=hx, fuse_kind="sg_boost_75",  mut_kind="adaptive_momentum", decay_kind=dec, init_mode="lhs8"),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            b3_hx_f = [r["n_fail"] for r in by_m["B3_HxOnly_Blk"]]
            lhs_hx_f = [r["n_fail"] for r in by_m["LHS8_HxOnly_Blk"]]

            print(f"\n==================== STAGE C3/D (Apples-to-Apples): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':19s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs SameInit HxOnly':>20s}")
            tb_sum = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                ref = lhs_hx_f if sp.name.startswith("LHS8_") else b3_hx_f
                a12_f, p_f = mann_whitney_a12([r["n_fail"] for r in ms], ref)
                wp_f = wilcoxon_paired_p([r["n_fail"] for r in ms], ref)
                print(f"  {sp.name:19s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | A12={a12_f:.2f} p={p_f:.2f} wp={wp_f:.2f}")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val,
                    "a12_f_hx": a12_f, "p_f_hx": p_f, "wp_f_hx": wp_f,
                }
            results_all[tb] = tb_sum

    print("\n==================== STAGE C3/D OVERALL SUMMARY (Mean across 6 Testbeds) ====================")
    print(f"  {'Method':19s} | {'MeanHit%':>8s} | {'MeanTTFF':>8s} | {'MeanFail':>8s} | {'MeanDiv':>8s} | {'MeanAUCF':>8s} | {'MeanVal%':>8s}")
    for sp in specs:
        m = sp.name
        mh = float(np.mean([results_all[tb][m]["hit"] for tb in testbeds]))
        mt = float(np.mean([results_all[tb][m]["ttff"] for tb in testbeds]))
        mf = float(np.mean([results_all[tb][m]["n_fail"] for tb in testbeds]))
        md = float(np.mean([results_all[tb][m]["div_sigs"] for tb in testbeds]))
        ma = float(np.mean([results_all[tb][m]["auc_fail"] for tb in testbeds]))
        mv = float(np.mean([results_all[tb][m]["valid_rate"] for tb in testbeds]))
        print(f"  {m:19s} | {mh:8.1f} | {mt:8.1f} | {mf:8.2f} | {md:8.2f} | {ma:8.2f} | {mv:8.1f}")

    out_path = ROOT / "exp4_stageCD_showdown.json"
    out_path.write_text(json.dumps(results_all, indent=2))
    print(f"\nSaved Stage C3/D to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
