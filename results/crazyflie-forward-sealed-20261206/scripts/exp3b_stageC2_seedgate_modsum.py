#!/usr/bin/env python3
"""
Stage C2: Head-to-Head Refinement of SeedGate + ModSumDeg (with B_u formula, gate shape,
decay, failure-policy, and momentum checks) directly vs Hx_Only(mod_sum_deg) across 6 testbeds.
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
    mut = "adaptive_block"

    specs: List[FuzzerSpec] = [
        # Anchors
        FuzzerSpec("Hx_Only(modsum)",    mode="guided", bu_kind="none",             hx_kind=hx, fuse_kind="hx_only",     mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bu_Only(diffTVtw)",  mode="guided", bu_kind="diff_tv_twin",     hx_kind="none", fuse_kind="bu_only", mut_kind=mut, init_mode="benign3"),
        # SeedGate shapes paired with mod_sum_deg + diff_tv_twin
        FuzzerSpec("SG_00_40",           mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_40",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SG_00_55",           mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SG_00_70",           mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_70",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SG_Quad70",          mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_quad_70",  mut_kind=mut, init_mode="benign3"),
        # Other top fusion rules paired with mod_sum_deg
        FuzzerSpec("Fixed_20_80_MS",     mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="fixed_20_80", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("CorrGuard_MS",       mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="corr_guard",  mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bandit_UCB_MS",      mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="bandit_ucb",  mut_kind=mut, init_mode="benign3"),
        # B_u recipe comparison inside SG_00_55 + mod_sum_deg
        FuzzerSpec("SG55_Bu_TwinTVDiff", mode="guided", bu_kind="twin_tvdiff_100",  hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SG55_Bu_DiffTVDiff", mode="guided", bu_kind="diff_tvdiff_twin", hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SG55_Bu_TVDiff100",  mode="guided", bu_kind="tv_diff_100",      hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SG55_Bu_Draft100",   mode="guided", bu_kind="draft_100",        hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, init_mode="benign3"),
        # Decay, failure-policy & momentum checks on SG_00_55
        FuzzerSpec("SG55_DecayLin025",   mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, decay_kind="lin025", init_mode="benign3"),
        FuzzerSpec("SG55_DecaySqrt",     mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, decay_kind="sqrt",   init_mode="benign3"),
        FuzzerSpec("SG55_FailPenalize",  mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_55",    mut_kind=mut, fail_policy="penalize", init_mode="benign3"),
        FuzzerSpec("SG55_AdaptMomentum", mode="guided", bu_kind="diff_tv_twin",     hx_kind=hx, fuse_kind="sg_00_55",    mut_kind="adaptive_momentum", init_mode="benign3"),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            hx_f = [r["n_fail"] for r in by_m["Hx_Only(modsum)"]]
            hx_d = [r["div_sigs"] for r in by_m["Hx_Only(modsum)"]]
            hx_t = [-r["ttff"] for r in by_m["Hx_Only(modsum)"]]

            print(f"\n==================== STAGE C2 (SeedGate + ModSumDeg): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':19s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs Hx_Only (F / D / T)':>26s}")
            tb_sum = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                a12_f, p_f = mann_whitney_a12([r["n_fail"] for r in ms], hx_f)
                a12_d, p_d = mann_whitney_a12([r["div_sigs"] for r in ms], hx_d)
                a12_t, p_t = mann_whitney_a12([-r["ttff"] for r in ms], hx_t)
                print(f"  {sp.name:19s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | F:{a12_f:.2f}({p_f:.2f}) D:{a12_d:.2f} T:{a12_t:.2f}")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val,
                    "a12_f_hx": a12_f, "p_f_hx": p_f, "a12_d_hx": a12_d, "a12_t_hx": a12_t,
                }
            results_all[tb] = tb_sum

    print("\n==================== STAGE C2 OVERALL SUMMARY (Mean across 6 Testbeds) ====================")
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

    out_path = ROOT / "exp3b_stageC2_seedgate_modsum.json"
    out_path.write_text(json.dumps(results_all, indent=2))
    print(f"\nSaved Stage C2 to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
