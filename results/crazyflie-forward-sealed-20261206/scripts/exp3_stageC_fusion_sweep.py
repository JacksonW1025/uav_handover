#!/usr/bin/env python3
"""
Stage C: Comprehensive B_u + H_x Fusion, Scheduling, Failure-Pool & Decay Showdown.
Tests 14 distinct fusion/scheduling architectures under AdaptiveBlock mutation starting from
3 benign mild seeds across 5 diverse Crazyflie testbeds (Full + Sparse + Calm 5-7% regimes).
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
        "CF_OrigINDI_Calm",
    ]
    n_seeds = 16
    budget = 80
    bu = "diff_tv_twin"
    hx = "softmin4"
    mut = "adaptive_block"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Random",           mode="random"),
        FuzzerSpec("Bu_Only",          mode="guided", bu_kind=bu,     hx_kind="none",        fuse_kind="bu_only",       mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_Only(softmin)", mode="guided", bu_kind="none", hx_kind=hx,            fuse_kind="hx_only",       mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_Only(modsum)",  mode="guided", bu_kind="none", hx_kind="mod_sum_deg", fuse_kind="hx_only",       mut_kind=mut, init_mode="benign3"),
        # 12 distinct B_u + H_x fusion / scheduling architectures
        FuzzerSpec("Fixed_20_80",      mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="fixed_20_80",   mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Fixed_35_65",      mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="fixed_35_65",   mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("MarginGate",       mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="margin_gate",   mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SeedGate",         mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="seed_gate",     mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("SoftOR",           mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="soft_or",       mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("MaxRank",          mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="max_rank",      mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("RR_25_75",         mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="rr_25_75",      mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Scout_PassBu",     mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="scout_pass_bu", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Scout_Surplus",    mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="scout_surplus", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Baton_Scout",      mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="baton_scout",   mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Baton_ModSum",     mode="guided", bu_kind=bu, hx_kind="mod_sum_deg", fuse_kind="baton_scout", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Xover_Baton",      mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="xover_baton",   mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Bandit_UCB",       mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="bandit_ucb",    mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Pareto_2D",        mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="pareto",        mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("CorrGuard",        mode="guided", bu_kind=bu, hx_kind=hx, fuse_kind="corr_guard",    mut_kind=mut, init_mode="benign3"),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            hx_f = [r["n_fail"] for r in by_m["Hx_Only(softmin)"]]
            hx_d = [r["div_sigs"] for r in by_m["Hx_Only(softmin)"]]

            print(f"\n==================== STAGE C (Fusion & Scheduling): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs Hx_Only (Fail / Div)':>25s}")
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
                wp_f = wilcoxon_paired_p([r["n_fail"] for r in ms], hx_f)
                print(f"  {sp.name:18s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | F:{a12_f:.2f}({p_f:.2f}) D:{a12_d:.2f}({p_d:.2f})")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val,
                    "a12_f_hx": a12_f, "p_f_hx": p_f, "wp_f_hx": wp_f,
                    "a12_d_hx": a12_d, "p_d_hx": p_d,
                }
            results_all[tb] = tb_sum

    print("\n==================== STAGE C OVERALL SUMMARY (Mean across 5 Testbeds) ====================")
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

    out_path = ROOT / "exp3_stageC_fusion_sweep.json"
    out_path.write_text(json.dumps(results_all, indent=2))
    print(f"\nSaved Stage C to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
