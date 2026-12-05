#!/usr/bin/env python3
"""
Stage B: Downstream 6-DoF State Degradation H_x Formulation Showdown under AdaptiveBlock.
Compares 9 pure-external H_x formulas + NoTwin-StateOnly across 4 unmodified Crazyflie testbeds
starting from 3 benign mild seeds.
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
        FuzzerSpec("NoTwin_StateOnly", mode="notwin_state", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_NegRhoN",       mode="guided", bu_kind="none", hx_kind="neg_rho_n",    fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_DiffOnly",      mode="guided", bu_kind="none", hx_kind="diff_only",    fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_Draft_0.5",     mode="guided", bu_kind="none", hx_kind="draft_lam05",  fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_Draft_1.0",     mode="guided", bu_kind="none", hx_kind="draft_lam10",  fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_RelLoss",       mode="guided", bu_kind="none", hx_kind="rel_loss",     fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_RankPair",      mode="guided", bu_kind="none", hx_kind="rank_pair",    fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_SoftMin4",      mode="guided", bu_kind="none", hx_kind="softmin4",     fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_SoftMin4Rel",   mode="guided", bu_kind="none", hx_kind="softmin4_rel", fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
        FuzzerSpec("Hx_ModSumDeg",     mode="guided", bu_kind="none", hx_kind="mod_sum_deg",  fuse_kind="hx_only", mut_kind=mut, init_mode="benign3"),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            ref_f = [r["n_fail"] for r in by_m["Hx_Draft_0.5"]]

            print(f"\n==================== STAGE B (H_x + AdaptiveBlock): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs Draft0.5':>15s}")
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
                    "auc_fail": aucf, "valid_rate": val, "a12_vs_draft": a12, "p_vs_draft": p,
                }
            results_all[tb] = tb_sum

    print("\n==================== STAGE B OVERALL SUMMARY (Mean across 4 Testbeds) ====================")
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

    out_path = ROOT / "exp2_stageB_hx_sweep.json"
    out_path.write_text(json.dumps(results_all, indent=2))
    print(f"\nSaved Stage B to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
