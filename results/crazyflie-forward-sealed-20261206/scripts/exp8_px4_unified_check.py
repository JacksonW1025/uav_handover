#!/usr/bin/env python3
"""
Exp 8: Cross-Platform Unification Check on Crazyflie (27 g) using the exact
PX4 Stage 1/2 winning zero-hyperparameter formulas:
  - H_x = H_mod_sum_prod = [sum_m (rho_{m,C} - rho_{m,N})_+] * (1 - rho_N)_+
  - B_u = B_twin_L1(100ms, max_k) & B_twin_Linf(100ms, max_k) vs Crazyflie B_tv_diff(100ms, max_k)
  - Fusion = SG_Boost(w_max=0.35 / 0.50) & FlatAdapt, fail_policy=keep, lin025
  - Tested under BOTH LHS8 and Benign3 (mirroring PX4 Stage 2 mild cold-start!)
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
        "CF_OrigMel_Calm",
        "CF_OrigMel_Full",
        "CF_PktPID_Calm",
        "CF_OrigPID_Sparse",
        "CF_OrigINDI_Calm",
    ]
    n_seeds = 25
    budget = 80
    mut = "adaptive_momentum"
    dec = "lin025"

    specs: List[FuzzerSpec] = [
        # LHS8 comparison (vs old Hx_Rank and new Hx_Prod)
        FuzzerSpec("Hx_Rank_LHS8",       mode="guided", bu_kind="none",                hx_kind="mod_sum_deg",  fuse_kind="hx_only",       mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Hx_Prod_LHS8",       mode="guided", bu_kind="none",                hx_kind="mod_sum_prod", fuse_kind="hx_only",       mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Uni_L1_w35_LHS8",    mode="guided", bu_kind="maxsw_twin_l1_100",   hx_kind="mod_sum_prod", fuse_kind="sg_boost_35",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Uni_L1_w50_LHS8",    mode="guided", bu_kind="maxsw_twin_l1_100",   hx_kind="mod_sum_prod", fuse_kind="sg_boost_50",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Uni_Linf_w50_LHS8",  mode="guided", bu_kind="maxsw_twin_linf_100", hx_kind="mod_sum_prod", fuse_kind="sg_boost_50",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("CF_TVD_w35_LHS8",    mode="guided", bu_kind="maxsw_tv_diff_100",   hx_kind="mod_sum_prod", fuse_kind="sg_boost_35",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Uni_L1_Flat_LHS8",   mode="guided", bu_kind="maxsw_twin_l1_100",   hx_kind="mod_sum_prod", fuse_kind="sg_flat_adapt", mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        # Benign3 mild cold-start comparison (exact mirror of PX4 Stage 2!)
        FuzzerSpec("B3_Hx_Prod",         mode="guided", bu_kind="none",                hx_kind="mod_sum_prod", fuse_kind="hx_only",       mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_Uni_L1_w50",      mode="guided", bu_kind="maxsw_twin_l1_100",   hx_kind="mod_sum_prod", fuse_kind="sg_boost_50",   mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("B3_CF_TVD_w50",      mode="guided", bu_kind="maxsw_tv_diff_100",   hx_kind="mod_sum_prod", fuse_kind="sg_boost_50",   mut_kind=mut, decay_kind=dec, init_mode="benign3"),
    ]

    out = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            hx_lhs_f = [r["n_fail"] for r in by_m["Hx_Prod_LHS8"]]
            hx_b3_f = [r["n_fail"] for r in by_m["B3_Hx_Prod"]]

            print(f"\n==================== EXP 8 (PX4-Unified Check): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':19s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs same-init Hx_Prod':>22s}")
            tb_s = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                ref_f = hx_b3_f if sp.init_mode == "benign3" else hx_lhs_f
                a12, p = mann_whitney_a12([r["n_fail"] for r in ms], ref_f)
                wp = wilcoxon_paired_p([r["n_fail"] for r in ms], ref_f)
                print(f"  {sp.name:19s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | A12={a12:.2f} p={p:.2f} wp={wp:.2f}")
                tb_s[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val, "a12": a12, "p": p, "wp": wp,
                }
            out[tb] = tb_s

    print("\n==================== EXP 8 OVERALL SUMMARY (Mean across 5 Testbeds) ====================")
    print(f"  {'Method':19s} | {'MeanHit%':>8s} | {'MeanTTFF':>8s} | {'MeanFail':>8s} | {'MeanDiv':>8s} | {'MeanAUCF':>8s} | {'MeanVal%':>8s}")
    for sp in specs:
        m = sp.name
        mh = float(np.mean([out[tb][m]["hit"] for tb in testbeds]))
        mt = float(np.mean([out[tb][m]["ttff"] for tb in testbeds]))
        mf = float(np.mean([out[tb][m]["n_fail"] for tb in testbeds]))
        md = float(np.mean([out[tb][m]["div_sigs"] for tb in testbeds]))
        ma = float(np.mean([out[tb][m]["auc_fail"] for tb in testbeds]))
        mv = float(np.mean([out[tb][m]["valid_rate"] for tb in testbeds]))
        print(f"  {m:19s} | {mh:8.1f} | {mt:8.1f} | {mf:8.2f} | {md:8.2f} | {ma:8.2f} | {mv:8.1f}")

    (ROOT / "exp8_px4_unified_check.json").write_text(json.dumps(out, indent=2))
    print(f"\nSaved Exp 8 in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
