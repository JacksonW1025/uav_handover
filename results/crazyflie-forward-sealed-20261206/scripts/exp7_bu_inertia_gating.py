#!/usr/bin/env python3
"""
Exp 7: Targeted Crazyflie B_u Diagnostic — Testing Pure B_tv (without biased twin_l2),
Lower w_max, Plateau-Only Gate, and Black-Box State-Flatness Adaptive Gating (Inertia Proxy).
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
    testbeds = ["CF_OrigMel_Calm", "CF_OrigMel_Full", "CF_OrigINDI_Calm", "CF_PktPID_Calm"]
    n_seeds = 25
    budget = 80
    hx = "mod_sum_deg"
    mut = "adaptive_momentum"
    dec = "lin025"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Hx_Only(LHS8)",       mode="guided", bu_kind="none",              hx_kind=hx, fuse_kind="hx_only",       mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Boost75_TwTVD(old)",  mode="guided", bu_kind="maxsw_twin_tvdiff", hx_kind=hx, fuse_kind="sg_boost_75",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Boost75_TVD",         mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_75",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Boost35_TVD",         mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_boost_35",   mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Plateau55_TVD",       mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_plateau_55", mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("FlatAdapt_TVD",       mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind=hx, fuse_kind="sg_flat_adapt", mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("FlatAdapt_TwTVD",     mode="guided", bu_kind="maxsw_twin_tvdiff", hx_kind=hx, fuse_kind="sg_flat_adapt", mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
    ]

    out = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            hx_f = [r["n_fail"] for r in by_m["Hx_Only(LHS8)"]]

            print(f"\n==================== EXP 7 (B_u & Flatness-Adaptive Gate): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':19s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs Hx_Only':>20s}")
            tb_s = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                a12, p = mann_whitney_a12([r["n_fail"] for r in ms], hx_f)
                wp = wilcoxon_paired_p([r["n_fail"] for r in ms], hx_f)
                print(f"  {sp.name:19s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | A12={a12:.2f} p={p:.2f} wp={wp:.2f}")
                tb_s[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val, "a12": a12, "p": p, "wp": wp,
                }
            out[tb] = tb_s

    print("\n==================== EXP 7 OVERALL SUMMARY (Mean across 4 Testbeds) ====================")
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

    (ROOT / "exp7_bu_inertia_gating.json").write_text(json.dumps(out, indent=2))
    print(f"\nSaved Exp 7 in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
