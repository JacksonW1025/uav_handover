#!/usr/bin/env python3
"""
Exp 6: Ultra-Sparse (<0.5% Random Fail) Regime & Pure Plateau-Only Gating Check.
Tests CF_OrigMel_Calm (0/200 random failures!) + CF_OrigMel_Full + CF_OrigINDI_Calm
to verify when B_u genuinely escapes the inertial masking plateau without ever hurting H_x.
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
    testbeds = ["CF_OrigMel_Calm", "CF_OrigMel_Full", "CF_OrigINDI_Calm"]
    n_seeds = 25
    budget = 80
    mut = "adaptive_momentum"
    dec = "lin025"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Random",             mode="random"),
        FuzzerSpec("Hx_Draft_B3",        mode="guided", bu_kind="none",              hx_kind="draft_lam05", fuse_kind="hx_only",     mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("Dual_Draft_B3",      mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind="draft_lam05", fuse_kind="sg_boost_75", mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("Hx_ModSum_B3",       mode="guided", bu_kind="none",              hx_kind="mod_sum_deg", fuse_kind="hx_only",     mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("Dual_TVD_B3",        mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind="mod_sum_deg", fuse_kind="sg_boost_75", mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("BuOnly_TVD_B3",      mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind="none",        fuse_kind="bu_only",     mut_kind=mut, decay_kind=dec, init_mode="benign3"),
        FuzzerSpec("Hx_Draft_LHS8",      mode="guided", bu_kind="none",              hx_kind="draft_lam05", fuse_kind="hx_only",     mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Dual_Draft_LHS8",    mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind="draft_lam05", fuse_kind="sg_boost_75", mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Hx_ModSum_LHS8",     mode="guided", bu_kind="none",              hx_kind="mod_sum_deg", fuse_kind="hx_only",     mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
        FuzzerSpec("Dual_TVD_LHS8",      mode="guided", bu_kind="maxsw_tv_diff_100", hx_kind="mod_sum_deg", fuse_kind="sg_boost_75", mut_kind=mut, decay_kind=dec, init_mode="lhs8"),
    ]

    out = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}

            print(f"\n==================== EXP 6 (Ultra-Sparse & Hard-Min vs ModSum): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s}")
            tb_s = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                print(f"  {sp.name:18s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f}")
                tb_s[sp.name] = {"hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div, "auc_fail": aucf, "valid_rate": val}

            # Direct paired checks
            for pair_a, pair_b in [
                ("Dual_Draft_B3", "Hx_Draft_B3"),
                ("Dual_TVD_B3", "Hx_ModSum_B3"),
                ("Dual_Draft_LHS8", "Hx_Draft_LHS8"),
                ("Dual_TVD_LHS8", "Hx_ModSum_LHS8"),
            ]:
                fa = [r["n_fail"] for r in by_m[pair_a]]
                fb = [r["n_fail"] for r in by_m[pair_b]]
                a12, p = mann_whitney_a12(fa, fb)
                wp = wilcoxon_paired_p(fa, fb)
                ta12, tp = mann_whitney_a12([-r["ttff"] for r in by_m[pair_a]], [-r["ttff"] for r in by_m[pair_b]])
                print(f"    [{pair_a} vs {pair_b}] Fail A12={a12:.2f}(p={p:.3f},wp={wp:.3f}) | TTFF A12={ta12:.2f}(p={tp:.3f})")
            out[tb] = tb_s

    (ROOT / "exp6_ultrasparse_and_plateau.json").write_text(json.dumps(out, indent=2))
    print(f"\nDone in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
