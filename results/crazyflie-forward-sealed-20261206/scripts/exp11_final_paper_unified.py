#!/usr/bin/env python3
"""
Exp 11: Final Paper-Grade Cross-Platform Unified Benchmark on Crazyflie (27 g).
100% aligned with PX4 Phase 2 locked specification:
  - 16-cell zero-prior interface descriptor with RMS >= 0.55 asym_bin balance (~50/50)
  - Zero-hyperparam quality Q(c) = 0.5*rank(H_mod_sum_prod) + 0.5*rank_K(e_late)
  - Non-crushing additive interface-novelty QD scheduler ICov2 (no forced random resets)
  - Pure non-regressing momentum + AdaptiveBlock + lin025 + fail_policy=keep + LHS8
  - 6 official unmodified Crazyflie stacks x N=30 paired seeds x B=80 budget x 8 arms
    (115,200 twin rollouts total)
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
        "CF_OrigMel_Sparse",
    ]
    n_seeds = 30
    budget = 80
    mut = "adaptive_momentum"
    dec = "lin025"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Random",           mode="random",       bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("NoTwin-StateOnly", mode="notwin_state", bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SaFUZZ-Style",     mode="safuzz",       bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("Abl-HardMin-STL",  mode="guided",       bu_kind="none", hx_kind="draft_lam05",       fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SingleObj_Hx",     mode="guided",       bu_kind="none", hx_kind="mod_sum_prod",      fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SingleObj_HxNC",   mode="guided",       bu_kind="none", hx_kind="mod_sum_prod_nc_k", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("ICov2_Hx",         mode="qd_icov2",     bu_kind="none", hx_kind="mod_sum_prod",      fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("Ours_ICov2_HxNC",  mode="qd_icov2",     bu_kind="none", hx_kind="mod_sum_prod_nc_k", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
    ]

    out = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}

            ref_hx_f = [r["n_fail"] for r in by_m["SingleObj_Hx"]]
            ref_hx_d = [r["div_sigs"] for r in by_m["SingleObj_Hx"]]
            ref_stl_f = [r["n_fail"] for r in by_m["Abl-HardMin-STL"]]
            ref_stl_d = [r["div_sigs"] for r in by_m["Abl-HardMin-STL"]]
            ref_rnd_f = [r["n_fail"] for r in by_m["Random"]]
            ref_rnd_d = [r["div_sigs"] for r in by_m["Random"]]

            print(f"\n==================== EXP 11 (Final Paper Unified): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':17s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail (mean±sd)':>14s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'Cell/16':>7s} | {'Top2%':>5s} | {'vs Hx (Fail/Div)':>26s}")
            tb_s = {}
            for sp in specs:
                ms = by_m[sp.name]
                fails = [r["n_fail"] for r in ms]
                divs = [r["div_sigs"] for r in ms]
                hit = 100.0 * float(np.mean([r["hit"] for r in ms]))
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean(fails))
                nf_sd = float(np.std(fails))
                div = float(np.mean(divs))
                div_sd = float(np.std(divs))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * float(np.mean([r["valid_rate"] for r in ms]))
                ccov = float(np.mean([r["cell_cov"] for r in ms]))
                fcov = float(np.mean([r["fail_cells"] for r in ms]))
                top2 = 100.0 * float(np.mean([r["top2_share"] for r in ms]))

                a12_hx, p_hx = mann_whitney_a12(fails, ref_hx_f)
                wp_hx = wilcoxon_paired_p(fails, ref_hx_f)
                a12_div, p_div = mann_whitney_a12(divs, ref_hx_d)
                wp_div = wilcoxon_paired_p(divs, ref_hx_d)

                a12_stl, p_stl = mann_whitney_a12(fails, ref_stl_f)
                wp_stl = wilcoxon_paired_p(fails, ref_stl_f)
                a12_stld, p_stld = mann_whitney_a12(divs, ref_stl_d)
                wp_stld = wilcoxon_paired_p(divs, ref_stl_d)

                a12_rnd, p_rnd = mann_whitney_a12(fails, ref_rnd_f)
                wp_rnd = wilcoxon_paired_p(fails, ref_rnd_f)
                a12_rndd, p_rndd = mann_whitney_a12(divs, ref_rnd_d)
                wp_rndd = wilcoxon_paired_p(divs, ref_rnd_d)

                print(
                    f"  {sp.name:17s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} ± {nf_sd:5.2f} | "
                    f"{div:6.2f} | {aucf:6.2f} | {val:5.1f} | {ccov:4.1f}/16 | {top2:5.1f} | "
                    f"F:{a12_hx:.2f}(wp={wp_hx:.2f}) D:{a12_div:.2f}(wp={wp_div:.2f})"
                )
                tb_s[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "n_fail_std": nf_sd,
                    "div_sigs": div, "div_sigs_std": div_sd,
                    "auc_fail": aucf, "valid_rate": val,
                    "cell_cov": ccov, "fail_cells": fcov, "top2_share": top2,
                    "vs_hx_fail": {"a12": a12_hx, "p": p_hx, "wp": wp_hx},
                    "vs_hx_div": {"a12": a12_div, "p": p_div, "wp": wp_div},
                    "vs_stl_fail": {"a12": a12_stl, "p": p_stl, "wp": wp_stl},
                    "vs_stl_div": {"a12": a12_stld, "p": p_stld, "wp": wp_stld},
                    "vs_rnd_fail": {"a12": a12_rnd, "p": p_rnd, "wp": wp_rnd},
                    "vs_rnd_div": {"a12": a12_rndd, "p": p_rndd, "wp": wp_rndd},
                }
            out[tb] = tb_s

    print("\n==================== EXP 11 OVERALL SUMMARY (Mean across 6 Unmodified Stacks, N=30) ====================")
    print(f"  {'Method':17s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'MeanSD':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'CellCov':>7s} | {'FailCell':>8s} | {'Top2%':>5s}")
    for sp in specs:
        m = sp.name
        mh = float(np.mean([out[tb][m]["hit"] for tb in testbeds]))
        mt = float(np.mean([out[tb][m]["ttff"] for tb in testbeds]))
        mf = float(np.mean([out[tb][m]["n_fail"] for tb in testbeds]))
        msd = float(np.mean([out[tb][m]["n_fail_std"] for tb in testbeds]))
        md = float(np.mean([out[tb][m]["div_sigs"] for tb in testbeds]))
        ma = float(np.mean([out[tb][m]["auc_fail"] for tb in testbeds]))
        mv = float(np.mean([out[tb][m]["valid_rate"] for tb in testbeds]))
        mc = float(np.mean([out[tb][m]["cell_cov"] for tb in testbeds]))
        mfc = float(np.mean([out[tb][m]["fail_cells"] for tb in testbeds]))
        mt2 = float(np.mean([out[tb][m]["top2_share"] for tb in testbeds]))
        print(f"  {m:17s} | {mh:5.1f} | {mt:5.1f} | {mf:6.2f} | {msd:6.2f} | {md:6.2f} | {ma:6.2f} | {mv:5.1f} | {mc:4.1f}/16 | {mfc:5.2f}/16 | {mt2:5.1f}")

    (ROOT / "exp11_final_paper_unified.json").write_text(json.dumps(out, indent=2))
    print(f"\nSaved Exp 11 in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
