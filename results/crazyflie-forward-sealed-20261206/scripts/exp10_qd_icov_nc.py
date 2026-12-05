#!/usr/bin/env python3
"""
Exp 10: Physical Handover Interface Coverage Map (16-cell QD) x Post-Switch Twin
Non-Contraction (nc_tail) Fuzzing — Full 7-Arm Ablation on 5 Unmodified Crazyflie Stacks.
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
        FuzzerSpec("Random",          mode="random",  bu_kind="none", hx_kind="none",            fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("SingleObj_Hx",    mode="guided",  bu_kind="none", hx_kind="mod_sum_prod",    fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("SingleObj_HxNC",  mode="guided",  bu_kind="none", hx_kind="mod_sum_prod_nc", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("ICov_Hx",         mode="qd_icov", bu_kind="none", hx_kind="mod_sum_prod",    fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("ICov_HxNC_LHS8",  mode="qd_icov", bu_kind="none", hx_kind="mod_sum_prod_nc", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("B3_SingleObj_Hx", mode="guided",  bu_kind="none", hx_kind="mod_sum_prod",    fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="benign3", pure_mom=True),
        FuzzerSpec("ICov_HxNC_B3",    mode="qd_icov", bu_kind="none", hx_kind="mod_sum_prod_nc", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="benign3", pure_mom=True),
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
            ref_b3_f = [r["n_fail"] for r in by_m["B3_SingleObj_Hx"]]
            ref_b3_d = [r["div_sigs"] for r in by_m["B3_SingleObj_Hx"]]
            ref_rnd_f = [r["n_fail"] for r in by_m["Random"]]
            ref_rnd_d = [r["div_sigs"] for r in by_m["Random"]]

            print(f"\n==================== EXP 10 (QD ICov x NC): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':16s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail (mean±sd)':>14s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'Cell/16':>7s} | {'vs Hx (Fail A12/p/wp)':>22s} | {'vs Hx (Div A12/wp)':>18s}")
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

                # Compare LHS arms vs SingleObj_Hx, Benign3 arms vs B3_SingleObj_Hx
                rf = ref_b3_f if sp.init_mode == "benign3" else ref_hx_f
                rd = ref_b3_d if sp.init_mode == "benign3" else ref_hx_d
                a12_hx, p_hx = mann_whitney_a12(fails, rf)
                wp_hx = wilcoxon_paired_p(fails, rf)
                a12_div, p_div = mann_whitney_a12(divs, rd)
                wp_div = wilcoxon_paired_p(divs, rd)

                a12_rnd, p_rnd = mann_whitney_a12(fails, ref_rnd_f)
                wp_rnd = wilcoxon_paired_p(fails, ref_rnd_f)
                a12_rdiv, p_rdiv = mann_whitney_a12(divs, ref_rnd_d)
                wp_rdiv = wilcoxon_paired_p(divs, ref_rnd_d)

                print(
                    f"  {sp.name:16s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} ± {nf_sd:5.2f} | "
                    f"{div:6.2f} | {aucf:6.2f} | {val:5.1f} | {ccov:4.1f}/16 | "
                    f"A12={a12_hx:.2f} p={p_hx:.2f} wp={wp_hx:.2f} | A12={a12_div:.2f} wp={wp_div:.2f}"
                )
                tb_s[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "n_fail_std": nf_sd,
                    "div_sigs": div, "div_sigs_std": div_sd,
                    "auc_fail": aucf, "valid_rate": val,
                    "cell_cov": ccov, "fail_cells": fcov,
                    "vs_hx_fail": {"a12": a12_hx, "p": p_hx, "wp": wp_hx},
                    "vs_hx_div": {"a12": a12_div, "p": p_div, "wp": wp_div},
                    "vs_rnd_fail": {"a12": a12_rnd, "p": p_rnd, "wp": wp_rnd},
                    "vs_rnd_div": {"a12": a12_rdiv, "p": p_rdiv, "wp": wp_rdiv},
                }
            out[tb] = tb_s

    print("\n==================== EXP 10 OVERALL SUMMARY (Mean across 5 Testbeds) ====================")
    print(f"  {'Method':16s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'MeanSD':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'CellCov':>7s} | {'FailCell':>8s}")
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
        print(f"  {m:16s} | {mh:5.1f} | {mt:5.1f} | {mf:6.2f} | {msd:6.2f} | {md:6.2f} | {ma:6.2f} | {mv:5.1f} | {mc:4.1f}/16 | {mfc:5.2f}/16")

    (ROOT / "exp10_qd_icov_nc.json").write_text(json.dumps(out, indent=2))
    print(f"\nSaved Exp 10 in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
