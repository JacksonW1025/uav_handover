#!/usr/bin/env python3
"""
Exp 12: FINAL SEALED CRAZYFLIE BENCHMARK (100% mirror-symmetric with FINAL_PX4_SEALED_REPORT.md).
Main sealed method: Ours = SingleObj_HxNC (LHS8 + H_mod_sum_prod + rank_K(e_late) + AdaptiveMomentum + lin025 + fail_policy=keep).
Includes unified Mech (stage x first-breach channel), Mech(dom), SA-TaLiRo (TwinValid & PureSingle),
Random, SaFUZZ-Style, NoTwin-StateOnly, Abl-HardMin-STL, SingleObj_Hx, and ICov2_HxNC.
6 official unmodified stacks x N=30 paired seeds x B=80 budget x 9 arms = 129,600 twin rollouts.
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
        FuzzerSpec("Ours_HxNC",          mode="guided",           bu_kind="none", hx_kind="mod_sum_prod_nc_k", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SA-TaLiRo(Twin)",    mode="sa_taliro",        bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SA-TaLiRo(NoTwin)",  mode="sa_taliro_notwin", bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("Random-Uniform",     mode="random",           bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SaFUZZ-Style",       mode="safuzz",           bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("NoTwin-StateOnly",   mode="notwin_state",     bu_kind="none", hx_kind="none",              fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("Abl-HardMin-STL",    mode="guided",           bu_kind="none", hx_kind="draft_lam05",       fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("SingleObj_Hx",       mode="guided",           bu_kind="none", hx_kind="mod_sum_prod",      fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
        FuzzerSpec("ICov2_HxNC",         mode="qd_icov2",         bu_kind="none", hx_kind="mod_sum_prod_nc_k", fuse_kind="hx_only", mut_kind=mut, decay_kind=dec, init_mode="lhs8", pure_mom=True),
    ]

    out = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}

            ours_f = [r["n_fail"] for r in by_m["Ours_HxNC"]]
            ours_m = [r["mech"] for r in by_m["Ours_HxNC"]]
            ours_d = [r["div_sigs"] for r in by_m["Ours_HxNC"]]

            print(f"\n==================== EXP 12 (FINAL CF SEALED): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'FAIL (mean±sd)':>14s} | {'Mech(m/u)':>9s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'FP':>4s} | {'Ours vs Arm (FAIL A12/p/wp · Mech A12/wp)':>42s}")
            tb_s = {}
            for sp in specs:
                ms = by_m[sp.name]
                fails = [r["n_fail"] for r in ms]
                mechs = [r["mech"] for r in ms]
                mechs_dom = [r["mech_dom"] for r in ms]
                divs = [r["div_sigs"] for r in ms]
                union_mechs = sorted({m for r in ms for m in r["mech_set"]})

                hit = 100.0 * float(np.mean([r["hit"] for r in ms]))
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean(fails))
                nf_sd = float(np.std(fails))
                mm = float(np.mean(mechs))
                mmd = float(np.mean(mechs_dom))
                mu = len(union_mechs)
                div = float(np.mean(divs))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * float(np.mean([r["valid_rate"] for r in ms]))
                ccov = float(np.mean([r["cell_cov"] for r in ms]))
                fcov = float(np.mean([r["fail_cells"] for r in ms]))
                top2 = 100.0 * float(np.mean([r["top2_share"] for r in ms]))
                fp_sum = int(sum(r["single_run_fp"] for r in ms))

                # Ours vs this arm (>0.5 means Ours is better)
                a12_f, p_f = mann_whitney_a12(ours_f, fails)
                wp_f = wilcoxon_paired_p(ours_f, fails)
                a12_m, p_m = mann_whitney_a12(ours_m, mechs)
                wp_m = wilcoxon_paired_p(ours_m, mechs)
                a12_d, p_d = mann_whitney_a12(ours_d, divs)
                wp_d = wilcoxon_paired_p(ours_d, divs)

                cmp_str = "—" if sp.name == "Ours_HxNC" else f"F:{a12_f:.2f}/{p_f:.2f}/{wp_f:.2f} · M:{a12_m:.2f}/{wp_m:.2f}"
                print(
                    f"  {sp.name:18s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} ± {nf_sd:5.2f} | "
                    f"{mm:4.2f}/{mu:2d}  | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | {fp_sum:4d} | {cmp_str:>42s}"
                )
                tb_s[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "n_fail_std": nf_sd,
                    "mech_mean": mm, "mech_dom_mean": mmd, "mech_union": mu, "mech_union_list": union_mechs,
                    "div_sigs": div, "auc_fail": aucf, "valid_rate": val,
                    "cell_cov": ccov, "fail_cells": fcov, "top2_share": top2,
                    "single_run_fp_total": fp_sum,
                    "ours_vs_fail": {"a12": a12_f, "p": p_f, "wp": wp_f},
                    "ours_vs_mech": {"a12": a12_m, "p": p_m, "wp": wp_m},
                    "ours_vs_div": {"a12": a12_d, "p": p_d, "wp": wp_d},
                }
            out[tb] = tb_s

    print("\n==================== EXP 12 FINAL SEALED SUMMARY (Mean across 6 Unmodified CF Stacks, N=30) ====================")
    print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'FAIL':>6s} | {'MeanSD':>6s} | {'Mech':>5s} | {'MechD':>5s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'FailC':>5s} | {'Top2%':>5s}")
    for sp in specs:
        m = sp.name
        mh = float(np.mean([out[tb][m]["hit"] for tb in testbeds]))
        mt = float(np.mean([out[tb][m]["ttff"] for tb in testbeds]))
        mf = float(np.mean([out[tb][m]["n_fail"] for tb in testbeds]))
        msd = float(np.mean([out[tb][m]["n_fail_std"] for tb in testbeds]))
        mm = float(np.mean([out[tb][m]["mech_mean"] for tb in testbeds]))
        mmd = float(np.mean([out[tb][m]["mech_dom_mean"] for tb in testbeds]))
        md = float(np.mean([out[tb][m]["div_sigs"] for tb in testbeds]))
        ma = float(np.mean([out[tb][m]["auc_fail"] for tb in testbeds]))
        mv = float(np.mean([out[tb][m]["valid_rate"] for tb in testbeds]))
        mfc = float(np.mean([out[tb][m]["fail_cells"] for tb in testbeds]))
        mt2 = float(np.mean([out[tb][m]["top2_share"] for tb in testbeds]))
        print(f"  {m:18s} | {mh:5.1f} | {mt:5.1f} | {mf:6.2f} | {msd:6.2f} | {mm:5.2f} | {mmd:5.2f} | {md:6.2f} | {ma:6.2f} | {mv:5.1f} | {mfc:5.2f} | {mt2:5.1f}")

    (ROOT / "exp12_final_cf_sealed.json").write_text(json.dumps(out, indent=2))
    print(f"\nSaved Exp 12 FINAL SEALED in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
