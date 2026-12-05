#!/usr/bin/env python3
"""
Step 5: Definitive High-Power Paired Validation Benchmark (N=30 seeds, B=80) across
ALL 6 Unmodified Crazyflie Testbeds (Full + Sparse + Calm 5-7% indoor regimes).
Compares the finalized forward method against Random, SaFUZZ-Style, NoTwin-StateOnly,
Pre-Polishing Draft-BuHx, and strict apples-to-apples Ablations (Bu-Only, Hx-Only).
"""
from __future__ import annotations

import json
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import List

import numpy as np

from fuzz_core import FuzzerSpec, WorkerClient, init_worker_proc, make_benign_seeds, run_fuzz_trial
from stats_utils import mann_whitney_a12, wilcoxon_paired_p

ROOT = Path("/Users/jacksonwang/Projects/flight-control-atlas/output/crazyflie-forward-fuzz-20261204")


def _run_one(args):
    tb, spec, seed, budget = args
    return run_fuzz_trial(tb, spec, seed, budget)


def main():
    t0 = time.perf_counter()

    # Quick out-of-the-box sanity check on stack=5 (default firmware rlt.motor_warmup=1)
    wc = WorkerClient()
    oob_res = wc.eval(make_benign_seeds(5)[0])
    wc.close()
    print(f"[Out-of-the-box Crazyflie default stack=5 benign seed #1] verdict={oob_res['verdict']} "
          f"rho_C={oob_res['classic']['rho_6dof']:+.3f} rho_N={oob_res['handover']['rho_6dof']:+.3f} "
          f"max_dz_down={oob_res['handover']['max_dz_down']:.3f}m (TTFF=1)")

    testbeds = [
        "CF_OrigMel_Full",
        "CF_OrigINDI_Full",
        "CF_OrigMel_Sparse",
        "CF_PktPID_Calm",
        "CF_OrigPID_Calm",
        "CF_OrigINDI_Calm",
    ]
    n_seeds = 30
    budget = 80

    bu_win = "maxsw_twin_tvdiff"
    hx_win = "mod_sum_deg"
    fuse_win = "sg_boost_75"
    mut_win = "adaptive_momentum"
    dec_win = "lin025"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("Random",             mode="random"),
        FuzzerSpec("SaFUZZ-Style",       mode="safuzz",       mut_kind=mut_win),
        FuzzerSpec("NoTwin-StateOnly",   mode="notwin_state", mut_kind=mut_win, decay_kind=dec_win, init_mode="lhs8"),
        FuzzerSpec("Draft-BuHx(old)",    mode="guided", bu_kind="draft_100", hx_kind="draft_lam05", fuse_kind="fixed_35_65", mut_kind="block_4dim", decay_kind="lin050", init_mode="benign3"),
        FuzzerSpec("Abl-Hx-Only(B3)",    mode="guided", bu_kind="none",      hx_kind=hx_win,        fuse_kind="hx_only",     mut_kind=mut_win,      decay_kind=dec_win, init_mode="benign3"),
        FuzzerSpec("Ours-B3(Polished)",  mode="guided", bu_kind=bu_win,      hx_kind=hx_win,        fuse_kind=fuse_win,      mut_kind=mut_win,      decay_kind=dec_win, init_mode="benign3"),
        FuzzerSpec("Abl-Bu-Only(LHS8)",  mode="guided", bu_kind=bu_win,      hx_kind="none",        fuse_kind="bu_only",     mut_kind=mut_win,      decay_kind=dec_win, init_mode="lhs8"),
        FuzzerSpec("Abl-Hx-Only(LHS8)",  mode="guided", bu_kind="none",      hx_kind=hx_win,        fuse_kind="hx_only",     mut_kind=mut_win,      decay_kind=dec_win, init_mode="lhs8"),
        FuzzerSpec("Ours-LHS8(Full)",    mode="guided", bu_kind=bu_win,      hx_kind=hx_win,        fuse_kind=fuse_win,      mut_kind=mut_win,      decay_kind=dec_win, init_mode="lhs8"),
    ]

    results_all = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            ours_f = [r["n_fail"] for r in by_m["Ours-LHS8(Full)"]]
            ours_d = [r["div_sigs"] for r in by_m["Ours-LHS8(Full)"]]
            ours_t = [-r["ttff"] for r in by_m["Ours-LHS8(Full)"]]

            print(f"\n==================== FINAL VALIDATION (N={n_seeds}, B={budget}): {tb} ({time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':19s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'Ours-LHS8 vs M (Fail / Div / TTFF)':>36s}")
            tb_sum = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                aucd = float(np.mean([r["auc_div"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])

                a12_f, p_f = mann_whitney_a12(ours_f, [r["n_fail"] for r in ms])
                wp_f = wilcoxon_paired_p(ours_f, [r["n_fail"] for r in ms])
                a12_d, p_d = mann_whitney_a12(ours_d, [r["div_sigs"] for r in ms])
                a12_t, p_t = mann_whitney_a12(ours_t, [-r["ttff"] for r in ms])
                cmp_str = "--" if sp.name == "Ours-LHS8(Full)" else f"F:{a12_f:.2f}(p={p_f:.3f},wp={wp_f:.3f}) D:{a12_d:.2f} T:{a12_t:.2f}"
                print(f"  {sp.name:19s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | {cmp_str}")
                tb_sum[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "auc_div": aucd, "valid_rate": val,
                    "ours_vs_a12_fail": a12_f, "ours_vs_p_fail": p_f, "ours_vs_wp_fail": wp_f,
                    "ours_vs_a12_div": a12_d, "ours_vs_p_div": p_d,
                    "ours_vs_a12_ttff": a12_t, "ours_vs_p_ttff": p_t,
                }
            # Also report paired Ours-B3 vs Abl-Hx-Only(B3) directly!
            b3_o = [r["n_fail"] for r in by_m["Ours-B3(Polished)"]]
            b3_h = [r["n_fail"] for r in by_m["Abl-Hx-Only(B3)"]]
            b3_a12, b3_p = mann_whitney_a12(b3_o, b3_h)
            b3_wp = wilcoxon_paired_p(b3_o, b3_h)
            b3_t_a12, b3_t_p = mann_whitney_a12([-r["ttff"] for r in by_m["Ours-B3(Polished)"]], [-r["ttff"] for r in by_m["Abl-Hx-Only(B3)"]])
            print(f"    -> Direct B3 Pair Check [Ours-B3 vs Abl-Hx-Only(B3)]: Fail A12={b3_a12:.2f}(p={b3_p:.3f},wp={b3_wp:.3f}) | TTFF A12={b3_t_a12:.2f}(p={b3_t_p:.3f})")
            tb_sum["_b3_ours_vs_hx"] = {"a12_f": b3_a12, "p_f": b3_p, "wp_f": b3_wp, "a12_t": b3_t_a12, "p_t": b3_t_p}
            results_all[tb] = tb_sum

    print("\n==================== FINAL VALIDATION OVERALL SUMMARY (Mean across 6 Testbeds, N=30x6=180 runs/method) ====================")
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

    out_path = ROOT / "exp5_final_validation.json"
    out_path.write_text(json.dumps({
        "config": {"bu": bu_win, "hx": hx_win, "fuse": fuse_win, "mut": mut_win, "decay": dec_win, "seeds": n_seeds, "budget": budget},
        "oob_default_check": {
            "verdict": oob_res["verdict"],
            "rho_C": oob_res["classic"]["rho_6dof"],
            "rho_N": oob_res["handover"]["rho_6dof"],
            "max_dz_down": oob_res["handover"]["max_dz_down"],
        },
        "results": results_all,
    }, indent=2))
    print(f"\nSaved Final Validation to {out_path} in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
