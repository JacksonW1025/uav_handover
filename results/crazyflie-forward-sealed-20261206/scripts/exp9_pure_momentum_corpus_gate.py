#!/usr/bin/env python3
"""
Exp 9: Validate Pure Non-Regressing Momentum + Dimensionless Corpus-Margin Gating
(clip(rho_min(P), 0, 0.35) and clip(rho_min(P)-0.20, 0, 0.35)) vs AGXThor's per-seed
exp(-H_x(c)/0.15) on Crazyflie with unified B_twin_L1(100ms, max_k) + H_mod_sum_prod.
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
    testbeds = ["CF_OrigMel_Calm", "CF_OrigMel_Full", "CF_PktPID_Calm", "CF_OrigINDI_Calm"]
    n_seeds = 25
    budget = 80
    hx = "mod_sum_prod"
    bu = "maxsw_twin_l1_100"
    mut = "adaptive_momentum"
    dec = "lin025"

    specs: List[FuzzerSpec] = [
        FuzzerSpec("B3_Hx_Prod",       mode="guided", bu_kind="none", hx_kind=hx, fuse_kind="hx_only",          mut_kind=mut, decay_kind=dec, init_mode="benign3", pure_mom=True),
        FuzzerSpec("B3_Corpus35_L1",   mode="guided", bu_kind=bu,     hx_kind=hx, fuse_kind="sg_corpus_35",     mut_kind=mut, decay_kind=dec, init_mode="benign3", pure_mom=True),
        FuzzerSpec("B3_CorpP20_L1",    mode="guided", bu_kind=bu,     hx_kind=hx, fuse_kind="sg_corpus_p20_35", mut_kind=mut, decay_kind=dec, init_mode="benign3", pure_mom=True),
        FuzzerSpec("B3_ExpHx_L1",      mode="guided", bu_kind=bu,     hx_kind=hx, fuse_kind="sg_exphx_35",      mut_kind=mut, decay_kind=dec, init_mode="benign3", pure_mom=True),
        FuzzerSpec("LHS8_Hx_Prod",     mode="guided", bu_kind="none", hx_kind=hx, fuse_kind="hx_only",          mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("LHS8_Corpus35_L1", mode="guided", bu_kind=bu,     hx_kind=hx, fuse_kind="sg_corpus_35",     mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
        FuzzerSpec("LHS8_CorpP20_L1",  mode="guided", bu_kind=bu,     hx_kind=hx, fuse_kind="sg_corpus_p20_35", mut_kind=mut, decay_kind=dec, init_mode="lhs8",    pure_mom=True),
    ]

    out = {}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb in testbeds:
            ts = time.perf_counter()
            tasks = [(tb, sp, s, budget) for sp in specs for s in range(1, n_seeds + 1)]
            rows = list(ex.map(_run_one, tasks))
            by_m = {sp.name: [r for r in rows if r["method"] == sp.name] for sp in specs}
            hx_b3 = [r["n_fail"] for r in by_m["B3_Hx_Prod"]]
            hx_lhs = [r["n_fail"] for r in by_m["LHS8_Hx_Prod"]]

            print(f"\n==================== EXP 9 (PureMom + CorpusGate): {tb} (N={n_seeds}, B={budget}, {time.perf_counter()-ts:.1f}s) ====================")
            print(f"  {'Method':18s} | {'Hit%':>5s} | {'TTFF':>5s} | {'Fail':>6s} | {'DivSig':>6s} | {'AUC_F':>6s} | {'Val%':>5s} | {'vs same-init Hx':>20s}")
            tb_s = {}
            for sp in specs:
                ms = by_m[sp.name]
                hit = 100.0 * np.mean([r["hit"] for r in ms])
                ttff = float(np.mean([r["ttff"] for r in ms]))
                nf = float(np.mean([r["n_fail"] for r in ms]))
                div = float(np.mean([r["div_sigs"] for r in ms]))
                aucf = float(np.mean([r["auc_fail"] for r in ms]))
                val = 100.0 * np.mean([r["valid_rate"] for r in ms])
                ref = hx_b3 if sp.init_mode == "benign3" else hx_lhs
                a12, p = mann_whitney_a12([r["n_fail"] for r in ms], ref)
                wp = wilcoxon_paired_p([r["n_fail"] for r in ms], ref)
                print(f"  {sp.name:18s} | {hit:5.1f} | {ttff:5.1f} | {nf:6.2f} | {div:6.2f} | {aucf:6.2f} | {val:5.1f} | A12={a12:.2f} p={p:.2f} wp={wp:.2f}")
                tb_s[sp.name] = {
                    "hit": hit, "ttff": ttff, "n_fail": nf, "div_sigs": div,
                    "auc_fail": aucf, "valid_rate": val, "a12": a12, "p": p, "wp": wp,
                }
            out[tb] = tb_s

    print("\n==================== EXP 9 OVERALL SUMMARY (Mean across 4 Testbeds) ====================")
    print(f"  {'Method':18s} | {'MeanHit%':>8s} | {'MeanTTFF':>8s} | {'MeanFail':>8s} | {'MeanDiv':>8s} | {'MeanAUCF':>8s} | {'MeanVal%':>8s}")
    for sp in specs:
        m = sp.name
        mh = float(np.mean([out[tb][m]["hit"] for tb in testbeds]))
        mt = float(np.mean([out[tb][m]["ttff"] for tb in testbeds]))
        mf = float(np.mean([out[tb][m]["n_fail"] for tb in testbeds]))
        md = float(np.mean([out[tb][m]["div_sigs"] for tb in testbeds]))
        ma = float(np.mean([out[tb][m]["auc_fail"] for tb in testbeds]))
        mv = float(np.mean([out[tb][m]["valid_rate"] for tb in testbeds]))
        print(f"  {m:18s} | {mh:8.1f} | {mt:8.1f} | {mf:8.2f} | {md:8.2f} | {ma:8.2f} | {mv:8.1f}")

    (ROOT / "exp9_pure_momentum_corpus_gate.json").write_text(json.dumps(out, indent=2))
    print(f"\nSaved Exp 9 in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
