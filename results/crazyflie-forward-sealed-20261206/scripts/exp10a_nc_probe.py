#!/usr/bin/env python3
"""
Exp 10a: Fast offline probe of Post-Switch Twin Non-Contraction metrics (nc_tail, nc_ratio,
nc_pos_growth, e_reentry) + 16-cell Handover Interface Coverage Map across 5 Crazyflie stacks.
"""
from __future__ import annotations

import json
import math
import random
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from fuzz_core import TESTBEDS, get_bounds, init_worker_proc, get_worker, sample_uniform_cfg, _raw_hx_prod
from stats_utils import det_seed, mann_whitney_a12, rank_norm, spearman_corr

ROOT = Path("/Users/jacksonwang/Projects/flight-control-atlas/output/crazyflie-forward-fuzz-20261204")


def interface_cell(ev: dict, regime: str) -> int:
    """Zero-prior 16-cell Physical Handover Interface Descriptor Phi(c) in {0,1}^4."""
    bounds = get_bounds(regime)
    cfg = ev["cfg"]
    ent = ev["entry"]

    v_max = bounds["v1"][1]
    v_bin = 1 if ent["speed_3d"] >= 0.50 * v_max else 0

    dyn_bin = 1 if (ent["tilt_deg"] >= 0.15 * 47.0 or ent["omega_dps"] >= 0.15 * 500.0) else 0

    # Normalized external wind + airframe asymmetry magnitude relative to legal envelope
    w_max = math.sqrt(bounds["wx"][1] ** 2 + bounds["wy"][1] ** 2 + bounds["wz"][1] ** 2)
    g_max = math.sqrt(bounds["gx"][1] ** 2 + bounds["gy"][1] ** 2 + bounds["gz"][1] ** 2)
    w_norm = math.sqrt(cfg["wx"] ** 2 + cfg["wy"] ** 2 + cfg["wz"] ** 2) / max(w_max, 1e-6)
    g_norm = math.sqrt(cfg["gx"] ** 2 + cfg["gy"] ** 2 + cfg["gz"] ** 2) / max(g_max, 1e-6)
    m_lo, m_hi = bounds["mass_scale"]
    m_norm = abs(cfg["mass_scale"] - 1.0) / max(abs(m_hi - 1.0), abs(1.0 - m_lo), 1e-6)
    cx_norm = math.hypot(cfg["com_x_mm"], cfg["com_y_mm"]) / max(math.hypot(bounds["com_x_mm"][1], bounds["com_y_mm"][1]), 1e-6)
    ts_lo, ts_hi = bounds["thrust_scale"]
    ts_norm = abs(cfg["thrust_scale"] - 1.0) / max(abs(1.0 - ts_lo), abs(ts_hi - 1.0), 1e-6)
    env_asym = max(w_norm, g_norm, m_norm, cx_norm, ts_norm)
    asym_bin = 1 if (abs(ent["yaw_deg"]) >= 45.0 or env_asym >= 0.50) else 0

    k_bin = 1 if cfg["n_switches"] >= 2 else 0
    return (v_bin << 3) | (dyn_bin << 2) | (asym_bin << 1) | k_bin


def _eval_batch(args):
    tb, n_samples, seed = args
    stack_id, regime = TESTBEDS[tb]
    rng = random.Random(det_seed(seed, f"probe10a_{tb}"))
    w = get_worker()
    out = []
    for _ in range(n_samples):
        cfg = sample_uniform_cfg(rng, stack_id, regime)
        ev = w.eval(cfg)
        if ev["verdict"] != "INVALID":
            ev["cell"] = interface_cell(ev, regime)
        out.append(ev)
    return tb, out


def main():
    t0 = time.perf_counter()
    testbeds = ["CF_OrigMel_Calm", "CF_OrigMel_Full", "CF_PktPID_Calm", "CF_OrigPID_Sparse", "CF_OrigINDI_Calm"]
    n_per_worker = 50
    n_chunks = 8  # 400 samples per testbed -> 2000 total

    tasks = [(tb, n_per_worker, 100 + c) for tb in testbeds for c in range(n_chunks)]
    by_tb = {tb: [] for tb in testbeds}
    with ProcessPoolExecutor(max_workers=8, initializer=init_worker_proc) as ex:
        for tb, evs in ex.map(_eval_batch, tasks):
            by_tb[tb].extend(evs)

    summary = {}
    for tb in testbeds:
        evs = by_tb[tb]
        valid = [e for e in evs if e["verdict"] != "INVALID"]
        passes = [e for e in valid if e["verdict"] == "PASS"]
        fails = [e for e in valid if e["verdict"] == "FAILURE"]

        # Check 16-cell interface coverage and failure spread
        cell_tot = [0] * 16
        cell_fail = [0] * 16
        for e in valid:
            c = e["cell"]
            cell_tot[c] += 1
            if e["verdict"] == "FAILURE":
                cell_fail[c] += 1
        cov_cells = sum(1 for x in cell_tot if x > 0)
        fail_cells = sum(1 for x in cell_fail if x > 0)

        print(f"\n=== {tb}: N={len(evs)}, Valid={len(valid)} ({100*len(valid)/len(evs):.1f}%), Fail={len(fails)} ({100*len(fails)/max(1,len(valid)):.1f}%), CellsCov={cov_cells}/16, FailCells={fail_cells}/16 ===")
        if len(passes) < 10:
            continue

        def get_sigs(pool):
            hx = [_raw_hx_prod(e) for e in pool]
            tail = [e["nc"]["nc_tail"] for e in pool]
            ratio = [e["nc"]["nc_ratio"] for e in pool]
            pg = [e["nc"]["nc_pos_growth"] for e in pool]
            reent = [e["nc"]["e_reentry"] for e in pool]
            rhx = rank_norm(hx)
            rtail = rank_norm(tail)
            rratio = rank_norm(ratio)
            rpg = rank_norm(pg)
            r_nc_tr = [0.5 * rtail[i] + 0.5 * rratio[i] for i in range(len(pool))]
            r_nc_tp = [0.5 * rtail[i] + 0.5 * rpg[i] for i in range(len(pool))]
            r_nc_all = [(rtail[i] + rratio[i] + rpg[i]) / 3.0 for i in range(len(pool))]
            return {
                "H_mod_sum_prod": hx,
                "nc_tail": tail,
                "nc_ratio": ratio,
                "nc_pos_growth": pg,
                "e_reentry": reent,
                "Rank(Hx+nc_tail)": [0.5 * rhx[i] + 0.5 * rtail[i] for i in range(len(pool))],
                "Rank(Hx+nc_ratio)": [0.5 * rhx[i] + 0.5 * rratio[i] for i in range(len(pool))],
                "Rank(Hx+nc_pos_g)": [0.5 * rhx[i] + 0.5 * rpg[i] for i in range(len(pool))],
                "Rank(Hx+tail&pg)": [0.5 * rhx[i] + 0.5 * r_nc_tp[i] for i in range(len(pool))],
                "Rank(Hx+tail&rat)": [0.5 * rhx[i] + 0.5 * r_nc_tr[i] for i in range(len(pool))],
                "Rank(Hx+all3_nc)": [0.5 * rhx[i] + 0.5 * r_nc_all[i] for i in range(len(pool))],
            }

        sv = get_sigs(valid)
        sp_p = get_sigs(passes)
        neg_rn_v = np.asarray([-e["handover"]["rho_6dof"] for e in valid])
        neg_rn_p = np.asarray([-e["handover"]["rho_6dof"] for e in passes])
        hx_p = np.asarray(sp_p["H_mod_sum_prod"])
        is_fail = [e["verdict"] == "FAILURE" for e in valid]

        tb_res = {"n_valid": len(valid), "n_fail": len(fails), "cov_cells": cov_cells, "fail_cells": fail_cells, "sigs": {}}
        print(f"  {'Signal':20s} | {'AUROC_F':>7s} | {'sp_val_rn':>9s} | {'sp_pass_rn':>10s} | {'sp_pass_Hx':>10s}")
        for k in sv:
            arr_v = np.asarray(sv[k])
            arr_p = np.asarray(sp_p[k])
            if fails:
                f_vals = [sv[k][i] for i in range(len(valid)) if is_fail[i]]
                p_vals = [sv[k][i] for i in range(len(valid)) if not is_fail[i]]
                auroc, _ = mann_whitney_a12(f_vals, p_vals)
            else:
                auroc = float("nan")
            cv_rn = spearman_corr(arr_v, neg_rn_v)
            cp_rn = spearman_corr(arr_p, neg_rn_p)
            cp_hx = spearman_corr(arr_p, hx_p)
            print(f"  {k:20s} | {auroc:7.3f} | {cv_rn:+9.3f} | {cp_rn:+10.3f} | {cp_hx:+10.3f}")
            tb_res["sigs"][k] = {"auroc": auroc, "sp_val_rn": cv_rn, "sp_pass_rn": cp_rn, "sp_pass_hx": cp_hx}
        summary[tb] = tb_res

    (ROOT / "exp10a_nc_probe.json").write_text(json.dumps(summary, indent=2))
    print(f"\nDone probe in {time.perf_counter()-t0:.1f}s")


if __name__ == "__main__":
    main()
