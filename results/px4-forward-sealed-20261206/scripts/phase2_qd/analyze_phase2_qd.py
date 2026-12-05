#!/usr/bin/env python3
"""
Phase 2 Comprehensive 5-Arm x 5-Seed Statistical Analyzer (`ICov2-HxNC` vs ablations + reused `Random-Uniform`).

Reuses exact same-seed `Random-Uniform` trajectories from `px4_paper/` and applies the exact locked
`compute_interface_cell` (RMS asym_bin >= 0.55) and `compute_non_contraction_features` so all 5 arms
are compared 100% apple-to-apple on:
  - Hit%, TTFF (hit-only & censored), Mean+-Std FAILURE, Per-seed FAILURE
  - DivSig (mean+-std & 5-seed union), AUC_Fail, Valid%, Single-run FP rate
  - CellCov / 16 (mean+-std & union), FailCells / 16 (mean & union), Top-2 cell concentration %
  - Reverse-to-safety momentum rate, prefix jitter audit (|cmd_rel[0]| > 0.15s, max pre_dp), param audit
  - Exact nonparametric tests (Vargha-Delaney A12, exact two-sided Mann-Whitney p, exact paired Wilcoxon wp)
    against SingleObj_Hx AND Random-Uniform (and pairwise ablations).
"""

from __future__ import annotations

import argparse
import itertools
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS_DIR))

from common_env import PAPER_ROOT, PHASE2_QD_ROOT, scenario_schedule
from fuzzer_core import PHASE2_ALL_ARMS, PHASE2_GUIDED_ARMS, PHASE2_SEEDS
from oracle_and_extract import compute_interface_cell, compute_non_contraction_features


def _arm_slug(arm: str) -> str:
    return arm.lower().replace("-", "_").replace(" ", "_")


def vargha_delaney_a12(x: list[float], y: list[float]) -> float:
    nx, ny = len(x), len(y)
    if nx == 0 or ny == 0:
        return float("nan")
    wins = 0.0
    for xi in x:
        for yi in y:
            if xi > yi + 1e-12:
                wins += 1.0
            elif abs(xi - yi) <= 1e-12:
                wins += 0.5
    return wins / float(nx * ny)


def exact_mann_whitney_p(x: list[float], y: list[float]) -> float:
    vals = np.array(list(x) + list(y), dtype=np.float64)
    n1, n2 = len(x), len(y)
    n = n1 + n2
    if n1 == 0 or n2 == 0 or np.all(np.abs(vals - vals[0]) <= 1e-12):
        return 1.0
    order = np.argsort(vals, kind="mergesort")
    ranks = np.empty(n, dtype=np.float64)
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(vals[order[j + 1]] - vals[order[i]]) <= 1e-12:
            j += 1
        r = 0.5 * (i + j) + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = r
        i = j + 1
    obs_r1 = float(np.sum(ranks[:n1]))
    exp_r1 = n1 * (n + 1) / 2.0
    obs_dev = abs(obs_r1 - exp_r1)
    tot, ext = 0, 0
    for comb in itertools.combinations(range(n), n1):
        tot += 1
        if abs(float(np.sum(ranks[list(comb)])) - exp_r1) >= obs_dev - 1e-12:
            ext += 1
    return float(ext) / float(tot)


def exact_wilcoxon_p(x: list[float], y: list[float]) -> float:
    diffs = [float(xi) - float(yi) for xi, yi in zip(x, y) if abs(float(xi) - float(yi)) > 1e-12]
    m = len(diffs)
    if m == 0:
        return 1.0
    abs_d = np.abs(np.array(diffs, dtype=np.float64))
    order = np.argsort(abs_d, kind="mergesort")
    ranks = np.empty(m, dtype=np.float64)
    i = 0
    while i < m:
        j = i
        while j + 1 < m and abs(abs_d[order[j + 1]] - abs_d[order[i]]) <= 1e-12:
            j += 1
        r = 0.5 * (i + j) + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = r
        i = j + 1
    w_pos = float(sum(ranks[k] for k in range(m) if diffs[k] > 0))
    w_tot = float(np.sum(ranks))
    obs_dev = abs(w_pos - 0.5 * w_tot)
    tot = 1 << m
    ext = 0
    for mask in range(tot):
        wp = sum(float(ranks[k]) for k in range(m) if (mask >> k) & 1)
        if abs(wp - 0.5 * w_tot) >= obs_dev - 1e-12:
            ext += 1
    return float(ext) / float(tot)


def _load_reused_random_history(stack: str, seed: int) -> list[dict[str, Any]]:
    """Load px4_paper Random-Uniform checkpoint for `seed` and compute exact Phase 2 interface_cell from .npz."""
    camp_dir = PAPER_ROOT / stack / "campaigns" / f"random_uniform_s{seed}"
    ckpt = json.loads((camp_dir / "checkpoint.json").read_text(encoding="utf-8"))
    hist = []
    for h in ckpt["history"]:
        pid = h["pair_id"]
        jp = camp_dir / "json" / f"{pid}.json"
        npzp = camp_dir / "npz" / f"{pid}.npz"
        d = json.loads(jp.read_text(encoding="utf-8"))
        z = np.load(npzp)
        t = z["t_rel_s"].astype(np.float64)
        idx0 = int(np.argmin(np.abs(t)))
        ic = compute_interface_cell(
            stack=stack,
            scenario=d["scenario"],
            vel_entry=z["vel_N"][idx0].astype(np.float64),
            quat_entry=z["quat_N"][idx0].astype(np.float64),
            tilt_entry_deg=float(z["tilt_deg_N"][idx0]),
            omega_entry_rad_s=z["omega_N"][idx0].astype(np.float64),
        )
        sched = scenario_schedule(d["scenario"])
        t_nom = float(sched["tau_end_s"]) - float(d["timing"]["tau_sw1_act_s"])
        t_end_c = min(float(z["t_eval_end_N_s"][0]), float(z["t_eval_end_C_s"][0]))
        nc = compute_non_contraction_features(
            t, z["pos_N"].astype(np.float64), z["pos_C"].astype(np.float64),
            z["tilt_deg_N"].astype(np.float64), z["tilt_deg_C"].astype(np.float64),
            z["omega_N"].astype(np.float64), z["omega_C"].astype(np.float64),
            t_end_c, t_nom, bool(d["handover"].get("hard_failure", False)),
            [float(x) for x in z["switch_times_rel_s"]], int(d["scenario"]["k_switches"]),
        )
        rec = dict(h)
        rec["cell_id"] = int(ic["cell_id"])
        rec["cell_label"] = str(ic["cell_label"])
        rec["e_late"] = float(nc["e_late"])
        rec["nc_ratio"] = float(nc["nc_ratio"])
        rec["nc_pos_growth"] = float(nc["nc_pos_growth"])
        rec["is_shared_lhs"] = False
        hist.append(rec)
    return hist


def analyze_stack(stack: str) -> dict[str, Any]:
    stack_dir = PHASE2_QD_ROOT / stack
    stack_sum = json.loads((stack_dir / "phase2_stack_summary.json").read_text(encoding="utf-8"))
    budget = int(stack_sum["budget"])

    # Hygiene audit across all unique newly run Phase 2 JSONs
    all_jsons = sorted(stack_dir.rglob("json/*.json"))
    bad_params, runner_exc = 0, 0
    all_cmd0, all_pre_dp = [], []
    eps_global = {e: Counter() for e in ("0.03", "0.05", "0.10")}
    for jp in all_jsons:
        d = json.loads(jp.read_text(encoding="utf-8"))
        if d.get("runner_exception_invalid"):
            runner_exc += 1
        cr = d.get("timing", {}).get("switch_cmd_rel_s", [])
        if cr:
            all_cmd0.append(abs(float(cr[0])))
        pa = d.get("prefix_audit", {})
        if "max_dp_m" in pa:
            all_pre_dp.append(float(pa["max_dp_m"]))
        for ek, ev in d.get("oracle", {}).get("verdicts_by_eps", {}).items():
            if ek in eps_global:
                eps_global[ek][ev] += 1
        up = d.get("ulog_params_N", {})
        if stack == "mc_nn_control":
            if (
                abs(float(up.get("MC_NN_THRST_COEF", -1)) - 1.5) > 1e-4
                or abs(float(up.get("THR_MDL_FAC", -1)) - 0.8) > 1e-4
                or int(up.get("MC_NN_MANL_CTRL", -1)) != 0
            ):
                bad_params += 1
        else:
            if int(up.get("MC_RAPTOR_RSH", -1)) != 0 or int(up.get("MC_RAPTOR_ENABLE", -1)) != 1:
                bad_params += 1

    arm_reports: dict[str, Any] = {}
    forensics: dict[str, Any] = {}

    for arm in PHASE2_ALL_ARMS:
        seed_metrics = []
        cum_fail_curves = []
        min_rho_curves = []
        union_sigs: set[str] = set()
        union_cells: set[str] = set()
        union_fail_cells: set[str] = set()
        mod_counts = Counter()

        rev_safety, tot_pushes = 0, 0
        push_reasons = Counter()
        op_stats = defaultdict(lambda: {"n": 0, "fail": 0, "imp_rho": 0, "d_rho": []})

        for seed in PHASE2_SEEDS:
            if arm == "Random-Uniform":
                hist = _load_reused_random_history(stack, seed)
            else:
                ckpt = json.loads((stack_dir / "campaigns" / f"{_arm_slug(arm)}_s{seed}/checkpoint.json").read_text(encoding="utf-8"))
                hist = ckpt["history"]

            cf, mr = 0, float("inf")
            ttff, t05, t02 = None, None, None
            sigs: set[str] = set()
            cell_counts = Counter()
            fail_cell_counts = Counter()
            n_inv, sr_fail, sr_fp = 0, 0, 0
            cum_f, run_mr = [], []
            by_pid: dict[str, dict[str, Any]] = {}

            for h in hist:
                t = int(h["iter"])
                v = h["verdict"]
                if v == "INVALID":
                    n_inv += 1
                if h.get("single_run_fail"):
                    sr_fail += 1
                if h.get("single_run_fp_at_005"):
                    sr_fp += 1
                if v in ("PASS", "FAILURE"):
                    cl = str(h["cell_label"])
                    cell_counts[cl] += 1
                    union_cells.add(cl)
                    rn = float(h["rho_N"])
                    mr = min(mr, rn)
                    if t05 is None and rn < 0.50:
                        t05 = t
                    if t02 is None and rn < 0.20:
                        t02 = t
                if v == "FAILURE":
                    cf += 1
                    if ttff is None:
                        ttff = t
                    if h.get("failure_signature"):
                        sigs.add(h["failure_signature"])
                        union_sigs.add(h["failure_signature"])
                    fail_cell_counts[str(h["cell_label"])] += 1
                    union_fail_cells.add(str(h["cell_label"]))
                    mod_counts[h.get("dominant_modality_N", "hard")] += 1

                if arm in PHASE2_GUIDED_ARMS and not h.get("is_shared_lhs") and h.get("selection"):
                    par_id = h["selection"]["parent_pair_id"]
                    par = by_pid.get(par_id)
                    op = h["mutation"]["op"]
                    op_stats[op]["n"] += 1
                    if v == "FAILURE":
                        op_stats[op]["fail"] += 1
                    if par is not None:
                        if float(h["rho_N"]) < float(par["rho_N"]) - 1e-6:
                            op_stats[op]["imp_rho"] += 1
                        op_stats[op]["d_rho"].append(float(h["rho_N"]) - float(par["rho_N"]))
                        if h.get("momentum_pushed"):
                            tot_pushes += 1
                            push_reasons[h["momentum_reason"]] += 1
                            if float(h["H_x"]) < float(par["H_x"]) - 1e-9 and float(h["rho_N"]) > float(par["rho_N"]) + 0.05:
                                rev_safety += 1
                by_pid[h["pair_id"]] = h
                cum_f.append(cf)
                run_mr.append(mr if math.isfinite(mr) else 1.0)

            n_valid = sum(cell_counts.values())
            top2_cnt = sum(c for _, c in cell_counts.most_common(2))
            top2_pct = 100.0 * top2_cnt / max(1, n_valid)

            seed_metrics.append({
                "seed": seed,
                "hit": cf > 0,
                "n_failure": cf,
                "n_invalid": n_inv,
                "valid_pct": 100.0 * (budget - n_inv) / float(budget),
                "ttff": ttff,
                "ttff_censored": ttff if ttff is not None else (budget + 1),
                "div_sig": len(sigs),
                "signatures": sorted(sigs),
                "auc_fail": float(sum(cum_f)),
                "cell_cov": len(cell_counts),
                "fail_cells": len(fail_cell_counts),
                "top2_share_pct": round(top2_pct, 1),
                "top3_cells": cell_counts.most_common(3),
                "t_below_050": t05,
                "t_below_020": t02,
                "final_min_rho_N": round(mr, 4) if math.isfinite(mr) else 1.0,
                "n_sr_fail": sr_fail,
                "n_sr_fp": sr_fp,
                "cum_fail_curve": cum_f,
                "min_rho_curve": [round(x, 4) for x in run_mr],
            })
            cum_fail_curves.append(cum_f)
            min_rho_curves.append(run_mr)

        hits = [m["hit"] for m in seed_metrics]
        th = [m["ttff"] for m in seed_metrics if m["ttff"] is not None]
        tc = [m["ttff_censored"] for m in seed_metrics]
        cfs = [m["n_failure"] for m in seed_metrics]
        divs = [m["div_sig"] for m in seed_metrics]
        aucs = [m["auc_fail"] for m in seed_metrics]
        ccovs = [m["cell_cov"] for m in seed_metrics]
        fcovs = [m["fail_cells"] for m in seed_metrics]
        top2s = [m["top2_share_pct"] for m in seed_metrics]
        vals = [m["valid_pct"] for m in seed_metrics]
        t05s = [m["t_below_050"] for m in seed_metrics if m["t_below_050"] is not None]
        t02s = [m["t_below_020"] for m in seed_metrics if m["t_below_020"] is not None]
        mrs = [m["final_min_rho_N"] for m in seed_metrics]
        tot_srf = sum(m["n_sr_fail"] for m in seed_metrics)
        tot_fp = sum(m["n_sr_fp"] for m in seed_metrics)

        arm_reports[arm] = {
            "hit_count": int(sum(hits)),
            "hit_pct": round(100.0 * sum(hits) / len(hits), 1),
            "ttff_hit_mean": round(float(np.mean(th)), 2) if th else None,
            "ttff_censored_mean": round(float(np.mean(tc)), 2),
            "n_failure_mean": round(float(np.mean(cfs)), 2),
            "n_failure_std": round(float(np.std(cfs, ddof=0)), 2),
            "n_failure_per_seed": cfs,
            "div_sig_mean": round(float(np.mean(divs)), 2),
            "div_sig_std": round(float(np.std(divs, ddof=0)), 2),
            "div_sig_union": len(union_sigs),
            "union_signatures": sorted(union_sigs),
            "modality_counts": dict(mod_counts),
            "auc_fail_mean": round(float(np.mean(aucs)), 2),
            "auc_fail_std": round(float(np.std(aucs, ddof=0)), 2),
            "cell_cov_mean": round(float(np.mean(ccovs)), 2),
            "cell_cov_std": round(float(np.std(ccovs, ddof=0)), 2),
            "cell_cov_per_seed": ccovs,
            "cell_cov_union": len(union_cells),
            "fail_cells_mean": round(float(np.mean(fcovs)), 2),
            "fail_cells_union": len(union_fail_cells),
            "top2_share_mean_pct": round(float(np.mean(top2s)), 1),
            "valid_pct": round(float(np.mean(vals)), 2),
            "single_run_fail_total": int(tot_srf),
            "single_run_fp_total": int(tot_fp),
            "escape": {
                "t_below_050_mean": round(float(np.mean(t05s)), 2) if t05s else None,
                "t_below_020_mean": round(float(np.mean(t02s)), 2) if t02s else None,
                "hit_below_020": f"{len(t02s)}/{len(PHASE2_SEEDS)}",
                "final_min_rho_N_mean": round(float(np.mean(mrs)), 4),
                "final_min_rho_N_per_seed": mrs,
                "mean_cum_fail_curve": [round(float(x), 3) for x in np.mean(np.array(cum_fail_curves, dtype=np.float64), axis=0)],
                "mean_min_rho_curve": [round(float(x), 4) for x in np.mean(np.array(min_rho_curves, dtype=np.float64), axis=0)],
            },
            "per_seed": seed_metrics,
        }
        if arm in PHASE2_GUIDED_ARMS:
            ops_clean = {
                k: {
                    "n": st["n"],
                    "fail": st["fail"],
                    "fail_rate_pct": round(100.0 * st["fail"] / max(1, st["n"]), 1),
                    "imp_rho_pct": round(100.0 * st["imp_rho"] / max(1, st["n"]), 1),
                    "mean_d_rho": round(float(np.mean(st["d_rho"])), 4) if st["d_rho"] else 0.0,
                }
                for k, st in op_stats.items()
            }
            forensics[arm] = {
                "rev_safety_pushes": rev_safety,
                "tot_pushes": tot_pushes,
                "rev_safety_pct": round(100.0 * rev_safety / max(1, tot_pushes), 1),
                "push_reasons": dict(push_reasons),
                "op_stats": ops_clean,
            }

    # Exact nonparametric tests against SingleObj_Hx, Random-Uniform, and component ablations
    comparisons = [
        ("ICov2_HxNC", "SingleObj_Hx"),
        ("ICov2_HxNC", "Random-Uniform"),
        ("ICov2_HxNC", "SingleObj_HxNC"),
        ("ICov2_HxNC", "ICov2_Hx"),
        ("ICov2_Hx", "SingleObj_Hx"),
        ("SingleObj_HxNC", "SingleObj_Hx"),
        ("ICov2_Hx", "Random-Uniform"),
        ("SingleObj_Hx", "Random-Uniform"),
    ]
    stat_tests: dict[str, Any] = {}
    for a1, a2 in comparisons:
        m1, m2 = arm_reports[a1]["per_seed"], arm_reports[a2]["per_seed"]
        key = f"{a1}_vs_{a2}"
        stat_tests[key] = {}
        for mname, fn in [
            ("n_failure", lambda m: float(m["n_failure"])),
            ("auc_fail", lambda m: float(m["auc_fail"])),
            ("div_sig", lambda m: float(m["div_sig"])),
            ("cell_cov", lambda m: float(m["cell_cov"])),
            ("fail_cells", lambda m: float(m["fail_cells"])),
            ("neg_ttff_cens", lambda m: -float(m["ttff_censored"])),
        ]:
            x = [fn(r) for r in m1]
            y = [fn(r) for r in m2]
            stat_tests[key][mname] = {
                "A12": round(vargha_delaney_a12(x, y), 4),
                "mw_p": round(exact_mann_whitney_p(x, y), 4),
                "wilcoxon_wp": round(exact_wilcoxon_p(x, y), 4),
            }

    return {
        "stack": stack,
        "budget": budget,
        "total_wall_min": stack_sum["total_wall_min"],
        "hygiene": {
            "n_unique_jsons": len(all_jsons),
            "runner_exceptions": runner_exc,
            "bad_params": bad_params,
            "cmd_rel_0_gt_015s": int(sum(x > 0.15 for x in all_cmd0)),
            "cmd_rel_0_p95_s": round(float(np.percentile(all_cmd0, 95)), 4) if all_cmd0 else None,
            "cmd_rel_0_max_s": round(float(np.max(all_cmd0)), 4) if all_cmd0 else None,
            "pre_dp_median_m": round(float(np.median(all_pre_dp)), 4) if all_pre_dp else None,
            "pre_dp_p95_m": round(float(np.percentile(all_pre_dp, 95)), 4) if all_pre_dp else None,
            "pre_dp_max_m": round(float(np.max(all_pre_dp)), 4) if all_pre_dp else None,
            "eps_global": {k: dict(v) for k, v in eps_global.items()},
        },
        "arms": arm_reports,
        "forensics": forensics,
        "stat_tests": stat_tests,
    }


def print_stack_report(rep: dict[str, Any]) -> None:
    st, hy = rep["stack"], rep["hygiene"]
    print(f"\n==================== PHASE 2 QD+NC ANALYSIS: {st} (5 seeds x N={rep['budget']}, {rep['total_wall_min']} min) ====================")
    print(
        f"Hygiene: n={hy['n_unique_jsons']} exc={hy['runner_exceptions']} bad_params={hy['bad_params']} | "
        f"|cmd_rel[0]|>0.15s={hy['cmd_rel_0_gt_015s']} (p95={hy['cmd_rel_0_p95_s']}s max={hy['cmd_rel_0_max_s']}s) | "
        f"pre_dp med={hy['pre_dp_median_m']}m p95={hy['pre_dp_p95_m']}m max={hy['pre_dp_max_m']}m"
    )
    print(f"{'Arm':15s} | {'Hit':4s} | {'TTFF(h/c)':9s} | {'Fail(m+-s)':12s} | {'PerSeed':18s} | {'Div(m/u)':8s} | {'AUC_F':12s} | {'Cells(m/u)':11s} | {'FCells':7s} | {'Top2%':6s} | {'Val%':5s}")
    for arm in PHASE2_ALL_ARMS:
        a = rep["arms"][arm]
        th = f"{a['ttff_hit_mean']:.1f}" if a["ttff_hit_mean"] is not None else "-"
        print(
            f"{arm:15s} | {a['hit_count']}/5  | {th:>4s}/{a['ttff_censored_mean']:<4.1f} | "
            f"{a['n_failure_mean']:5.2f}+-{a['n_failure_std']:<5.2f} | {str(a['n_failure_per_seed']):18s} | "
            f"{a['div_sig_mean']:4.2f}/{a['div_sig_union']:<3d} | {a['auc_fail_mean']:6.1f}+-{a['auc_fail_std']:<4.1f} | "
            f"{a['cell_cov_mean']:4.1f}/{a['cell_cov_union']:2d}/16 | {a['fail_cells_mean']:3.1f}/{a['fail_cells_union']:<3d} | "
            f"{a['top2_share_mean_pct']:5.1f}% | {a['valid_pct']:5.1f}"
        )
    print("\n--- Exact Nonparametric Tests (A12 / MW p / Paired Wilcoxon wp) ---")
    for comp, mt in rep["stat_tests"].items():
        nf, af, dv, cc, fc = mt["n_failure"], mt["auc_fail"], mt["div_sig"], mt["cell_cov"], mt["fail_cells"]
        print(
            f"  {comp:32s} | Fail: A12={nf['A12']:.3f} p={nf['mw_p']:.4f} wp={nf['wilcoxon_wp']:.4f} | "
            f"AUC: A12={af['A12']:.3f} wp={af['wilcoxon_wp']:.4f} | Div: A12={dv['A12']:.3f} wp={dv['wilcoxon_wp']:.4f} | "
            f"Cells: A12={cc['A12']:.3f} wp={cc['wilcoxon_wp']:.4f} | FCells: A12={fc['A12']:.3f} wp={fc['wilcoxon_wp']:.4f}"
        )
    print("\n--- Momentum Purity & Op Forensics ---")
    for arm in PHASE2_GUIDED_ARMS:
        f = rep["forensics"][arm]
        print(f"  {arm:15s} | rev_safety={f['rev_safety_pushes']}/{f['tot_pushes']} ({f['rev_safety_pct']}%) | push={f['push_reasons']} | ops={f['op_stats']}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stacks", nargs="+", default=["mc_nn_control", "mc_raptor"])
    args = ap.parse_args()
    out = {}
    for st in args.stacks:
        sp = PHASE2_QD_ROOT / st / "phase2_stack_summary.json"
        if not sp.exists():
            print(f"[SKIP] {sp} not ready yet")
            continue
        rep = analyze_stack(st)
        out[st] = rep
        print_stack_report(rep)
        (PHASE2_QD_ROOT / st / "phase2_stack_analysis.json").write_text(json.dumps(rep, indent=2), encoding="utf-8")
    if len(out) == 2:
        (PHASE2_QD_ROOT / "phase2_full_analysis.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
        print(f"\nSaved combined Phase 2 analysis -> {PHASE2_QD_ROOT / 'phase2_full_analysis.json'}")


if __name__ == "__main__":
    main()
