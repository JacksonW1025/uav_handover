#!/usr/bin/env python3
"""
Paper-Scale 5-Arm x 5-Seed Comprehensive Statistical Analyzer for PX4 `mc_nn_control` & `mc_raptor`.

Computes per-stack and cross-stack metrics:
  1. Per-arm summary across 5 paired seeds:
       Hit%, TTFF (hit-only mean/median & censored@(N+1)), Mean+-Std FAILURE, Per-seed FAILURE,
       DivSig (mean+-std & 5-seed union + signature list), AUC_Fail (mean+-std), Valid%,
       Single-run FP rate, eps sweep (0.03 / 0.05 / 0.10), prefix alignment audit
       (|cmd_rel[0]| > 0.15 s count, max |cmd_rel[0]|, median/p95 pre_dp), param audit.
  2. Large-inertia plateau escape curves (t = 1..N):
       mean cumulative FAILURE(t), mean running-min rho_N(t),
       steps to first rho_N < 0.50 and rho_N < 0.20, final mean min rho_N.
  3. Nonparametric Statistical Tests (Ours vs every baseline arm, AND Abl-Hx-Only vs Abl-HardMin-STL):
       - Vargha-Delaney A12 effect size (exact)
       - Two-sided Mann-Whitney U p-value (exact/scipy)
       - Paired two-sided Wilcoxon signed-rank wp-value (exact over 5 paired seeds!)
       Evaluated on: n_failure, AUC_Fail, DivSig, TTFF_censored, and final_min_rho_N (negated so higher=better).
  4. Guided-arm mechanistic forensics:
       override_Hx counts, momentum purity (reverse-to-safety rate), op hit rates, large-N signal correlations.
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

from common_env import PAPER_ROOT
from fuzzer_core import GUIDED_ARMS, PAPER_ARMS, PAPER_SEEDS, CorpusEntry, compute_hx_stl, compute_priority_scores


def _arm_slug(arm: str) -> str:
    return arm.lower().replace("-", "_").replace(" ", "_")


def vargha_delaney_a12(x: list[float], y: list[float]) -> float:
    """Exact Vargha-Delaney A12 = P(X > Y) + 0.5 * P(X == Y)."""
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
    """
    Exact two-sided permutation/rank-sum Mann-Whitney U p-value for small samples (n1, n2 <= 10),
    properly tie-aware via exact enumeration of all C(n1+n2, n1) assignments.
    """
    vals = np.array(list(x) + list(y), dtype=np.float64)
    n1, n2 = len(x), len(y)
    n = n1 + n2
    if n1 == 0 or n2 == 0 or np.all(np.abs(vals - vals[0]) <= 1e-12):
        return 1.0
    # Compute mid-ranks (1..n)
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
    tot = 0
    ext = 0
    for comb in itertools.combinations(range(n), n1):
        tot += 1
        r1 = float(np.sum(ranks[list(comb)]))
        if abs(r1 - exp_r1) >= obs_dev - 1e-12:
            ext += 1
    return float(ext) / float(tot)


def exact_wilcoxon_p(x: list[float], y: list[float]) -> float:
    """
    Exact two-sided paired Wilcoxon signed-rank p-value over non-zero differences d_i = x_i - y_i
    via exact 2^m sign-flip enumeration (tie-aware Pratt/Wilcoxon zero-drop convention).
    """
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
        wp = 0.0
        for k in range(m):
            if (mask >> k) & 1:
                wp += float(ranks[k])
        if abs(wp - 0.5 * w_tot) >= obs_dev - 1e-12:
            ext += 1
    return float(ext) / float(tot)


def analyze_stack(stack: str) -> dict[str, Any]:
    stack_dir = PAPER_ROOT / stack
    sum_path = stack_dir / "paper_stack_summary.json"
    stack_sum = json.loads(sum_path.read_text(encoding="utf-8"))
    budget = int(stack_sum["budget"])

    # Audit every unique JSON under this stack for firmware params & prefix alignment
    all_jsons = sorted(stack_dir.rglob("json/*.json"))
    bad_params = 0
    runner_exc = 0
    all_cmd0: list[float] = []
    all_pre_dp: list[float] = []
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

    for arm in PAPER_ARMS:
        seed_metrics = []
        cum_fail_curves = []
        min_rho_curves = []
        union_sigs: set[str] = set()
        mod_counts = Counter()

        n_guided = 0
        n_override = 0
        n_override_post020 = 0
        rev_safety = 0
        tot_pushes = 0
        push_reasons = Counter()
        op_stats = defaultdict(lambda: {"n": 0, "fail": 0, "imp_rho": 0, "d_rho": []})

        for seed in PAPER_SEEDS:
            ckpt = json.loads((stack_dir / "campaigns" / f"{_arm_slug(arm)}_s{seed}/checkpoint.json").read_text(encoding="utf-8"))
            hist = ckpt["history"]
            cf, mr = 0, float("inf")
            ttff, t05, t02 = None, None, None
            sigs = set()
            n_inv = 0
            sr_fail = 0
            sr_fp = 0
            cum_f = []
            run_mr = []
            for h in hist:
                t = int(h["iter"])
                v = h["verdict"]
                if v == "INVALID":
                    n_inv += 1
                if h.get("single_run_fail"):
                    sr_fail += 1
                if h.get("single_run_fp_at_005"):
                    sr_fp += 1
                if v == "FAILURE":
                    cf += 1
                    if ttff is None:
                        ttff = t
                    if h.get("failure_signature"):
                        sigs.add(h["failure_signature"])
                        union_sigs.add(h["failure_signature"])
                    mod_counts[h.get("dominant_modality_N", "hard")] += 1
                if v in ("PASS", "FAILURE"):
                    rn = float(h["rho_N"])
                    mr = min(mr, rn)
                    if t05 is None and rn < 0.50:
                        t05 = t
                    if t02 is None and rn < 0.20:
                        t02 = t
                cum_f.append(cf)
                run_mr.append(mr if math.isfinite(mr) else 1.0)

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

            if arm in GUIDED_ARMS:
                sim_corpus: list[CorpusEntry] = []
                for h in hist:
                    hx_stl = float(h.get("H_x_stl", compute_hx_stl(h["rho_C"], h["rho_N"])))
                    if h["is_shared_init"]:
                        if h["verdict"] in ("PASS", "FAILURE"):
                            sim_corpus.append(CorpusEntry(
                                h["iter"], h["pair_id"], np.asarray(h["genome"]),
                                h["verdict"], h["rho_C"], h["rho_N"], h["B_u"], h["H_x"], hx_stl,
                                h["failure_signature"], 0,
                            ))
                        continue
                    n_guided += 1
                    par_id = h["selection"]["parent_pair_id"]
                    par = next(e for e in sim_corpus if e.pair_id == par_id)
                    corp_rmin = min(e.rho_N for e in sim_corpus)
                    f_hx, _, _, _ = compute_priority_scores(sim_corpus, "Abl-Hx-Only")
                    hx_best = {sim_corpus[i].pair_id for i in range(len(sim_corpus)) if f_hx[i] >= float(np.max(f_hx)) - 1e-12}
                    if par_id not in hx_best:
                        n_override += 1
                        if corp_rmin <= 0.20:
                            n_override_post020 += 1
                    op = h["mutation"]["op"]
                    op_stats[op]["n"] += 1
                    if h["verdict"] == "FAILURE":
                        op_stats[op]["fail"] += 1
                    if float(h["rho_N"]) < par.rho_N - 1e-6:
                        op_stats[op]["imp_rho"] += 1
                    op_stats[op]["d_rho"].append(float(h["rho_N"]) - par.rho_N)
                    if h["momentum_pushed"]:
                        tot_pushes += 1
                        push_reasons[h["momentum_reason"]] += 1
                        if float(h["H_x"]) < par.H_x - 1e-9 and float(h["rho_N"]) > par.rho_N + 0.05:
                            rev_safety += 1
                    par.n_sel += 1
                    if h["verdict"] in ("PASS", "FAILURE"):
                        sim_corpus.append(CorpusEntry(
                            h["iter"], h["pair_id"], np.asarray(h["genome"]),
                            h["verdict"], h["rho_C"], h["rho_N"], h["B_u"], h["H_x"], hx_stl,
                            h["failure_signature"], 0,
                        ))

        hits = [m["hit"] for m in seed_metrics]
        th = [m["ttff"] for m in seed_metrics if m["ttff"] is not None]
        tc = [m["ttff_censored"] for m in seed_metrics]
        cfs = [m["n_failure"] for m in seed_metrics]
        divs = [m["div_sig"] for m in seed_metrics]
        aucs = [m["auc_fail"] for m in seed_metrics]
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
            "ttff_hit_median": round(float(np.median(th)), 2) if th else None,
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
            "auc_fail_per_seed": aucs,
            "valid_pct": round(float(np.mean(vals)), 2),
            "single_run_fail_total": int(tot_srf),
            "single_run_fp_total": int(tot_fp),
            "single_run_fp_rate_pct": round(100.0 * tot_fp / tot_srf, 2) if tot_srf > 0 else 0.0,
            "escape": {
                "hit_below_050": f"{len(t05s)}/{len(PAPER_SEEDS)}",
                "t_below_050_mean": round(float(np.mean(t05s)), 2) if t05s else None,
                "hit_below_020": f"{len(t02s)}/{len(PAPER_SEEDS)}",
                "t_below_020_mean": round(float(np.mean(t02s)), 2) if t02s else None,
                "final_min_rho_N_mean": round(float(np.mean(mrs)), 4),
                "final_min_rho_N_per_seed": mrs,
                "mean_cum_fail_curve": [round(float(x), 3) for x in np.mean(np.array(cum_fail_curves, dtype=np.float64), axis=0)],
                "mean_min_rho_curve": [round(float(x), 4) for x in np.mean(np.array(min_rho_curves, dtype=np.float64), axis=0)],
            },
            "per_seed": seed_metrics,
        }

        if arm in GUIDED_ARMS:
            ops_clean = {}
            for k, st in op_stats.items():
                n = max(1, st["n"])
                ops_clean[k] = {
                    "n": st["n"],
                    "fail": st["fail"],
                    "fail_rate_pct": round(100.0 * st["fail"] / n, 1),
                    "imp_rho_pct": round(100.0 * st["imp_rho"] / n, 1),
                    "mean_d_rho": round(float(np.mean(st["d_rho"])), 4) if st["d_rho"] else 0.0,
                }
            forensics[arm] = {
                "n_guided_steps": n_guided,
                "override_vs_Hx": n_override,
                "override_post_020": n_override_post020,
                "rev_safety_pushes": rev_safety,
                "tot_pushes": tot_pushes,
                "rev_safety_pct": round(100.0 * rev_safety / max(1, tot_pushes), 1),
                "push_reasons": dict(push_reasons),
                "op_stats": ops_clean,
            }

    # Nonparametric paired/unpaired tests: Ours vs each baseline + Abl-Hx-Only vs Abl-HardMin-STL
    comparisons = [
        ("Ours", "Abl-HardMin-STL"),
        ("Ours", "Abl-Hx-Only"),
        ("Ours", "Abl-Bu-Only"),
        ("Ours", "Random-Uniform"),
        ("Abl-Hx-Only", "Abl-HardMin-STL"),
        ("Abl-Hx-Only", "Random-Uniform"),
    ]
    stat_tests: dict[str, Any] = {}
    for a1, a2 in comparisons:
        m1 = arm_reports[a1]["per_seed"]
        m2 = arm_reports[a2]["per_seed"]
        key = f"{a1}_vs_{a2}"
        stat_tests[key] = {}
        for metric_name, fn in [
            ("n_failure", lambda m: float(m["n_failure"])),
            ("auc_fail", lambda m: float(m["auc_fail"])),
            ("div_sig", lambda m: float(m["div_sig"])),
            ("neg_ttff_cens", lambda m: -float(m["ttff_censored"])),
            ("neg_min_rho_N", lambda m: -float(m["final_min_rho_N"])),
        ]:
            x = [fn(r) for r in m1]
            y = [fn(r) for r in m2]
            stat_tests[key][metric_name] = {
                "A12": round(vargha_delaney_a12(x, y), 4),
                "mw_p": round(exact_mann_whitney_p(x, y), 4),
                "wilcoxon_wp": round(exact_wilcoxon_p(x, y), 4),
            }

    return {
        "stack": stack,
        "budget": budget,
        "n_seeds": len(PAPER_SEEDS),
        "total_wall_min": stack_sum["total_wall_min"],
        "shared_init": stack_sum["shared_init"],
        "hygiene": {
            "n_unique_jsons": len(all_jsons),
            "runner_exceptions": runner_exc,
            "bad_params": bad_params,
            "cmd_rel_0_gt_015s": int(sum(x > 0.15 for x in all_cmd0)),
            "cmd_rel_0_max_s": round(float(np.max(all_cmd0)), 4) if all_cmd0 else None,
            "cmd_rel_0_p95_s": round(float(np.percentile(all_cmd0, 95)), 4) if all_cmd0 else None,
            "pre_dp_median_m": round(float(np.median(all_pre_dp)), 4) if all_pre_dp else None,
            "pre_dp_p95_m": round(float(np.percentile(all_pre_dp, 95)), 4) if all_pre_dp else None,
            "pre_dp_max_m": round(float(np.max(all_pre_dp)), 4) if all_pre_dp else None,
            "eps_global": {k: dict(v) for k, v in eps_global.items()},
        },
        "arms": arm_reports,
        "forensics": forensics,
        "stat_tests": stat_tests,
    }


def print_stack_summary(rep: dict[str, Any]) -> None:
    st = rep["stack"]
    hy = rep["hygiene"]
    print(f"\n==================== PAPER ANALYSIS: {st} (5 seeds x N={rep['budget']}, {rep['total_wall_min']} min) ====================")
    print(
        f"Hygiene: n={hy['n_unique_jsons']} exc={hy['runner_exceptions']} bad_params={hy['bad_params']} | "
        f"|cmd_rel[0]|>0.15s={hy['cmd_rel_0_gt_015s']} (p95={hy['cmd_rel_0_p95_s']}s max={hy['cmd_rel_0_max_s']}s) | "
        f"pre_dp med={hy['pre_dp_median_m']}m p95={hy['pre_dp_p95_m']}m max={hy['pre_dp_max_m']}m"
    )
    print(f"{'Arm':16s} | {'Hit':5s} | {'TTFF(h/c)':10s} | {'Fail(m+-s)':12s} | {'PerSeed':17s} | {'DivSig(m/u)':11s} | {'AUC_F(m+-s)':13s} | {'t<0.5':6s} | {'t<0.2':10s} | {'minRho':7s} | {'Val%':5s} | {'FP':5s}")
    for arm in PAPER_ARMS:
        a = rep["arms"][arm]
        e = a["escape"]
        th = f"{a['ttff_hit_mean']:.1f}" if a["ttff_hit_mean"] is not None else "-"
        t5 = f"{e['t_below_050_mean']:.1f}" if e["t_below_050_mean"] is not None else "-"
        t2 = f"{e['t_below_020_mean']:.1f}({e['hit_below_020']})" if e["t_below_020_mean"] is not None else f"-({e['hit_below_020']})"
        print(
            f"{arm:16s} | {a['hit_count']}/5   | {th:>4s}/{a['ttff_censored_mean']:<5.1f} | "
            f"{a['n_failure_mean']:5.2f}+-{a['n_failure_std']:<5.2f} | {str(a['n_failure_per_seed']):17s} | "
            f"{a['div_sig_mean']:4.2f} / {a['div_sig_union']:<4d} | {a['auc_fail_mean']:6.2f}+-{a['auc_fail_std']:<5.2f} | "
            f"{t5:>6s} | {t2:>10s} | {e['final_min_rho_N_mean']:+7.3f} | {a['valid_pct']:5.1f} | {a['single_run_fp_total']}/{a['single_run_fail_total']}"
        )
    print("\n--- Nonparametric Tests (A12 / Mann-Whitney p / Paired Wilcoxon wp) ---")
    for comp, metrics in rep["stat_tests"].items():
        nf = metrics["n_failure"]
        af = metrics["auc_fail"]
        ds = metrics["div_sig"]
        mr = metrics["neg_min_rho_N"]
        print(
            f"  {comp:34s} | Fail: A12={nf['A12']:.3f} p={nf['mw_p']:.4f} wp={nf['wilcoxon_wp']:.4f} | "
            f"AUC: A12={af['A12']:.3f} p={af['mw_p']:.4f} wp={af['wilcoxon_wp']:.4f} | "
            f"Div: A12={ds['A12']:.3f} wp={ds['wilcoxon_wp']:.4f} | -minRho: A12={mr['A12']:.3f} wp={mr['wilcoxon_wp']:.4f}"
        )
    print("\n--- Forensics ---")
    for arm in GUIDED_ARMS:
        f = rep["forensics"][arm]
        print(
            f"  {arm:16s} | ovr_Hx={f['override_vs_Hx']:3d}/{f['n_guided_steps']} (post0.20={f['override_post_020']}) | "
            f"rev_safety={f['rev_safety_pushes']}/{f['tot_pushes']} ({f['rev_safety_pct']}%) | push={f['push_reasons']} | ops={f['op_stats']}"
        )


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stacks", nargs="+", default=["mc_nn_control", "mc_raptor"])
    args = ap.parse_args()

    out = {}
    for st in args.stacks:
        sum_path = PAPER_ROOT / st / "paper_stack_summary.json"
        if not sum_path.exists():
            print(f"[SKIP] {sum_path} not yet available")
            continue
        rep = analyze_stack(st)
        out[st] = rep
        print_stack_summary(rep)
        (PAPER_ROOT / st / "paper_stack_analysis.json").write_text(json.dumps(rep, indent=2), encoding="utf-8")

    if len(out) == 2:
        (PAPER_ROOT / "paper_full_analysis.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
        print(f"\nSaved combined full analysis -> {PAPER_ROOT / 'paper_full_analysis.json'}")


if __name__ == "__main__":
    main()
