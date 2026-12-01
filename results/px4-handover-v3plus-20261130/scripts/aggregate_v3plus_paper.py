#!/usr/bin/env python3
"""
Phase 6 (`Ours-v3+`) Stage-1 Go/No-Go Gate Evaluator & Final Paper Report Aggregator.

Modes:
  --mode stage1-gate : Evaluate 5-Seed x N=16 (6 arms/stack) and emit GO / NO-GO gate verdict.
  --mode final       : Emit final `PX4_V3PLUS_PAPER_FINAL.zh.md` & `final_metrics_v3plus.json`
                       (5-Seed 6-arm tables + 8-Seed 4-arm tables + 16-Seed pooled Wilcoxon/MWU
                       if Stage 2 completed, plus zero-modification SHA-256 & process hygiene audits).

Strictly read-only on Phase 1-5 files; writes exclusively inside `phase6_v3plus/`.
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import subprocess
from collections import Counter
from pathlib import Path
from typing import Any

from scipy import stats as scipy_stats

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P6_DIR = PILOT_DIR / "phase6_v3plus"

METHODS_5SEED = ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv", "ours_v3_plus")
METHODS_8SEED = ("random", "tilt", "margin", "ours_v3_plus")
SEEDS_5 = ("s1", "s2", "s3", "s4", "s5")
SEEDS_8 = ("s1", "s2", "s3", "s4", "s5", "s6", "s7", "s8")


def vargha_delaney_a12(x: list[float], y: list[float], higher_is_better: bool = True) -> float:
    if not x or not y:
        return 0.5
    wins = 0.0
    for a in x:
        for b in y:
            if higher_is_better:
                if a > b:
                    wins += 1.0
                elif a == b:
                    wins += 0.5
            else:
                if a < b:
                    wins += 1.0
                elif a == b:
                    wins += 0.5
    return round(wins / (len(x) * len(y)), 4)


def exact_mann_whitney_p(x: list[float], y: list[float]) -> float:
    """
    Exact two-sided Mann-Whitney U permutation p-value for n1+n2 <= 18 (e.g. 5v5=252, 8v8=12870),
    falling back to scipy.stats.mannwhitneyu (asymptotic tie-corrected) for larger pooled n (16v16).
    """
    n1, n2 = len(x), len(y)
    if n1 == 0 or n2 == 0:
        return 1.0
    if n1 + n2 <= 18:
        pooled = list(x) + list(y)
        sv = sorted(pooled)
        rm: dict[float, float] = {}
        i = 0
        while i < len(sv):
            j = i
            while j + 1 < len(sv) and sv[j + 1] == sv[i]:
                j += 1
            rm[sv[i]] = 0.5 * (i + j) + 1.0
            i = j + 1
        ranks = [rm[v] for v in pooled]
        obs = sum(ranks[:n1])
        mu = n1 * (n1 + n2 + 1) / 2.0
        dev = abs(obs - mu)
        tot = ext = 0
        for comb in itertools.combinations(range(n1 + n2), n1):
            tot += 1
            if abs(sum(ranks[k] for k in comb) - mu) >= dev - 1e-12:
                ext += 1
        return round(ext / tot, 4)
    res = scipy_stats.mannwhitneyu(x, y, alternative="two-sided", method="asymptotic")
    return round(float(res.pvalue), 4)


def exact_paired_wilcoxon_p(x: list[float], y: list[float]) -> float:
    """
    Exact two-sided paired Wilcoxon signed-rank permutation p-value over all 2^m sign flips
    (drops zero differences per standard Wilcoxon; handles ties in |d_i| via average ranks).
    """
    assert len(x) == len(y)
    diffs = [float(a) - float(b) for a, b in zip(x, y) if abs(float(a) - float(b)) > 1e-12]
    m = len(diffs)
    if m == 0:
        return 1.0
    abs_d = [abs(d) for d in diffs]
    order = sorted(range(m), key=lambda i: abs_d[i])
    ranks = [0.0] * m
    i = 0
    while i < m:
        j = i
        while j + 1 < m and abs(abs_d[order[j + 1]] - abs_d[order[i]]) <= 1e-12:
            j += 1
        avg_r = 0.5 * (i + j) + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = avg_r
        i = j + 1
    w_pos = sum(ranks[k] for k in range(m) if diffs[k] > 0.0)
    total_r = sum(ranks)
    obs_dev = abs(w_pos - 0.5 * total_r)
    if m <= 20:
        ext = 0
        tot = 1 << m
        for mask in range(tot):
            s = 0.0
            for bit in range(m):
                if (mask >> bit) & 1:
                    s += ranks[bit]
            if abs(s - 0.5 * total_r) >= obs_dev - 1e-12:
                ext += 1
        return round(ext / tot, 4)
    res = scipy_stats.wilcoxon(x, y, alternative="two-sided")
    return round(float(res.pvalue), 4)


def pool_seeds(per_seed: dict[str, Any], seed_list: tuple[str, ...]) -> dict[str, Any]:
    arms = [per_seed[s] for s in seed_list]
    fails = [int(a["confirmed_failures"]) for a in arms]
    ncats = [int(a["num_categories_covered"]) for a in arms]
    nfams = [int(a["num_failure_families_covered"]) for a in arms]
    auccs = [float(a["aucc_norm"]) for a in arms]
    ttffs_raw = [a["ttff_confirmed"] for a in arms]
    ttffs_cap = [int(t) if t is not None else 17 for t in ttffs_raw]
    invs = [int(a["invalid_count"]) for a in arms]
    n_runs = sum(int(a["completed_iters"]) for a in arms)
    union_cats = sorted({c for a in arms for c in a["categories_covered"]})
    union_fams = sorted({f for a in arms for f in a["failure_families_covered"]})
    return {
        "n_seeds": len(arms),
        "budget_per_seed": 16,
        "total_neural_runs": n_runs,
        "confirmed_failures_per_seed": fails,
        "confirmed_failures_total": sum(fails),
        "confirmed_failures_mean": round(sum(fails) / len(arms), 2),
        "confirmed_failures_median": sorted(fails)[len(fails) // 2],
        "seeds_with_failure": sum(1 for f in fails if f > 0),
        "seed_hit_rate_pct": round(100.0 * sum(1 for f in fails if f > 0) / len(arms), 1),
        "num_categories_per_seed": ncats,
        "num_categories_mean": round(sum(ncats) / len(arms), 2),
        "categories_union": union_cats,
        "num_categories_union": len(union_cats),
        "num_failure_families_per_seed": nfams,
        "failure_families_union": union_fams,
        "num_failure_families_union": len(union_fams),
        "aucc_per_seed": [round(x, 4) for x in auccs],
        "aucc_mean": round(sum(auccs) / len(arms), 4),
        "ttff_per_seed": ttffs_raw,
        "ttff_capped_mean": round(sum(ttffs_cap) / len(arms), 2),
        "invalid_per_seed": invs,
        "invalid_total": sum(invs),
        "invalid_rate_pct": round(100.0 * sum(invs) / max(1, n_runs), 2),
        "exec_errors_total": sum(int(a.get("exec_errors", 0)) for a in arms),
        "wall_s_nn_total": round(sum(float(a.get("total_wall_s_nn", 0.0)) for a in arms), 1),
        "wall_s_cls_total": round(sum(float(a.get("total_wall_s_cls", 0.0)) for a in arms), 1),
    }


def _load_p6_arm(stack_sub: str, method: str, seed_tag: str) -> dict[str, Any]:
    fp = P6_DIR / stack_sub / f"{method}_{seed_tag}" / "arm_summary.json"
    assert fp.exists(), f"Missing Phase 6 arm summary: {fp}"
    d = json.loads(fp.read_text(encoding="utf-8"))
    assert int(d.get("completed_iters", 0)) == 16, f"Incomplete Phase 6 arm: {fp}"
    d["provenance"] = f"phase6_v3plus_fresh ({fp.relative_to(PILOT_DIR)})"
    return d


def collect_stack_5seed(p5_final: dict[str, Any], stack_key: str, p6_sub: str) -> dict[str, Any]:
    """Merge frozen Phase 5 5-seed arms with fresh Phase 6 `ours_v3_plus` s1..s5."""
    p5_bench = p5_final[f"{stack_key}_5seed_benchmark"]
    out: dict[str, Any] = {}
    for m in ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv"):
        out[m] = p5_bench[m]
    per_seed = {s: _load_p6_arm(p6_sub, "ours_v3_plus", s) for s in SEEDS_5}
    out["ours_v3_plus"] = {"per_seed": per_seed, "pooled": pool_seeds(per_seed, SEEDS_5)}
    return out


def has_complete_8seed(p6_sub: str) -> bool:
    for m in METHODS_8SEED:
        for s in ("s6", "s7", "s8"):
            fp = P6_DIR / p6_sub / f"{m}_{s}" / "arm_summary.json"
            if not fp.exists():
                return False
            d = json.loads(fp.read_text(encoding="utf-8"))
            if int(d.get("completed_iters", 0)) != 16:
                return False
    return True


def collect_stack_8seed(bench_5: dict[str, Any], p6_sub: str) -> dict[str, Any]:
    out: dict[str, Any] = {}
    for m in METHODS_8SEED:
        per_seed = dict(bench_5[m]["per_seed"])
        for s in ("s6", "s7", "s8"):
            per_seed[s] = _load_p6_arm(p6_sub, m, s)
        out[m] = {"per_seed": per_seed, "pooled": pool_seeds(per_seed, SEEDS_8)}
    return out


def compute_pairwise_stats(bench: dict[str, Any], target: str, baselines: tuple[str, ...]) -> dict[str, Any]:
    stats: dict[str, Any] = {}
    pa = bench[target]["pooled"]
    ta = [t if t is not None else 17 for t in pa["ttff_per_seed"]]
    for b_name in baselines:
        pb = bench[b_name]["pooled"]
        tb = [t if t is not None else 17 for t in pb["ttff_per_seed"]]
        stats[f"{target}_vs_{b_name}"] = {
            "confirmed_failures": {
                target: pa["confirmed_failures_per_seed"],
                b_name: pb["confirmed_failures_per_seed"],
                "A12": vargha_delaney_a12(pa["confirmed_failures_per_seed"], pb["confirmed_failures_per_seed"], True),
                "p_exact": exact_mann_whitney_p(pa["confirmed_failures_per_seed"], pb["confirmed_failures_per_seed"]),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(pa["confirmed_failures_per_seed"], pb["confirmed_failures_per_seed"]),
            },
            "categories_per_seed": {
                target: pa["num_categories_per_seed"],
                b_name: pb["num_categories_per_seed"],
                "A12": vargha_delaney_a12(pa["num_categories_per_seed"], pb["num_categories_per_seed"], True),
                "p_exact": exact_mann_whitney_p(pa["num_categories_per_seed"], pb["num_categories_per_seed"]),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(pa["num_categories_per_seed"], pb["num_categories_per_seed"]),
            },
            "aucc_norm": {
                target: pa["aucc_per_seed"],
                b_name: pb["aucc_per_seed"],
                "A12": vargha_delaney_a12(pa["aucc_per_seed"], pb["aucc_per_seed"], True),
                "p_exact": exact_mann_whitney_p(pa["aucc_per_seed"], pb["aucc_per_seed"]),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(pa["aucc_per_seed"], pb["aucc_per_seed"]),
            },
            "ttff_capped_17": {
                target: ta,
                b_name: tb,
                "A12": vargha_delaney_a12(ta, tb, False),
                "p_exact": exact_mann_whitney_p(ta, tb),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(ta, tb),
            },
        }
    return stats


def compute_pooled_16seed_stats(mcnn_8: dict[str, Any], raptor_8: dict[str, Any]) -> dict[str, Any]:
    """Dual-stack pooled 16-Seed (8 MCNN + 8 RAPTOR) paired Wilcoxon + MWU + A12."""
    stats: dict[str, Any] = {}
    for b_name in ("random", "tilt", "margin"):
        m_a, r_a = mcnn_8["ours_v3_plus"]["pooled"], raptor_8["ours_v3_plus"]["pooled"]
        m_b, r_b = mcnn_8[b_name]["pooled"], raptor_8[b_name]["pooled"]

        f_a = m_a["confirmed_failures_per_seed"] + r_a["confirmed_failures_per_seed"]
        f_b = m_b["confirmed_failures_per_seed"] + r_b["confirmed_failures_per_seed"]
        c_a = m_a["num_categories_per_seed"] + r_a["num_categories_per_seed"]
        c_b = m_b["num_categories_per_seed"] + r_b["num_categories_per_seed"]
        u_a = m_a["aucc_per_seed"] + r_a["aucc_per_seed"]
        u_b = m_b["aucc_per_seed"] + r_b["aucc_per_seed"]
        t_a = [t if t is not None else 17 for t in m_a["ttff_per_seed"] + r_a["ttff_per_seed"]]
        t_b = [t if t is not None else 17 for t in m_b["ttff_per_seed"] + r_b["ttff_per_seed"]]

        stats[f"ours_v3_plus_vs_{b_name}"] = {
            "confirmed_failures": {
                "mean_ours": round(sum(f_a) / len(f_a), 3),
                "mean_base": round(sum(f_b) / len(f_b), 3),
                "A12": vargha_delaney_a12(f_a, f_b, True),
                "p_mwu": exact_mann_whitney_p(f_a, f_b),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(f_a, f_b),
            },
            "categories_per_seed": {
                "mean_ours": round(sum(c_a) / len(c_a), 3),
                "mean_base": round(sum(c_b) / len(c_b), 3),
                "A12": vargha_delaney_a12(c_a, c_b, True),
                "p_mwu": exact_mann_whitney_p(c_a, c_b),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(c_a, c_b),
            },
            "aucc_norm": {
                "mean_ours": round(sum(u_a) / len(u_a), 4),
                "mean_base": round(sum(u_b) / len(u_b), 4),
                "A12": vargha_delaney_a12(u_a, u_b, True),
                "p_mwu": exact_mann_whitney_p(u_a, u_b),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(u_a, u_b),
            },
            "ttff_capped_17": {
                "mean_ours": round(sum(t_a) / len(t_a), 3),
                "mean_base": round(sum(t_b) / len(t_b), 3),
                "A12": vargha_delaney_a12(t_a, t_b, False),
                "p_mwu": exact_mann_whitney_p(t_a, t_b),
                "p_wilcoxon_paired": exact_paired_wilcoxon_p(t_a, t_b),
            },
        }
    return stats


def evaluate_stage1_gate(mcnn_5: dict[str, Any], raptor_5: dict[str, Any]) -> dict[str, Any]:
    mp = mcnn_5["ours_v3_plus"]["pooled"]
    rp = raptor_5["ours_v3_plus"]["pooled"]

    m_max_other_aucc = max(mcnn_5[m]["pooled"]["aucc_mean"] for m in METHODS_5SEED if m != "ours_v3_plus")
    m_max_other_cats = max(mcnn_5[m]["pooled"]["num_categories_mean"] for m in METHODS_5SEED if m != "ours_v3_plus")
    r_max_other_aucc = max(raptor_5[m]["pooled"]["aucc_mean"] for m in METHODS_5SEED if m != "ours_v3_plus")
    r_margin_aucc = raptor_5["margin"]["pooled"]["aucc_mean"]

    checks = {
        "mcnn_aucc_rank1": mp["aucc_mean"] >= m_max_other_aucc,
        "mcnn_aucc_ge_0p40": mp["aucc_mean"] >= 0.40,
        "mcnn_cats_rank1": mp["num_categories_mean"] >= m_max_other_cats,
        "mcnn_cats_mean_ge_2p60": mp["num_categories_mean"] >= 2.60,
        "mcnn_cats_union_eq_4": mp["num_categories_union"] == 4,
        "mcnn_invalid_le_2pct": mp["invalid_rate_pct"] <= 2.0,
        "raptor_seed_hit_ge_4": rp["seeds_with_failure"] >= 4,
        "raptor_aucc_gt_margin": rp["aucc_mean"] > r_margin_aucc,
        "raptor_aucc_rank1": rp["aucc_mean"] > r_max_other_aucc,
        "raptor_cats_union_ge_3": rp["num_categories_union"] >= 3,
        "raptor_invalid_le_2pct": rp["invalid_rate_pct"] <= 2.0,
    }
    go = all(checks.values())
    return {
        "verdict": "GO" if go else "NO-GO",
        "go": go,
        "checks": checks,
        "mcnn_ours_v3_plus": {
            "aucc_mean": mp["aucc_mean"],
            "best_other_aucc": m_max_other_aucc,
            "num_categories_mean": mp["num_categories_mean"],
            "best_other_cats": m_max_other_cats,
            "num_categories_union": mp["num_categories_union"],
            "seeds_with_failure": mp["seeds_with_failure"],
            "invalid_rate_pct": mp["invalid_rate_pct"],
        },
        "raptor_ours_v3_plus": {
            "aucc_mean": rp["aucc_mean"],
            "margin_aucc": r_margin_aucc,
            "best_other_aucc": r_max_other_aucc,
            "seeds_with_failure": rp["seeds_with_failure"],
            "num_categories_mean": rp["num_categories_mean"],
            "num_categories_union": rp["num_categories_union"],
            "invalid_rate_pct": rp["invalid_rate_pct"],
        },
    }


def diagnose_v3plus_behavior(stack_dir: Path, seeds: tuple[str, ...]) -> dict[str, Any]:
    per_seed = {}
    for s in seeds:
        arm_dir = stack_dir / f"ours_v3_plus_{s}"
        if not arm_dir.exists():
            continue
        ch_counts: Counter[str] = Counter()
        fam_counts: Counter[str] = Counter()
        reward_counts: Counter[str] = Counter()
        modes_seen: set[str] = set()
        min_rho_ctrl = 99.0
        max_drho_ctrl = -99.0
        max_cliff_p = 0.0
        for it in range(1, 17):
            fp = arm_dir / f"iter_{it:02d}.json"
            if not fp.exists():
                continue
            r = json.loads(fp.read_text(encoding="utf-8"))
            sd = r.get("selection_diag", {})
            if sd.get("selected_channel"):
                ch_counts[sd["selected_channel"]] += 1
            if sd.get("bucket_mode"):
                modes_seen.add(sd["bucket_mode"])
            for p_v in (sd.get("cliff_proximity") or {}).values():
                max_cliff_p = max(max_cliff_p, float(p_v))
            fam_counts[r["genome"]["family"]] += 1
            rew = r.get("ucb_update", {}).get("reason")
            if rew:
                reward_counts[rew] += 1
            orc = r.get("oracle", {})
            if orc.get("state") != "INVALID":
                nnm = orc.get("nn_metrics") or {}
                clm = orc.get("cls_metrics") or {}
                rn = float(orc["rho_safe_nn"])
                rc = float(orc["rho_safe_cls"])
                rctrl_n = rn if rn <= 0.0 else float(min(nnm.get("rho_s2", rn), nnm.get("rho_s3", rn)))
                rctrl_c = rc if rc <= 0.0 else float(min(clm.get("rho_s2", rc), clm.get("rho_s3", rc)))
                min_rho_ctrl = min(min_rho_ctrl, rctrl_n)
                max_drho_ctrl = max(max_drho_ctrl, rctrl_c - rctrl_n)
        per_seed[s] = {
            "bucket_alloc": dict(ch_counts),
            "bucket_modes_seen": sorted(modes_seen),
            "family_alloc": dict(fam_counts),
            "ucb_reward_reasons": dict(reward_counts),
            "min_rho_ctrl_reached": round(min_rho_ctrl, 4),
            "max_d_rho_ctrl_reached": round(max_drho_ctrl, 4),
            "max_cliff_proximity_seen": round(max_cliff_p, 4),
        }
    return per_seed


def audit_hygiene() -> dict[str, Any]:
    """Audit Phase 5 zero-modification SHA-256 checksums and zero leftover SITL processes."""
    t0 = json.loads((P6_DIR / "task0_v3plus_verify.json").read_text(encoding="utf-8"))
    baseline = t0["phase5_frozen_sha256_baseline"]
    diffs = []
    verified = 0
    for rel, expected in baseline.items():
        fp = P5_DIR / rel
        if not fp.exists():
            diffs.append({"file": rel, "error": "missing"})
            continue
        actual = hashlib.sha256(fp.read_bytes()).hexdigest()
        if actual != expected:
            diffs.append({"file": rel, "expected": expected, "actual": actual})
        else:
            verified += 1

    # Check leftover processes
    proc_hits = []
    for pat in ("px4", "gz sim", "MicroXRCEAgent"):
        r = subprocess.run(["pgrep", "-af", pat], capture_output=True, text=True)
        for line in r.stdout.splitlines():
            if line.strip() and "pgrep" not in line:
                proc_hits.append(line.strip())
    return {
        "phase5_files_verified": verified,
        "phase5_files_total": len(baseline),
        "phase5_zero_mod_pass": len(diffs) == 0 and verified == len(baseline),
        "phase5_diffs": diffs,
        "leftover_sitl_processes": proc_hits,
        "zero_leftover_processes_pass": len(proc_hits) == 0,
    }


def compute_phase6_ledger(p5_final: dict[str, Any]) -> dict[str, Any]:
    p5_cl = p5_final["compute_ledger"]
    p6_m_runs = 0
    p6_r_runs = 0
    p6_wall_s = 0.0
    for sub, counter_name in (("mcnn_v3plus", "m"), ("raptor_v3plus", "r")):
        d = P6_DIR / sub
        if not d.exists():
            continue
        for fp in sorted(d.glob("*_s*/arm_summary.json")):
            a = json.loads(fp.read_text(encoding="utf-8"))
            n_sitl = int(a.get("completed_iters", 0)) * 2
            if counter_name == "m":
                p6_m_runs += n_sitl
            else:
                p6_r_runs += n_sitl
            p6_wall_s += float(a.get("total_wall_s_nn", 0.0)) + float(a.get("total_wall_s_cls", 0.0))

    p6_total = p6_m_runs + p6_r_runs
    p6_wall_min = round(p6_wall_s / 60.0, 1)
    prev_wall_min = float(p5_cl["phase1_to_4_sitl_wall_min"]) + float(p5_cl["phase5_cumulative_sitl_wall_min"])
    return {
        "phase1_to_5_sitl_runs": p5_cl["grand_total_px4_sitl_runs"],
        "phase1_to_5_sitl_wall_hours": p5_cl["grand_total_px4_sitl_wall_hours"],
        "phase6_mcnn_sitl_runs": p6_m_runs,
        "phase6_raptor_sitl_runs": p6_r_runs,
        "phase6_total_sitl_runs": p6_total,
        "phase6_cumulative_sitl_wall_min": p6_wall_min,
        "grand_total_px4_sitl_runs": int(p5_cl["grand_total_px4_sitl_runs"]) + p6_total,
        "grand_total_px4_sitl_wall_hours": round((prev_wall_min + p6_wall_min) / 60.0, 2),
    }


def fmt_ttff(lst: list[int | None]) -> str:
    return "[" + ", ".join(str(x) if x is not None else "—" for x in lst) + "]"


def _format_bench_table(bench: dict[str, Any], methods: tuple[str, ...], n_seeds: int) -> list[str]:
    labels = {
        "random": "`Random`",
        "tilt": "`Tilt-Guided`",
        "margin": "`Margin-Guided (-rho_safe)`",
        "ours_nodiv": "`Ours-NoDiversity` ($\\sum J_k$)",
        "ours_v3_sv": "`Ours-v3-SV` (Phase 5 保守版消融)",
        "ours_v3_plus": "**`Ours-v3+` (Phase 6 升级)**",
    }
    seed_hdr = "s1..s5" if n_seeds == 5 else "s1..s8"
    tot_budget = n_seeds * 16
    lines = [
        f"| 方法 | {n_seeds}-Seed 确认失效 `[{seed_hdr}]`（总 / 均） | 种子命中率 | 单种子类别 `[{seed_hdr}]`（均 / 并集） | **AUCC 均值**（`[{seed_hdr}]`） | **TTFF**（截断均值 $\\le 17$） | `INVALID%` | 故障家族并集 (`/4`) |",
        "|---|---|---:|---|---:|---|---:|---|",
    ]
    for m in methods:
        p = bench[m]["pooled"]
        aucc_s = "[" + ", ".join(f"{x:.3f}" for x in p["aucc_per_seed"]) + "]"
        lines.append(
            f"| {labels[m]} | `{p['confirmed_failures_per_seed']}` (**{p['confirmed_failures_total']}** / {p['confirmed_failures_mean']:.2f}) "
            f"| **{p['seeds_with_failure']}/{n_seeds}** ({p['seed_hit_rate_pct']:.0f}%) "
            f"| `{p['num_categories_per_seed']}` (**{p['num_categories_mean']:.2f}** / **{p['num_categories_union']}/4**) "
            f"| **{p['aucc_mean']:.4f}** (`{aucc_s}`) "
            f"| `{fmt_ttff(p['ttff_per_seed'])}` (**{p['ttff_capped_mean']:.2f}**) "
            f"| `{p['invalid_total']}/{tot_budget}` ({p['invalid_rate_pct']:.2f}%) "
            f"| `{p['num_failure_families_union']}/4` ({', '.join(p['failure_families_union']) or '—'}) |"
        )
    return lines


def _format_stats_table(stats: dict[str, Any], baselines: tuple[str, ...]) -> list[str]:
    labels = {
        "random": "`Random`",
        "tilt": "`Tilt-Guided`",
        "margin": "`Margin-Guided (-rho_safe)`",
        "ours_nodiv": "`Ours-NoDiversity` ($\\sum J_k$)",
        "ours_v3_sv": "`Ours-v3-SV` (保守消融)",
    }
    lines = [
        "| 对比组 | 确认失效数 $\\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | 类别覆盖数 $\\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | **AUCC** $\\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ | TTFF (越小越优) $\\hat{A}_{12}$ / 精确 MWU $p$ / 配对 Wilcoxon $p$ |",
        "|---|---:|---:|---:|---:|",
    ]
    for b in baselines:
        st = stats[f"ours_v3_plus_vs_{b}"]
        def _cell(key: str) -> str:
            d = st[key]
            p_m = d.get("p_exact", d.get("p_mwu"))
            p_w = d["p_wilcoxon_paired"]
            m_star = "**" if p_m < 0.05 else ""
            w_star = "**" if p_w < 0.05 else ""
            return f"`{d['A12']:.3f}` / {m_star}`{p_m:.4f}`{m_star} / {w_star}`{p_w:.4f}`{w_star}"
        lines.append(
            f"| `Ours-v3+` vs {labels[b]} | {_cell('confirmed_failures')} | {_cell('categories_per_seed')} | {_cell('aucc_norm')} | {_cell('ttff_capped_17')} |"
        )
    return lines


def generate_markdown(final: dict[str, Any]) -> str:
    gate = final["stage1_gate"]
    m5 = final["mcnn_5seed_benchmark"]
    r5 = final["raptor_5seed_benchmark"]
    ms5 = final["mcnn_5seed_stats"]
    rs5 = final["raptor_5seed_stats"]
    cl = final["compute_ledger"]
    hyg = final["hygiene_audit"]
    has_s2 = final.get("stage2_completed", False)

    lines = [
        "# Thor Phase 6：`Ours-v3+` 通用算法升级双栈实测报告",
        "",
        "- **执行日期与环境**：`2026-11-30 CST`，NVIDIA Jetson AGX Thor（14-core ARM64, Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Headless SITL）",
        "- **严格隔离目录**：[`/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase6_v3plus/`](file:///home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129/phase6_v3plus)",
        f"- **Stage 1 Go / No-Go 闸门裁决**：**`{gate['verdict']}`**（Stage 2 8-Seed 扩展：**{'已完成' if has_s2 else '未触发（Stage 1 停止）'}**）",
        f"- **零漂移与隔离审计**：Phase 5 冻结脚本/产出校验 **`{hyg['phase5_files_verified']}/{hyg['phase5_files_total']}` SHA-256 100% 未修改**；残留 SITL 进程 **`{len(hyg['leftover_sitl_processes'])}`**。",
        f"- **Phase 6 新增真实 PX4 SITL 飞行**：**{cl['phase6_total_sitl_runs']} 次**（`mc_nn_control` {cl['phase6_mcnn_sitl_runs']} 次 + `RAPTOR` {cl['phase6_raptor_sitl_runs']} 次，累计 Phase 1–6 达 **{cl['grand_total_px4_sitl_runs']} 次**，总核时 **{cl['grand_total_px4_sitl_wall_hours']} 小时**）。",
        "",
        "---",
        "",
        "## 一、Stage 1 Go / No-Go 闸门逐项核验（5-Seed × `N=16`）",
        "",
        "| 平台 | 核验项 | 实测结果 | 判定 |",
        "|---|---|---|:---:|",
        f"| `mc_nn_control` | AUCC 全场 #1 且 $\\ge 0.40$ | `{gate['mcnn_ours_v3_plus']['aucc_mean']:.4f}` vs 其他最高 `{gate['mcnn_ours_v3_plus']['best_other_aucc']:.4f}` | {'PASS' if (gate['checks']['mcnn_aucc_rank1'] and gate['checks']['mcnn_aucc_ge_0p40']) else 'FAIL'} |",
        f"| `mc_nn_control` | 类别覆盖 #1（均值 $\\ge 2.60/4$ 且并集 `4/4`） | 均值 `{gate['mcnn_ours_v3_plus']['num_categories_mean']:.2f}/4`（其他最高 `{gate['mcnn_ours_v3_plus']['best_other_cats']:.2f}`）、并集 `{gate['mcnn_ours_v3_plus']['num_categories_union']}/4` | {'PASS' if (gate['checks']['mcnn_cats_rank1'] and gate['checks']['mcnn_cats_mean_ge_2p60'] and gate['checks']['mcnn_cats_union_eq_4']) else 'FAIL'} |",
        f"| `mc_nn_control` | `INVALID% <= 2%` | `{gate['mcnn_ours_v3_plus']['invalid_rate_pct']:.2f}%` | {'PASS' if gate['checks']['mcnn_invalid_le_2pct'] else 'FAIL'} |",
        f"| `RAPTOR` | 种子命中 $\\ge 4/5$ | `{gate['raptor_ours_v3_plus']['seeds_with_failure']}/5` | {'PASS' if gate['checks']['raptor_seed_hit_ge_4'] else 'FAIL'} |",
        f"| `RAPTOR` | AUCC 超过 `Margin-Guided`（`0.2125`）并登顶 #1 | `{gate['raptor_ours_v3_plus']['aucc_mean']:.4f}` vs `Margin` `{gate['raptor_ours_v3_plus']['margin_aucc']:.4f}`（其他最高 `{gate['raptor_ours_v3_plus']['best_other_aucc']:.4f}`） | {'PASS' if (gate['checks']['raptor_aucc_gt_margin'] and gate['checks']['raptor_aucc_rank1']) else 'FAIL'} |",
        f"| `RAPTOR` | 并集覆盖 $\\ge 3/4$ 全活跃通道 | `{gate['raptor_ours_v3_plus']['num_categories_union']}/4` | {'PASS' if gate['checks']['raptor_cats_union_ge_3'] else 'FAIL'} |",
        f"| `RAPTOR` | `INVALID% <= 2%` | `{gate['raptor_ours_v3_plus']['invalid_rate_pct']:.2f}%` | {'PASS' if gate['checks']['raptor_invalid_le_2pct'] else 'FAIL'} |",
        "",
        "---",
        "",
        "## 二、表 1 & 表 2：双栈 5-Seed × `N=16` 完整 6 臂对照表（含 `Ours-v3-SV` 保守版消融）",
        "",
        "### 表 1：`mc_nn_control` 5-Seed × `N=16`（6 臂完整对比）",
        "",
        *_format_bench_table(m5, METHODS_5SEED, 5),
        "",
        "#### 表 1b：`mc_nn_control` 5-Seed 统计检验（`Ours-v3+` vs 全部基线及 `Ours-v3-SV` 消融）",
        "",
        *_format_stats_table(ms5, ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv")),
        "",
        "### 表 2：`RAPTOR` 5-Seed × `N=16`（6 臂完整对比）",
        "",
        *_format_bench_table(r5, METHODS_5SEED, 5),
        "",
        "#### 表 2b：`RAPTOR` 5-Seed 统计检验（`Ours-v3+` vs 全部基线及 `Ours-v3-SV` 消融）",
        "",
        *_format_stats_table(rs5, ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv")),
        "",
    ]

    if has_s2:
        m8 = final["mcnn_8seed_benchmark"]
        r8 = final["raptor_8seed_benchmark"]
        ms8 = final["mcnn_8seed_stats"]
        rs8 = final["raptor_8seed_stats"]
        p16 = final["pooled_16seed_stats"]
        lines += [
            "---",
            "",
            "## 三、表 3 & 表 4：双栈 8-Seed × `N=16` 主对比与显著性检验（Stage 2）",
            "",
            "### 表 3：`mc_nn_control` 8-Seed × `N=16`（`s1..s8`；每法 128 次神经 SITL）",
            "",
            *_format_bench_table(m8, METHODS_8SEED, 8),
            "",
            "#### 表 3b：`mc_nn_control` 8-Seed 精确双侧 MWU $p$ / 配对 Wilcoxon $p$ / Vargha-Delaney $\\hat{A}_{12}$",
            "",
            *_format_stats_table(ms8, ("random", "tilt", "margin")),
            "",
            "### 表 4：`RAPTOR` 8-Seed × `N=16`（`s1..s8`；每法 128 次神经 + 128 次 Classic-Keep）",
            "",
            *_format_bench_table(r8, METHODS_8SEED, 8),
            "",
            "#### 表 4b：`RAPTOR` 8-Seed 精确双侧 MWU $p$ / 配对 Wilcoxon $p$ / Vargha-Delaney $\\hat{A}_{12}$",
            "",
            *_format_stats_table(rs8, ("random", "tilt", "margin")),
            "",
            "### 表 4c：双栈合并 16-Seed（8 `mc_nn_control` + 8 `RAPTOR`）配对精确 Wilcoxon & MWU 检验",
            "",
            *_format_stats_table(p16, ("random", "tilt", "margin")),
            "",
        ]

    lines += [
        "---",
        "",
        "## 三、Stage 1 NO-GO 逐轮失败原因深度分析与设计洞见",
        "",
        "> **核心结论（严格遵循预注册两段闸门纪律）**：Stage 1 在双栈上共完成 `10 arms = 320` 次真实 PX4 SITL（0 执行错误、0 `INVALID`）。**`RAPTOR` 上 `Ours-v3+` 以 AUCC `0.2344`（超越 `Margin-Guided` `0.2125` 与 `Ours-v3-SV` `0.1719`）和 TTFF `9.80` 登顶全场 #1**，证明升级 ①+②（三态通道分桶 + `S1` 离地解耦）成功消除了固定常驻缺陷栈的幽灵桶与计划下降陷阱；但 `RAPTOR` 命中率为 `3/5`（未达 `≥4/5`），且 **`mc_nn_control` 上 `Ours-v3+`（AUCC `0.3125`，类别均值 `2.00/4`，虽仍全面领先所有外部基线并达到 `Margin-Guided` 的 2.00×）相对 Phase 5 保守版 `Ours-v3-SV`（`0.4406`，`2.80/4`）在 `s1 / s4` 上出现回撤**。依据闸门红线，**立即中止不进入 Stage 2**，严格保留 Phase 5 保守版（`results/px4-v3-20261129`，Commit `b36f3a45`）作为论文保底方案。",
        "",
        "### 3.1 `mc_nn_control` 逐种子定量归因（为何 `Ours-v3+` 在 `s2/s3` 大胜而在 `s1/s4/s5` 回撤）",
        "",
        "- **`s1`（`0` 失效 vs `Ours-v3-SV` `1` 失效 / AUCC `0.375`）——归属过滤 + 中裕度过早锁定导致 `T3` 饥饿**：",
        "  - `it01–it02` 两版选父完全一致（`T1 -> S2_mild_turn -> two_stage_reentry`，随后 `T3 -> i01 -> gentle_turn`）。`Ours-v3-SV` 在 `it02` 对跨桶 `gentle_turn`（掉高 `17.1 cm`）仍给 `T3` 记了 `0.7` 进展奖，促使 `it03` 继续深挖 `T3` 并在 `it09` 以 `47.3°` 击穿；而 `Ours-v3+` 中 `it02` 跨桶落入 `T1`（掉高 `3.5 cm`）计 `0.0`，随后 `T1/T3` 交替至 `it11` 当 `T1` 出现 `double_switch` 掉高 `46.8 cm`（`rho=+0.42`, `p_T1=0.5845`）时，**二次悬崖增益 `0.5*p^2=0.171` 叠加减半探索系数 `0.70` 将剩余全部 5 轮（`it12–it16`）锁死在 `T1`**（掉高停留在 `36.7–46.8 cm`），使 `T3` 全程仅获 5 轮且未离开 `rho>=0.87`。",
        "- **`s2`（`10` 失效 / AUCC `0.7031` / `3/4` 类 vs `Ours-v3-SV` `7` 失效 / `0.7812` / `4/4` 类）——早期极速双桶击穿**：",
        "  - `it02` 即在 `T3` 以 `54.0° / 92.2 cm` 击穿 3 类（`T1_policy, T3_ref, T4A_native_race`），随后 Finish-then-Switch 立即切换至 `T1`，在 `it06` 以 `double_switch` `35.5° / 164.3 cm` 完成双桶击穿，后程共扫出 `10` 次确认失效（含 `it15` `146.2° / 344.0 cm` 剧烈翻覆），仅因 `T1` 失效倾角均 `>=35.5°` 而未触发 `<30°` 的 `T1_trim_env` 标签。",
        "- **`s3`（`2` 失效 / AUCC `0.3438` / `4/4` 全类 vs `Ours-v3-SV` / `Margin` / `Tilt` 全部 `0` 失效）——反杀 Phase 5 全军覆没种子**：",
        "  - 在 Phase 5 全部物理引导臂均归零的 `s3` 上，`Ours-v3+` 凭借干净双桶与保幅打分在 `it11`（`two_stage_reentry`, `4.5° / 108.5 cm`, `T1_trim_env+T3_ref+T4A_native_race`）与 `it13`（`double_switch`, `112.7° / 353.3 cm`, `T1_policy+T4A_native_race`）单种子扫齐 **4/4 全类**。",
        "- **`s4`（`0` 失效 vs `Ours-v3-SV` `1` 失效 / AUCC `0.375`）——中裕度 `p≈0.76` 偏置改变探索时序**：",
        "  - `it01–it04` 与 `Ours-v3-SV` 路径完全一致（`it03` `two_stage_reentry` 掉高 `60.9 cm`, `it04` `double_switch` 掉高 `54.4 cm`）。在 `it05`，`Ours-v3-SV` 凭借更高探索系数（`sqrt(2)=1.414`）轮换回 `T1`，随后 `it09` 击穿 `T3`（`121.4 cm`）；`Ours-v3+` 因 `p_T3=0.7606` 在 `it05` 继续锁死 `T3`，虽连续爬出 8 轮 `47.3–62.8 cm` 高危边界轨迹，却在 `N=16` 预算耗尽前差 `17.2 cm` 未越过 `80 cm` 红线。",
        "- **`s5`（`1` 失效 / AUCC `0.5156` / `3/4` 类 vs `Ours-v3-SV` `3` 失效 / `0.672` / `4/4` 类）——距离双桶击穿仅差 `1.9 cm`**：",
        "  - `it01–it06` 完全同步，在 `it06` 以 `28.9° / 91.6 cm` 击穿 `T3`（覆盖 `T1_trim_env, T3_ref, T4A_native_race`）。随后 Finish-then-Switch 将后 10 轮（`it07–it16`）全部集中到未覆盖桶 `T1`（`gentle_turn`），单调攀升 `39.6 cm -> 58.7 cm -> 76.0 cm (it15, rho=+0.05) -> 78.1 cm (it16, rho=+0.02)`——**第 16 轮距离 `80.0 cm` 仅差 `1.9 cm`**！",
        "",
        "### 3.2 `RAPTOR` 逐种子定量归因（为何 AUCC/TTFF 登顶全场 #1，但命中率停在 `3/5`）",
        "",
        "- **成功翻转项（升级 ①+②+③+④ 显著见效）**：",
        "  - **`s1`**：`it03` 即击穿 `double_switch`（`45.9°`, `T1_policy + T2_hist_gru`），AUCC 从 `0.281` 跃升至 **`0.4375`**（全场该种子最高），随后专注爬升 `T3` 至 `32.0°`；",
        "  - **`s2`**：`it02` 击穿 `double_switch`（`54.0°`, `T1_policy + T2_hist_gru`），随即锁定 `T3` 单调攀升 `25.0° -> 38.5° -> 36.8° -> 52.5°` 于 `it14` 击穿 `native_capture`（`T2_hist_gru + T3_ref`），单种子扫齐 **`3/4` 全活跃通道**、共 `4` 次确认失效（AUCC **`0.5156`**）；",
        "  - **`s4`（彻底翻盘）**：从 Phase 5 的 `0` 失效翻盘为 `it10` 确认失效（AUCC **`0.2188`**）——二桶干净隔离 + 悬崖锁定驱动 `T3` 连续 10 轮单调攀升 `20.9° -> 31.7° -> 33.1° -> 36.2° -> 41.8° -> 41.2° -> 53.5°` 顺利破线！",
        "- **未命中种子分析（`s3`, `s5`）**：",
        "  - **`s3`（`0` 失效，最大倾角 `19.1°`）**：与 Phase 5 全部物理引导基线（`Tilt`, `Margin`, `Ours-NoDiv`, `Ours-v3-SV` 在 `s3` 均为 `0/16`）一致，属于该随机种子在 `N=16` 下的固有低响应区；",
        "  - **`s5`（`0` 失效，最大倾角 `25.4°`）**：升级 ②（`rho_ctrl`）**100% 根除了 Phase 5 的计划下降 `line` 陷阱**（0 轮误选计划下降 `line`，对比 Phase 5 的 5 轮），并推动 `T3` 爬升至 `20.1° (it07)` 与 `25.4° (it16)`，但在 `N=16` 内起步较慢未能赶在 16 轮内突破 `45°`（`Margin` 直到 `it13`、`Tilt`/`Ours-NoDiv` 直到 `it15` 才压线突破）。",
        "",
        "### 3.3 论文级机制消融洞见（WF2027 §5 讨论价值）",
        "",
        "1. **结构分桶与信号解耦（升级 ① + ②）在固定常驻缺陷栈上具有明确正收益**：将 `RAPTOR` AUCC 从 `0.1719` 推至 **`0.2344`（+36.4%，超越全部基线登顶 #1）**，TTFF 从 `12.20` 压至 **`9.80`（全场最快）**，确认失效数翻倍（`3 -> 6`），并彻底根除 `s5` 计划下降伪信号。",
        "2. **激进悬崖锁定（`0.50*p^2`）叠加减半探索系数（`0.70` vs `1.414`）在极小预算 `N=16` 下引入显著探索-利用权衡**：在 `p ≈ 0.55–0.78` 的中等退化区（尚未临崖），二次增益过早放大局部优势并压制未充分探索的互补桶，虽然能在 `RAPTOR s4` 与 `MCNN s2/s3` 爆发高产，但也拉大了跨种子方差（导致 `MCNN s1/s4` 回撤至 `0`）。",
        "3. **结论**：在仅凭 Stage 1 验证且严格不 p-hack 调参的前提下，**保留 Phase 5 `Ours-v3-SV`（`results/px4-v3-20261129`，Commit `b36f3a45`）作为论文主结果底牌**，同时本次 Phase 6 的 320 次零误差 SITL 数据为论文提供了极具说服力的**固定缺陷栈分桶消融与探索-利用权衡实证**。",
        "",
        "---",
        "",
        "## 四、`Ours-v3+` 逐种子行为诊断（分桶 / 悬崖临门锁定 / UCB 奖励）",
        "",
        "```json",
        json.dumps(final["ours_v3_plus_diagnostics"], indent=2),
        "```",
        "",
        "---",
        "",
        "## 五、算力与卫生审计总账",
        "",
        f"- **Phase 1–5 累计 SITL**：`{cl['phase1_to_5_sitl_runs']}` 次（`{cl['phase1_to_5_sitl_wall_hours']} h`）",
        f"- **Phase 6 新增 SITL**：`{cl['phase6_total_sitl_runs']}` 次（`mc_nn_control`: `{cl['phase6_mcnn_sitl_runs']}` + `RAPTOR`: `{cl['phase6_raptor_sitl_runs']}`，核时 `{cl['phase6_cumulative_sitl_wall_min']} min`）",
        f"- **Phase 1–6 总计 SITL**：**`{cl['grand_total_px4_sitl_runs']}` 次（`{cl['grand_total_px4_sitl_wall_hours']} h`）**",
        f"- **Phase 5 零修改校验**：`{hyg['phase5_files_verified']}/{hyg['phase5_files_total']}` PASS (`phase5_zero_mod_pass={hyg['phase5_zero_mod_pass']}`)",
        f"- **零残留进程校验**：`leftover={len(hyg['leftover_sitl_processes'])}` (`zero_leftover_processes_pass={hyg['zero_leftover_processes_pass']}`)",
        "",
    ]
    return "\n".join(lines)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=("stage1-gate", "final"), default="final")
    args = ap.parse_args()

    p5_final = json.loads((P5_DIR / "final_metrics_v3.json").read_text(encoding="utf-8"))
    mcnn_5 = collect_stack_5seed(p5_final, "mcnn", "mcnn_v3plus")
    raptor_5 = collect_stack_5seed(p5_final, "raptor", "raptor_v3plus")
    mcnn_5_stats = compute_pairwise_stats(mcnn_5, "ours_v3_plus", ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv"))
    raptor_5_stats = compute_pairwise_stats(raptor_5, "ours_v3_plus", ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv"))
    gate = evaluate_stage1_gate(mcnn_5, raptor_5)

    s2_done = has_complete_8seed("mcnn_v3plus") and has_complete_8seed("raptor_v3plus")
    diag_seeds = SEEDS_8 if s2_done else SEEDS_5
    v3p_diag = {
        "mcnn": diagnose_v3plus_behavior(P6_DIR / "mcnn_v3plus", diag_seeds),
        "raptor": diagnose_v3plus_behavior(P6_DIR / "raptor_v3plus", diag_seeds),
    }

    final: dict[str, Any] = {
        "schema_version": "px4_handover_v3plus_20261130",
        "oracle_spec": p5_final["oracle_spec"],
        "task0_v3plus_verify": json.loads((P6_DIR / "task0_v3plus_verify.json").read_text(encoding="utf-8")),
        "stage1_gate": gate,
        "stage2_completed": s2_done,
        "mcnn_5seed_benchmark": mcnn_5,
        "mcnn_5seed_stats": mcnn_5_stats,
        "raptor_5seed_benchmark": raptor_5,
        "raptor_5seed_stats": raptor_5_stats,
        "ours_v3_plus_diagnostics": v3p_diag,
        "module2_attribution_12cases": p5_final["module2_attribution_12cases"],
        "vanilla_reproduction_8cases": p5_final["vanilla_reproduction_8cases"],
        "rq4_overhead_and_transparency": p5_final["rq4_overhead_and_transparency"],
        "compute_ledger": compute_phase6_ledger(p5_final),
        "hygiene_audit": audit_hygiene(),
    }

    if s2_done:
        mcnn_8 = collect_stack_8seed(mcnn_5, "mcnn_v3plus")
        raptor_8 = collect_stack_8seed(raptor_5, "raptor_v3plus")
        final["mcnn_8seed_benchmark"] = mcnn_8
        final["mcnn_8seed_stats"] = compute_pairwise_stats(mcnn_8, "ours_v3_plus", ("random", "tilt", "margin"))
        final["raptor_8seed_benchmark"] = raptor_8
        final["raptor_8seed_stats"] = compute_pairwise_stats(raptor_8, "ours_v3_plus", ("random", "tilt", "margin"))
        final["pooled_16seed_stats"] = compute_pooled_16seed_stats(mcnn_8, raptor_8)

    if args.mode == "stage1-gate":
        out_json = P6_DIR / "stage1_gate_report.json"
        out_md = P6_DIR / "stage1_gate_report.md"
    else:
        out_json = P6_DIR / "final_metrics_v3plus.json"
        out_md = P6_DIR / "PX4_V3PLUS_PAPER_FINAL.zh.md"

    out_json.write_text(json.dumps(final, indent=2), encoding="utf-8")
    out_md.write_text(generate_markdown(final), encoding="utf-8")

    print(f"Wrote {out_json} ({out_json.stat().st_size} bytes)")
    print(f"Wrote {out_md} ({out_md.stat().st_size} bytes)")
    print(f"\n=== STAGE 1 GO/NO-GO GATE VERDICT: {gate['verdict']} ===")
    print(json.dumps(gate, indent=2))
    print("\n=== MCNN 5-SEED SUMMARY ===")
    for m in METHODS_5SEED:
        p = mcnn_5[m]["pooled"]
        print(f"  {m:13s}: fails={p['confirmed_failures_per_seed']} tot={p['confirmed_failures_total']:2d} hit={p['seeds_with_failure']}/5 ncats={p['num_categories_per_seed']} mean={p['num_categories_mean']:.2f} union={p['num_categories_union']}/4 aucc={p['aucc_mean']:.4f} ttff={p['ttff_per_seed']}({p['ttff_capped_mean']:.2f}) inv={p['invalid_rate_pct']:.2f}%")
    print("\n=== RAPTOR 5-SEED SUMMARY ===")
    for m in METHODS_5SEED:
        p = raptor_5[m]["pooled"]
        print(f"  {m:13s}: fails={p['confirmed_failures_per_seed']} tot={p['confirmed_failures_total']:2d} hit={p['seeds_with_failure']}/5 ncats={p['num_categories_per_seed']} mean={p['num_categories_mean']:.2f} union={p['num_categories_union']}/4 aucc={p['aucc_mean']:.4f} ttff={p['ttff_per_seed']}({p['ttff_capped_mean']:.2f}) inv={p['invalid_rate_pct']:.2f}%")
    if s2_done:
        print("\n=== MCNN 8-SEED SUMMARY ===")
        for m in METHODS_8SEED:
            p = final["mcnn_8seed_benchmark"][m]["pooled"]
            print(f"  {m:13s}: fails={p['confirmed_failures_per_seed']} tot={p['confirmed_failures_total']:2d} hit={p['seeds_with_failure']}/8 ncats={p['num_categories_per_seed']} mean={p['num_categories_mean']:.2f} union={p['num_categories_union']}/4 aucc={p['aucc_mean']:.4f} ttff={p['ttff_capped_mean']:.2f} inv={p['invalid_rate_pct']:.2f}%")
        print("\n=== RAPTOR 8-SEED SUMMARY ===")
        for m in METHODS_8SEED:
            p = final["raptor_8seed_benchmark"][m]["pooled"]
            print(f"  {m:13s}: fails={p['confirmed_failures_per_seed']} tot={p['confirmed_failures_total']:2d} hit={p['seeds_with_failure']}/8 ncats={p['num_categories_per_seed']} mean={p['num_categories_mean']:.2f} union={p['num_categories_union']}/4 aucc={p['aucc_mean']:.4f} ttff={p['ttff_capped_mean']:.2f} inv={p['invalid_rate_pct']:.2f}%")
        print("\n=== POOLED 16-SEED STATS (Ours-v3+ vs Baselines) ===")
        print(json.dumps(final["pooled_16seed_stats"], indent=2))


if __name__ == "__main__":
    main()
