#!/usr/bin/env python3
"""
Final Sealed Dual-Stack Comparative Analysis for PX4 `mc_nn_control` & `mc_raptor`.

Frozen Main Method (`Ours`): `SingleObj_HxNC`
  - LHS4 zero-prior stratified cold start (t=1..4)
  - Matched-prefix 6-DoF twin differential Oracle (eps=0.05)
  - Q(c) = 0.5 * (rank(H_mod_sum_prod) + rank_K(e_late)) (NO 16-cell coverage map)
  - 4-block margin-adaptive Gaussian + 35% non-regressive pure momentum, lin025, fail_policy=keep

Arms evaluated under 100% unified metrics (including offline deduplicated `Mech` diversity,
16-cell FailCells & Top-2% concentration, exact permutation Mann-Whitney p, exact paired
Wilcoxon wp, and Vargha-Delaney A12):
  1. SingleObj_HxNC  (Ours — locked cross-platform main method, px4_phase2_qd/)
  2. SA-TaLiRo       (S-TaLiRo style Simulated Annealing baseline, px4_phase2_qd/)
  3. Random-Uniform  (uniform random baseline, px4_paper/ reused)
  4. SingleObj_Hx    (ablation: without e_late, px4_phase2_qd/)
  5. ICov2_HxNC      (ablation: with 16-cell coverage map + e_late, px4_phase2_qd/)
  6. ICov2_Hx        (ablation: with 16-cell coverage map only, px4_phase2_qd/)
  7. Abl-HardMin-STL (ablation: traditional hard-min STL + Benign3, px4_paper/ reused)

Unified Mechanism-Level Diversity `Mech`:
  - Deduplicated count of distinct `(failure_switch_stage, primary_violated_channel)` tuples
    across all FAILURE runs in a campaign.
  - Switch stage is determined from exact first 6-DoF violation timestamp `t_viol` on W=[0, t_eval_end]:
      * `K1`         : k_switches == 1, OR k_switches == 2 with t_viol < t_exit1 (failed during
                       initial C->N takeover before N->C return ever occurred; deduplicated with K1).
      * `K2_return`  : k_switches == 2 and t_exit1 <= t_viol < t_sw2 (failed during N->C return).
      * `K2_reentry` : k_switches == 2 and t_viol >= t_sw2 (failed after second C->N re-entry).
  - Primary violated physical channel in `{z, xy, theta, omega}`:
      * Primary definition: first-breached channel (argmin of instantaneous margins at t_viol).
      * Cross-check logged as `mech_dom`: `(stage, dominant_modality_N)` using global-window min channel.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS_DIR))

from common_env import PAPER_ROOT, PHASE2_QD_ROOT, scenario_schedule
from fuzzer_core import PHASE2_SEEDS
from oracle_and_extract import (
    E_XY_MAX_M,
    E_Z_MAX_M,
    H_MIN_M,
    OMEGA_XY_MAX_DEG_S,
    OMEGA_Z_MAX_DEG_S,
    THETA_MAX_DEG,
    Z_NOM_M,
    _cross_track_dist_xy,
    compute_interface_cell,
    compute_non_contraction_features,
)
from analyze_phase2_qd import (
    exact_mann_whitney_p,
    exact_wilcoxon_p,
    vargha_delaney_a12,
)

SEALED_ARMS: tuple[tuple[str, str, str], ...] = (
    # (display_name, source_tag, slug)
    ("SingleObj_HxNC", "phase2", "singleobj_hxnc"),
    ("SA-TaLiRo", "phase2", "sa_taliro"),
    ("Random-Uniform", "paper", "random_uniform"),
    ("SingleObj_Hx", "phase2", "singleobj_hx"),
    ("ICov2_HxNC", "phase2", "icov2_hxnc"),
    ("ICov2_Hx", "phase2", "icov2_hx"),
    ("Abl-HardMin-STL", "paper", "abl_hardmin_stl"),
)

MAIN_ARM = "SingleObj_HxNC"


def _resolve_pair_files(stack: str, source_tag: str, camp_dir: Path, pair_id: str) -> tuple[Path, Path]:
    """Locate (json_path, npz_path) in campaign dir or corresponding shared init folder."""
    jp = camp_dir / "json" / f"{pair_id}.json"
    npzp = camp_dir / "npz" / f"{pair_id}.npz"
    if jp.exists() and npzp.exists():
        return jp, npzp
    if source_tag == "phase2":
        shared = PHASE2_QD_ROOT / stack / "shared_lhs4"
    else:
        shared = PAPER_ROOT / stack / "shared_init"
    jp2 = shared / "json" / f"{pair_id}.json"
    npzp2 = shared / "npz" / f"{pair_id}.npz"
    if jp2.exists() and npzp2.exists():
        return jp2, npzp2
    raise FileNotFoundError(f"Could not resolve pair files for {pair_id} under {camp_dir} or {shared}")


def compute_mech_from_pair(summary: dict[str, Any], npz_path: Path) -> dict[str, Any]:
    """
    Compute exact deduplicated `(stage, channel)` mechanism signature for a FAILURE pair.
    Returns stage in {'K1', 'K2_return', 'K2_reentry'}, first_channel in {'z', 'xy', 'theta', 'omega'},
    dom_channel (global-window argmin), and t_viol_s.
    """
    verdict = str(summary["oracle"]["verdict"])
    if verdict != "FAILURE":
        return {
            "stage": None,
            "first_channel": None,
            "dom_channel": None,
            "mech_sig": None,
            "mech_dom_sig": None,
            "t_viol_s": None,
        }

    sc = summary["scenario"]
    k_sw = int(sc.get("k_switches", 1))
    tinfo = summary.get("timing", {})
    dom_mod = str(summary["handover"].get("dominant_modality", "hard"))

    z = np.load(npz_path)
    t = z["t_rel_s"].astype(np.float64)
    pos = z["pos_N"].astype(np.float64)
    rpos = z["ref_pos"].astype(np.float64)
    path_xy = z["path_xy"].astype(np.float64)
    tilt = z["tilt_deg_N"].astype(np.float64)
    om = z["omega_N"].astype(np.float64)
    t_end = float(z["t_eval_end_N_s"][0]) if "t_eval_end_N_s" in z else float(tinfo.get("t_eval_end_N_s", float(t[-1])))

    w = (t >= -1e-6) & (t <= t_end + 1e-6)
    tw = t[w]
    if len(tw) == 0:
        t_viol = 0.0
        first_ch = dom_mod if dom_mod in ("z", "xy", "theta", "omega") else "z"
    else:
        p_w = pos[w]
        rp_w = rpos[w]
        tilt_w = tilt[w]
        om_w = om[w]

        h_w = -p_w[:, 2]
        h_ref_w = -rp_w[:, 2]
        rz = np.minimum(1.0 - np.abs(h_w - h_ref_w) / E_Z_MAX_M, (h_w - H_MIN_M) / (Z_NOM_M - H_MIN_M))
        d_xy = _cross_track_dist_xy(p_w[:, :2], path_xy)
        rxy = 1.0 - d_xy / E_XY_MAX_M
        rth = 1.0 - tilt_w / THETA_MAX_DEG
        om_deg = np.degrees(om_w)
        rom = 1.0 - np.maximum(
            np.abs(om_deg[:, 2]) / OMEGA_Z_MAX_DEG_S,
            np.hypot(om_deg[:, 0], om_deg[:, 1]) / OMEGA_XY_MAX_DEG_S,
        )

        # Stack [4, M] for exact first violation detection
        mat = np.vstack([rz, rxy, rth, rom])
        nonfin = np.any(~np.isfinite(mat), axis=0)
        rmin = np.where(nonfin, -1.0, np.min(mat, axis=0))
        viol_idx = np.where(rmin <= 0.0)[0]
        names = ("z", "xy", "theta", "omega")
        if len(viol_idx) > 0:
            i0 = int(viol_idx[0])
            t_viol = float(tw[i0])
            col = mat[:, i0]
            if np.all(np.isfinite(col)):
                first_ch = names[int(np.argmin(col))]
            else:
                first_ch = dom_mod if dom_mod in names else "z"
        else:
            # Rare hard-abort (e.g. failsafe/disarm) before continuous threshold crossed
            t_viol = float(tw[-1])
            first_ch = dom_mod if dom_mod in names else "z"

    if k_sw == 1:
        stage = "K1"
    else:
        sw_times = tinfo.get("switch_times_rel_s")
        if sw_times is None and "switch_times_rel_s" in z:
            sw_times = [float(x) for x in z["switch_times_rel_s"]]
        nom_ex1 = float(sc.get("dwell_s", 0.0))
        nom_sw2 = nom_ex1 + float(sc.get("gap_s", 0.0))
        ex1 = tinfo.get("exit1_rel_s")
        ex1_eff = float(ex1) if ex1 is not None else nom_ex1
        sw2_eff = float(sw_times[1]) if (sw_times is not None and len(sw_times) >= 2) else nom_sw2
        if t_viol < ex1_eff - 1e-6:
            # Failed during initial C->N entry before N->C return ever executed -> deduplicated as K1
            stage = "K1"
        elif t_viol < sw2_eff - 1e-6:
            stage = "K2_return"
        else:
            stage = "K2_reentry"

    dom_ch = dom_mod if dom_mod in ("z", "xy", "theta", "omega") else first_ch
    return {
        "stage": stage,
        "first_channel": first_ch,
        "dom_channel": dom_ch,
        "mech_sig": f"{stage}:{first_ch}",
        "mech_dom_sig": f"{stage}:{dom_ch}",
        "t_viol_s": round(float(t_viol), 4),
    }


def _load_arm_seed_history(
    stack: str,
    display_name: str,
    source_tag: str,
    slug: str,
    seed: int,
    budget: int,
    mech_cache: dict[str, dict[str, Any]],
    cell_cache: dict[str, dict[str, Any]],
) -> list[dict[str, Any]]:
    base_root = PHASE2_QD_ROOT if source_tag == "phase2" else PAPER_ROOT
    camp_dir = base_root / stack / "campaigns" / f"{slug}_s{seed}"
    ckpt = json.loads((camp_dir / "checkpoint.json").read_text(encoding="utf-8"))
    hist_raw = ckpt["history"][:budget]
    out: list[dict[str, Any]] = []

    for h in hist_raw:
        pid = str(h["pair_id"])
        jp, npzp = _resolve_pair_files(stack, source_tag, camp_dir, pid)
        cache_key = str(jp.resolve())

        rec = dict(h)
        # Ensure cell_label & e_late are computed identically under Phase 2 locked rule for paper arms too
        if source_tag == "paper" or "cell_label" not in rec:
            if cache_key not in cell_cache:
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
                cell_cache[cache_key] = {
                    "cell_id": int(ic["cell_id"]),
                    "cell_label": str(ic["cell_label"]),
                    "e_late": float(nc["e_late"]),
                }
            rec["cell_id"] = cell_cache[cache_key]["cell_id"]
            rec["cell_label"] = cell_cache[cache_key]["cell_label"]
            rec["e_late"] = cell_cache[cache_key]["e_late"]

        # Unified offline Mech calculation (cached per unique physical trajectory)
        if cache_key not in mech_cache:
            d = json.loads(jp.read_text(encoding="utf-8"))
            mech_cache[cache_key] = compute_mech_from_pair(d, npzp)
        rec["mech"] = mech_cache[cache_key]
        out.append(rec)

    return out


def _audit_sa_taliro_hygiene(stack: str) -> dict[str, Any]:
    stack_dir = PHASE2_QD_ROOT / stack
    sa_jsons = sorted((stack_dir / "campaigns").glob("sa_taliro_s*/json/*.json"))
    bad_params, runner_exc = 0, 0
    cmd0s, pre_dps = [], []
    eps_global = {e: Counter() for e in ("0.03", "0.05", "0.10")}
    for jp in sa_jsons:
        d = json.loads(jp.read_text(encoding="utf-8"))
        if d.get("runner_exception_invalid"):
            runner_exc += 1
        cr = d.get("timing", {}).get("switch_cmd_rel_s", [])
        if cr:
            cmd0s.append(abs(float(cr[0])))
        pa = d.get("prefix_audit", {})
        if "max_dp_m" in pa:
            pre_dps.append(float(pa["max_dp_m"]))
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
    return {
        "n_unique_jsons": len(sa_jsons),
        "runner_exceptions": runner_exc,
        "bad_params": bad_params,
        "cmd_rel_0_gt_015s": int(sum(1 for x in cmd0s if x > 0.15)),
        "cmd_rel_0_p95_s": round(float(np.percentile(cmd0s, 95)), 4) if cmd0s else None,
        "cmd_rel_0_max_s": round(float(np.max(cmd0s)), 4) if cmd0s else None,
        "pre_dp_median_m": round(float(np.median(pre_dps)), 4) if pre_dps else None,
        "pre_dp_p95_m": round(float(np.percentile(pre_dps, 95)), 4) if pre_dps else None,
        "pre_dp_max_m": round(float(np.max(pre_dps)), 4) if pre_dps else None,
        "eps_global": {k: dict(v) for k, v in eps_global.items()},
    }


def analyze_stack_sealed(stack: str) -> dict[str, Any]:
    budget = 24 if stack == "mc_nn_control" else 30
    sa_hyg = _audit_sa_taliro_hygiene(stack)
    sa_sum_path = PHASE2_QD_ROOT / stack / "sa_taliro_summary.json"
    sa_wall_min = float(json.loads(sa_sum_path.read_text(encoding="utf-8"))["total_wall_min"]) if sa_sum_path.exists() else None

    mech_cache: dict[str, dict[str, Any]] = {}
    cell_cache: dict[str, dict[str, Any]] = {}
    arm_reports: dict[str, Any] = {}

    for display_name, source_tag, slug in SEALED_ARMS:
        seed_metrics = []
        cum_fail_curves = []
        union_sigs: set[str] = set()
        union_mechs: set[str] = set()
        union_mechs_dom: set[str] = set()
        union_cells: set[str] = set()
        union_fail_cells: set[str] = set()
        mech_counts_global = Counter()
        stage_counts_global = Counter()
        sa_acc_total, sa_rej_total = 0, 0

        for seed in PHASE2_SEEDS:
            hist = _load_arm_seed_history(
                stack, display_name, source_tag, slug, seed, budget, mech_cache, cell_cache
            )
            cf, mr = 0, float("inf")
            ttff = None
            sigs: set[str] = set()
            mechs: set[str] = set()
            mechs_dom: set[str] = set()
            cell_counts = Counter()
            fail_cell_counts = Counter()
            n_inv, sr_fail, sr_fp = 0, 0, 0
            cum_f = []

            for h in hist:
                t = int(h["iter"])
                v = str(h["verdict"])
                if v == "INVALID":
                    n_inv += 1
                if h.get("single_run_fail"):
                    sr_fail += 1
                if h.get("single_run_fp_at_005"):
                    sr_fp += 1
                if display_name == "SA-TaLiRo" and h.get("selection"):
                    if h["selection"].get("accepted"):
                        sa_acc_total += 1
                    else:
                        sa_rej_total += 1
                if v in ("PASS", "FAILURE"):
                    cl = str(h["cell_label"])
                    cell_counts[cl] += 1
                    union_cells.add(cl)
                    mr = min(mr, float(h["rho_N"]))
                if v == "FAILURE":
                    cf += 1
                    if ttff is None:
                        ttff = t
                    if h.get("failure_signature"):
                        sigs.add(str(h["failure_signature"]))
                        union_sigs.add(str(h["failure_signature"]))
                    ms = h["mech"]["mech_sig"]
                    mds = h["mech"]["mech_dom_sig"]
                    st = h["mech"]["stage"]
                    if ms:
                        mechs.add(ms)
                        union_mechs.add(ms)
                        mech_counts_global[ms] += 1
                    if mds:
                        mechs_dom.add(mds)
                        union_mechs_dom.add(mds)
                    if st:
                        stage_counts_global[st] += 1
                    fail_cell_counts[str(h["cell_label"])] += 1
                    union_fail_cells.add(str(h["cell_label"]))
                cum_f.append(cf)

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
                "mech": len(mechs),
                "mech_list": sorted(mechs),
                "mech_dom": len(mechs_dom),
                "mech_dom_list": sorted(mechs_dom),
                "div_sig": len(sigs),
                "signatures": sorted(sigs),
                "auc_fail": float(sum(cum_f)),
                "cell_cov": len(cell_counts),
                "fail_cells": len(fail_cell_counts),
                "top2_share_pct": round(top2_pct, 1),
                "final_min_rho_N": round(mr, 4) if math.isfinite(mr) else 1.0,
                "n_sr_fail": sr_fail,
                "n_sr_fp": sr_fp,
                "cum_fail_curve": cum_f,
            })
            cum_fail_curves.append(cum_f)

        hits = [m["hit"] for m in seed_metrics]
        th = [m["ttff"] for m in seed_metrics if m["ttff"] is not None]
        tc = [m["ttff_censored"] for m in seed_metrics]
        cfs = [m["n_failure"] for m in seed_metrics]
        mchs = [m["mech"] for m in seed_metrics]
        mchd = [m["mech_dom"] for m in seed_metrics]
        divs = [m["div_sig"] for m in seed_metrics]
        aucs = [m["auc_fail"] for m in seed_metrics]
        ccovs = [m["cell_cov"] for m in seed_metrics]
        fcovs = [m["fail_cells"] for m in seed_metrics]
        top2s = [m["top2_share_pct"] for m in seed_metrics]
        vals = [m["valid_pct"] for m in seed_metrics]

        arm_reports[display_name] = {
            "source": source_tag,
            "hit_count": int(sum(hits)),
            "hit_pct": round(100.0 * sum(hits) / len(hits), 1),
            "ttff_hit_mean": round(float(np.mean(th)), 2) if th else None,
            "ttff_censored_mean": round(float(np.mean(tc)), 2),
            "n_failure_mean": round(float(np.mean(cfs)), 2),
            "n_failure_std": round(float(np.std(cfs, ddof=0)), 2),
            "n_failure_per_seed": cfs,
            "mech_mean": round(float(np.mean(mchs)), 2),
            "mech_std": round(float(np.std(mchs, ddof=0)), 2),
            "mech_per_seed": mchs,
            "mech_union": len(union_mechs),
            "mech_union_list": sorted(union_mechs),
            "mech_counts": dict(sorted(mech_counts_global.items())),
            "mech_stage_counts": dict(sorted(stage_counts_global.items())),
            "mech_dom_mean": round(float(np.mean(mchd)), 2),
            "mech_dom_union": len(union_mechs_dom),
            "div_sig_mean": round(float(np.mean(divs)), 2),
            "div_sig_std": round(float(np.std(divs, ddof=0)), 2),
            "div_sig_union": len(union_sigs),
            "union_signatures": sorted(union_sigs),
            "auc_fail_mean": round(float(np.mean(aucs)), 2),
            "auc_fail_std": round(float(np.std(aucs, ddof=0)), 2),
            "cell_cov_mean": round(float(np.mean(ccovs)), 2),
            "cell_cov_union": len(union_cells),
            "fail_cells_mean": round(float(np.mean(fcovs)), 2),
            "fail_cells_union": len(union_fail_cells),
            "top2_share_mean_pct": round(float(np.mean(top2s)), 1),
            "valid_pct": round(float(np.mean(vals)), 2),
            "single_run_fail_total": int(sum(m["n_sr_fail"] for m in seed_metrics)),
            "single_run_fp_total": int(sum(m["n_sr_fp"] for m in seed_metrics)),
            "mean_cum_fail_curve": [round(float(x), 3) for x in np.mean(np.array(cum_fail_curves, dtype=np.float64), axis=0)],
            "sa_accept_total": sa_acc_total if display_name == "SA-TaLiRo" else None,
            "sa_reject_total": sa_rej_total if display_name == "SA-TaLiRo" else None,
            "per_seed": seed_metrics,
        }

    # Exact paired & unpaired nonparametric tests: Ours (SingleObj_HxNC) vs every other arm
    stat_tests: dict[str, Any] = {}
    main_ps = arm_reports[MAIN_ARM]["per_seed"]
    for display_name, _, _ in SEALED_ARMS:
        if display_name == MAIN_ARM:
            continue
        other_ps = arm_reports[display_name]["per_seed"]
        res_pair: dict[str, Any] = {}
        for metric_key, label in [
            ("n_failure", "fail"),
            ("auc_fail", "auc"),
            ("mech", "mech"),
            ("div_sig", "div"),
            ("fail_cells", "fail_cells"),
            ("ttff_censored", "ttff_cen"),
        ]:
            x = [float(m[metric_key]) for m in main_ps]
            y = [float(m[metric_key]) for m in other_ps]
            res_pair[label] = {
                "a12": round(vargha_delaney_a12(x, y), 3),
                "mw_p": round(exact_mann_whitney_p(x, y), 4),
                "wilcoxon_p": round(exact_wilcoxon_p(x, y), 4),
            }
        stat_tests[f"Ours_vs_{display_name}"] = res_pair

    # Also test SA-TaLiRo vs Random-Uniform for completeness
    sa_ps = arm_reports["SA-TaLiRo"]["per_seed"]
    ru_ps = arm_reports["Random-Uniform"]["per_seed"]
    stat_tests["SA-TaLiRo_vs_Random-Uniform"] = {
        label: {
            "a12": round(vargha_delaney_a12([float(m[k]) for m in sa_ps], [float(m[k]) for m in ru_ps]), 3),
            "mw_p": round(exact_mann_whitney_p([float(m[k]) for m in sa_ps], [float(m[k]) for m in ru_ps]), 4),
            "wilcoxon_p": round(exact_wilcoxon_p([float(m[k]) for m in sa_ps], [float(m[k]) for m in ru_ps]), 4),
        }
        for k, label in [("n_failure", "fail"), ("auc_fail", "auc"), ("mech", "mech"), ("div_sig", "div"), ("fail_cells", "fail_cells")]
    }

    return {
        "stack": stack,
        "budget": budget,
        "main_arm": MAIN_ARM,
        "sa_taliro_wall_min": sa_wall_min,
        "sa_taliro_hygiene": sa_hyg,
        "arms": arm_reports,
        "stat_tests": stat_tests,
    }


def _print_stack_table(rep: dict[str, Any]) -> None:
    st = rep["stack"]
    h = rep["sa_taliro_hygiene"]
    print(f"\n{'='*125}")
    print(f"FINAL SEALED ANALYSIS: {st} (5 seeds x N={rep['budget']}, Main=SingleObj_HxNC)")
    print(f"{'='*125}")
    print(
        f"SA-TaLiRo Hygiene: n={h['n_unique_jsons']} exc={h['runner_exceptions']} bad_params={h['bad_params']} "
        f"| |cmd_rel[0]|>0.15s={h['cmd_rel_0_gt_015s']} (p95={h['cmd_rel_0_p95_s']}s max={h['cmd_rel_0_max_s']}s) "
        f"| pre_dp med={h['pre_dp_median_m']}m max={h['pre_dp_max_m']}m | wall={rep['sa_taliro_wall_min']} min"
    )
    print(
        f"{'Arm':18s} | {'Hit':4s} | {'TTFF(h/c)':9s} | {'Fail(m+-s)':12s} | {'PerSeed':18s} | "
        f"{'Mech(m/u)':9s} | {'Div(m/u)':8s} | {'AUC_F':12s} | {'FCells':7s} | {'Top2%':6s} | {'Val%':5s}"
    )
    for display_name, _, _ in SEALED_ARMS:
        a = rep["arms"][display_name]
        tag = f"{display_name}*" if display_name == MAIN_ARM else display_name
        th_s = f"{a['ttff_hit_mean']:.1f}" if a["ttff_hit_mean"] is not None else "None"
        print(
            f"{tag:18s} | {a['hit_count']}/5  | {th_s:>4s}/{a['ttff_censored_mean']:<4.1f} | "
            f"{a['n_failure_mean']:5.2f}+-{a['n_failure_std']:<5.2f} | {str(a['n_failure_per_seed']):18s} | "
            f"{a['mech_mean']:4.2f}/{a['mech_union']:<4d} | {a['div_sig_mean']:4.2f}/{a['div_sig_union']:<3d} | "
            f"{a['auc_fail_mean']:5.1f}+-{a['auc_fail_std']:<5.1f} | {a['fail_cells_mean']:3.1f}/{a['fail_cells_union']:<3d} | "
            f"{a['top2_share_mean_pct']:5.1f}% | {a['valid_pct']:5.1f}"
        )
    print("\n--- Exact Nonparametric Tests (Ours = SingleObj_HxNC vs Baselines) ---")
    for k, v in rep["stat_tests"].items():
        print(
            f"  {k:32s} | Fail: A12={v['fail']['a12']:.3f} p={v['fail']['mw_p']:.4f} wp={v['fail']['wilcoxon_p']:.4f} "
            f"| AUC: A12={v['auc']['a12']:.3f} p={v['auc']['mw_p']:.4f} wp={v['auc']['wilcoxon_p']:.4f} "
            f"| Mech: A12={v['mech']['a12']:.3f} p={v['mech']['mw_p']:.4f} wp={v['mech']['wilcoxon_p']:.4f} "
            f"| FCells: A12={v['fail_cells']['a12']:.3f} wp={v['fail_cells']['wilcoxon_p']:.4f}"
        )
    print("\n--- Mech Breakdown (stage:channel counts across 5 seeds) ---")
    for display_name, _, _ in SEALED_ARMS:
        a = rep["arms"][display_name]
        print(f"  {display_name:18s} | union({a['mech_union']})={a['mech_union_list']} | counts={a['mech_counts']}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stacks", nargs="+", default=["mc_nn_control", "mc_raptor"])
    args = ap.parse_args()

    full: dict[str, Any] = {}
    for st in args.stacks:
        rep = analyze_stack_sealed(st)
        full[st] = rep
        _print_stack_table(rep)

    out_path = PHASE2_QD_ROOT / "final_sealed_analysis.json"
    out_path.write_text(json.dumps(full, indent=2), encoding="utf-8")
    print(f"\nSaved final sealed analysis -> {out_path}")


if __name__ == "__main__":
    main()
