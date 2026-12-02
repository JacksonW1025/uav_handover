#!/usr/bin/env python3
"""
Phase 8 Track 0: Zero-Simulation Wall-Clock Overhead & Classic-Keep Budget Fairness Audit.
Strictly read-only scan over phase5_v3_paper/, phase6_v3plus/, and phase7_px4_strengthen/.
Outputs: phase8_px4_polish/track0_overhead_fairness.json
"""

from __future__ import annotations

import json
import math
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P6_DIR = PILOT_DIR / "phase6_v3plus"
P7_DIR = PILOT_DIR / "phase7_px4_strengthen"
P8_DIR = PILOT_DIR / "phase8_px4_polish"

OFFICIAL_LABEL = {
    "random": "Random",
    "tilt": "Tilt",
    "margin": "Margin",
    "ours_nodiv": "HP-Flat",
    "ours_v3_sv": "HandoverProbe",
    "ours_v3_plus": "HP-CliffLock",
}


def dist_stats(vals: list[float]) -> dict[str, Any]:
    if not vals:
        return {"n": 0, "mean": None, "std": None, "median": None, "q25": None, "q75": None, "iqr": None, "min": None, "max": None, "sum_s": 0.0, "sum_h": 0.0}
    arr = np.asarray(vals, dtype=np.float64)
    q25, med, q75 = np.percentile(arr, [25.0, 50.0, 75.0])
    return {
        "n": int(len(arr)),
        "mean": round(float(np.mean(arr)), 2),
        "std": round(float(np.std(arr)), 2),
        "median": round(float(med), 2),
        "q25": round(float(q25), 2),
        "q75": round(float(q75), 2),
        "iqr": round(float(q75 - q25), 2),
        "min": round(float(np.min(arr)), 2),
        "max": round(float(np.max(arr)), 2),
        "sum_s": round(float(np.sum(arr)), 1),
        "sum_h": round(float(np.sum(arr)) / 3600.0, 3),
    }


def mcnn_phys_prefix_key(g: dict[str, Any], merge_double_to_straight: bool = True, quantize: float | None = None) -> tuple[Any, ...]:
    """
    Canonical key of all parameters that actually affect the Classic-Keep trajectory physics on mc_nn_control.
    Excludes handover-only params (tau_sw_s, neural1_dur_s, classic_gap_s) that only alter switch timing / eval window.
    """
    fam = g["family"]
    def q(v: float, step: float = 1.0) -> float:
        x = float(v)
        if quantize is None:
            return round(x, 4)
        s = quantize * step
        return round(round(x / s) * s, 4)

    env = (
        q(g.get("wind_speed_m_s", 0.0), 9.0),
        q(g.get("wind_angle_deg", 180.0), 360.0) if float(g.get("wind_speed_m_s", 0.0)) > 1e-4 else 0.0,
        q(g.get("payload_mass_kg", 0.0), 0.65),
        q(g.get("payload_offset_x", 0.0), 0.07) if float(g.get("payload_mass_kg", 0.0)) > 1e-4 else 0.0,
        q(g.get("payload_offset_y", 0.0), 0.07) if float(g.get("payload_mass_kg", 0.0)) > 1e-4 else 0.0,
    )
    if fam == "straight_brake" or (merge_double_to_straight and fam == "double_switch"):
        return (
            "straight_brake_base" if merge_double_to_straight else fam,
            q(g["speed_m_s"], 4.7),
            q(g["t_accel_s"], 1.6),
            q(g["t_brake_s"], 3.2),
            q(g["t_decel_s"], 1.5),
            env,
        )
    if fam == "gentle_turn":
        return (
            "gentle_turn",
            q(g["speed_m_s"], 4.7),
            q(g["t_accel_s"], 1.6),
            q(g["turn_radius_m"], 6.0),
            q(g["t_turn_start_s"], 1.2),
            q(g["t_brake_s"], 3.2),
            q(g["t_decel_s"], 1.5),
            env,
        )
    if fam == "two_stage_reentry":
        return (
            "two_stage_reentry",
            q(g["stale_distance_m"], 3.5),
            q(g["transit_speed_m_s"], 2.4),
            bool(g.get("moving_reentry", False)),
            env,
        )
    # double_switch if not merged
    return (
        fam,
        q(g["speed_m_s"], 4.7),
        q(g["t_accel_s"], 1.6),
        q(g["t_brake_s"], 3.2),
        q(g["t_decel_s"], 1.5),
        env,
    )


def raptor_phys_prefix_key(g: dict[str, Any], merge_knot_families: bool = True, quantize: float | None = None) -> tuple[Any, ...]:
    """
    Canonical key of all parameters affecting Classic-Keep physics on RAPTOR.
    In RaptorFuzzRunner (arm='classic_keep'):
      - build_raptor_knots uses ONLY (knot_type, speed_m_s, t_accel_s or turn_radius_m/turn_sign, yaw_offset_deg, climb_z_m)
      - line and native_capture generate IDENTICAL Hermite knots
      - turn and double_switch generate IDENTICAL Hermite knots
      - sp_rate_hz sets OFFBOARD publishing rate
      - tau_sw_s, resume_after_s, neural1_dur_s, classic_gap_s do NOT change the classic trajectory!
    """
    fam = g["family"]
    def q(v: float, step: float = 1.0) -> float:
        x = float(v)
        if quantize is None:
            return round(x, 4)
        s = quantize * step
        return round(round(x / s) * s, 4)

    if fam in ("line", "native_capture"):
        kfam = "line_knot" if merge_knot_families else fam
        return (
            kfam,
            q(g["speed_m_s"], 2.6),
            q(g["t_accel_s"], 1.5),
            q(g.get("yaw_offset_deg", 0.0), 90.0),
            q(g.get("climb_z_m", 0.0), 2.0),
            q(g.get("sp_rate_hz", 50.0), 96.0),
        )
    kfam = "turn_knot" if merge_knot_families else fam
    return (
        kfam,
        q(g["speed_m_s"], 2.6),
        q(g["turn_radius_m"], 2.65),
        1 if float(g.get("turn_sign", 1.0)) >= 0 else -1,
        q(g.get("yaw_offset_deg", 0.0), 90.0),
        q(g.get("climb_z_m", 0.0), 2.0),
        q(g.get("sp_rate_hz", 50.0), 96.0),
    )


def load_paired_records() -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """
    Load all unique always-paired iteration records across Phase 5, Phase 6, Phase 7.
    Deduplicates RAPTOR it=1..16 (present in both phase5_v3_paper/raptor_v3 and phase7_px4_strengthen/raptor_b32).
    """
    mcnn_recs: list[dict[str, Any]] = []
    raptor_recs: list[dict[str, Any]] = []

    # MCNN: phase5_v3_paper/mcnn_v3 (16 fresh arms) + phase6_v3plus/mcnn_v3plus (5 arms) + phase7_px4_strengthen/mcnn_s6_s10 (25 arms)
    for src_tag, base in [
        ("phase5", P5_DIR / "mcnn_v3"),
        ("phase6", P6_DIR / "mcnn_v3plus"),
        ("phase7", P7_DIR / "mcnn_s6_s10"),
    ]:
        if not base.exists():
            continue
        for arm_dir in sorted(base.iterdir()):
            if not arm_dir.is_dir() or not (arm_dir / "arm_summary.json").exists():
                continue
            for itf in sorted(arm_dir.glob("iter_*.json")):
                r = json.loads(itf.read_text(encoding="utf-8"))
                r["_source_phase"] = src_tag
                r["_arm_dir"] = arm_dir.name
                mcnn_recs.append(r)

    # RAPTOR: phase7_px4_strengthen/raptor_b32 (25 arms x 32 iters, includes P5 it=1..16 + P7 it=17..32) + phase6_v3plus/raptor_v3plus (5 arms x 16 iters)
    for src_tag, base in [
        ("phase5_plus_7", P7_DIR / "raptor_b32"),
        ("phase6", P6_DIR / "raptor_v3plus"),
    ]:
        if not base.exists():
            continue
        for arm_dir in sorted(base.iterdir()):
            if not arm_dir.is_dir() or not (arm_dir / "arm_summary.json").exists():
                continue
            for itf in sorted(arm_dir.glob("iter_*.json")):
                r = json.loads(itf.read_text(encoding="utf-8"))
                it = int(r["iter"])
                r["_source_phase"] = "phase6" if src_tag == "phase6" else ("phase5" if it <= 16 else "phase7")
                r["_arm_dir"] = arm_dir.name
                raptor_recs.append(r)

    return mcnn_recs, raptor_recs


def analyze_cache_savings(
    recs: list[dict[str, Any]],
    key_fn: Any,
    seed_genomes: list[dict[str, Any]],
) -> dict[str, Any]:
    """
    Evaluate Classic-Keep caching savings at multiple scopes:
      1. within_single_seed_exact: strict per-(method, seed) cache (initialized with the 4 initial seeds)
      2. same_seed_cross_arm_exact: sharing Classic-Keep cache across all arms running the same seed_tag
      3. global_campaign_exact: sharing Classic-Keep cache across all arms & seeds on the platform
      4. within_single_seed_quantized_5pct / global_quantized_5pct: 5%-resolution grid cache
      5. confirm_on_failure_only: running Classic-Keep only when neural run triggers candidate failure (rho_nn <= 0)
    """
    init_keys_exact = {key_fn(g, True, None) for g in seed_genomes}
    init_keys_strict = {key_fn(g, False, None) for g in seed_genomes}
    init_keys_q5 = {key_fn(g, True, 0.05) for g in seed_genomes}

    # 1. Within single (method, seed)
    by_arm: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    by_seed: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in recs:
        by_arm[(r["method"], r["seed_tag"])].append(r)
        by_seed[r["seed_tag"]].append(r)

    def _sim_cache(groups: dict[Any, list[dict[str, Any]]], merge_fam: bool, quant: float | None, init_set: set[Any]) -> dict[str, Any]:
        total = 0
        hits = 0
        hit_cls_wall = 0.0
        tot_cls_wall = 0.0
        tot_all_wall = 0.0
        per_group_rates = []
        for gk, items in groups.items():
            seen = set(init_set)
            g_hits = 0
            for r in sorted(items, key=lambda x: (int(x["iter"]), x["method"])):
                k = key_fn(r["genome"], merge_fam, quant)
                w_nn = float(r.get("wall_s_nn", 0.0))
                w_cls = float(r.get("wall_s_cls", 0.0))
                total += 1
                tot_cls_wall += w_cls
                tot_all_wall += w_nn + w_cls
                if k in seen:
                    hits += 1
                    g_hits += 1
                    hit_cls_wall += w_cls
                else:
                    seen.add(k)
            per_group_rates.append(100.0 * g_hits / max(1, len(items)))
        return {
            "total_evals": total,
            "classic_cache_hits": hits,
            "classic_runs_saved_pct": round(100.0 * hits / max(1, total), 2),
            "classic_wall_saved_pct": round(100.0 * hit_cls_wall / max(1e-9, tot_cls_wall), 2),
            "total_sitl_wall_saved_pct": round(100.0 * hit_cls_wall / max(1e-9, tot_all_wall), 2),
            "per_group_hit_rate_mean_pct": round(float(np.mean(per_group_rates)), 2) if per_group_rates else 0.0,
        }

    # Confirm-on-failure-only counterfactual (only run Classic-Keep when neural fails physical envelope rho_safe_nn <= 0)
    tot_all = len(recs)
    cand_fails = sum(1 for r in recs if float(r.get("oracle", {}).get("rho_safe_nn", 1.0)) <= 0.0)
    cls_wall_tot = sum(float(r.get("wall_s_cls", 0.0)) for r in recs)
    all_wall_tot = sum(float(r.get("wall_s_nn", 0.0)) + float(r.get("wall_s_cls", 0.0)) for r in recs)
    cls_wall_on_fail = sum(
        float(r.get("wall_s_cls", 0.0)) for r in recs if float(r.get("oracle", {}).get("rho_safe_nn", 1.0)) <= 0.0
    )

    return {
        "within_single_seed_exact_merged_knot": _sim_cache(by_arm, True, None, init_keys_exact),
        "within_single_seed_exact_strict_family": _sim_cache(by_arm, False, None, init_keys_strict),
        "same_seed_cross_arm_exact_merged_knot": _sim_cache(by_seed, True, None, init_keys_exact),
        "global_pool_exact_merged_knot": _sim_cache({"all": recs}, True, None, init_keys_exact),
        "within_single_seed_quantized_5pct": _sim_cache(by_arm, True, 0.05, init_keys_q5),
        "global_pool_quantized_5pct": _sim_cache({"all": recs}, True, 0.05, init_keys_q5),
        "confirm_on_failure_only_no_delta_rho_guidance": {
            "total_evals": tot_all,
            "candidate_failures_requiring_classic": cand_fails,
            "classic_runs_saved_pct": round(100.0 * (tot_all - cand_fails) / max(1, tot_all), 2),
            "classic_wall_saved_pct": round(100.0 * (cls_wall_tot - cls_wall_on_fail) / max(1e-9, cls_wall_tot), 2),
            "total_sitl_wall_saved_pct": round(100.0 * (cls_wall_tot - cls_wall_on_fail) / max(1e-9, all_wall_tot), 2),
            "note": "Upper bound for methods not needing Delta_rho_twin on non-failing runs (e.g., Random/Tilt/SaFUZZ); HandoverProbe uses Delta_rho_twin on every iteration.",
        },
    }


def build_arm_fairness_table(
    recs: list[dict[str, Any]],
    platform: str,
    budget: int,
    methods: tuple[str, ...],
) -> dict[str, Any]:
    """Compute per-arm single-seed mean wall-clock time and Classic-Keep share on always-paired runs."""
    by_method_seed: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for r in recs:
        if int(r["iter"]) <= budget:
            by_method_seed[(r["method"], r["seed_tag"])].append(r)

    out: dict[str, Any] = {}
    for m in methods:
        seeds_done = sorted(
            s for (meth, s), items in by_method_seed.items()
            if meth == m and len(items) == budget
        )
        nn_per_seed = []
        cls_per_seed = []
        tot_per_seed = []
        cls_share_per_seed = []
        for s in seeds_done:
            items = by_method_seed[(m, s)]
            w_nn = sum(float(x.get("wall_s_nn", 0.0)) for x in items)
            w_cls = sum(float(x.get("wall_s_cls", 0.0)) for x in items)
            w_tot = w_nn + w_cls
            nn_per_seed.append(w_nn)
            cls_per_seed.append(w_cls)
            tot_per_seed.append(w_tot)
            cls_share_per_seed.append(100.0 * w_cls / max(1e-9, w_tot))
        out[m] = {
            "official_name": OFFICIAL_LABEL.get(m, m),
            "platform": platform,
            "budget": budget,
            "paired_seeds_count": len(seeds_done),
            "paired_seeds": seeds_done,
            "mean_seed_nn_s": round(float(np.mean(nn_per_seed)), 1) if nn_per_seed else None,
            "mean_seed_cls_s": round(float(np.mean(cls_per_seed)), 1) if cls_per_seed else None,
            "mean_seed_total_s": round(float(np.mean(tot_per_seed)), 1) if tot_per_seed else None,
            "mean_seed_total_min": round(float(np.mean(tot_per_seed)) / 60.0, 2) if tot_per_seed else None,
            "std_seed_total_s": round(float(np.std(tot_per_seed)), 1) if tot_per_seed else None,
            "classic_keep_share_pct": round(float(np.mean(cls_share_per_seed)), 2) if cls_share_per_seed else None,
        }

    # Check spread across arms to verify budget fairness
    means = [v["mean_seed_total_s"] for v in out.values() if v["mean_seed_total_s"] is not None]
    spread_pct = round(100.0 * (max(means) - min(means)) / max(1e-9, float(np.mean(means))), 2) if means else 0.0
    return {"arms": out, "cross_arm_total_wall_spread_pct": spread_pct}


def main() -> None:
    P8_DIR.mkdir(parents=True, exist_ok=True)
    mcnn_recs, raptor_recs = load_paired_records()

    mcnn_seeds = [x["genome"] for x in json.loads((P5_DIR / "mcnn_v3/initial_seeds_v3.json").read_text())]
    raptor_seeds = [x["genome"] for x in json.loads((P5_DIR / "raptor_v3/initial_seeds_v3.json").read_text())]

    # Per-simulation wall-clock distributions
    mcnn_nn_w = [float(r["wall_s_nn"]) for r in mcnn_recs if r.get("wall_s_nn") is not None]
    mcnn_cls_w = [float(r["wall_s_cls"]) for r in mcnn_recs if r.get("wall_s_cls") is not None]
    raptor_nn_w = [float(r["wall_s_nn"]) for r in raptor_recs if r.get("wall_s_nn") is not None]
    raptor_cls_w = [float(r["wall_s_cls"]) for r in raptor_recs if r.get("wall_s_cls") is not None]

    # Also include the 9 Phase 1/4 retro-verified MCNN arms from final_metrics_v3.json for completeness
    p5_final = json.loads((P5_DIR / "final_metrics_v3.json").read_text(encoding="utf-8"))
    retro_arms = []
    for m, d in p5_final["mcnn_5seed_benchmark"].items():
        for s, sd in d["per_seed"].items():
            if "reused_verified" in str(sd.get("provenance", "")):
                retro_arms.append({
                    "method": m,
                    "seed": s,
                    "wall_s_nn": sd.get("total_wall_s_nn", 0.0),
                    "wall_s_cls_on_fail": sd.get("total_wall_s_cls", 0.0),
                })

    methods_6 = ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv", "ours_v3_plus")
    report = {
        "schema_version": "phase8_track0_overhead_fairness_20261202",
        "generated_at_utc": datetime.now(timezone.utc).isoformat(),
        "scanned_always_paired_iterations": {
            "mc_nn_control": len(mcnn_recs),
            "raptor": len(raptor_recs),
            "total_paired_iters": len(mcnn_recs) + len(raptor_recs),
            "total_sitl_runs_in_paired_iters": 2 * (len(mcnn_recs) + len(raptor_recs)),
            "note_retro_mcnn_s1_s3": (
                f"{len(retro_arms)} MCNN arms (random/tilt/ours_nodiv s1..s3) were reused from Phase 1/4 "
                "with failure-only Classic-Keep confirmation; all remaining 46 MCNN arms and all 30 RAPTOR arms "
                "ran always-paired Classic-Keep on every iteration."
            ),
        },
        "single_sim_wall_clock_s": {
            "mc_nn_control": {
                "neural": dist_stats(mcnn_nn_w),
                "classic_keep": dist_stats(mcnn_cls_w),
                "paired_iter_total": dist_stats([a + b for a, b in zip(mcnn_nn_w, mcnn_cls_w)]),
                "classic_share_of_paired_pct": round(100.0 * sum(mcnn_cls_w) / max(1e-9, sum(mcnn_nn_w) + sum(mcnn_cls_w)), 2),
                "total_compute_hours_paired": round((sum(mcnn_nn_w) + sum(mcnn_cls_w)) / 3600.0, 3),
            },
            "raptor": {
                "neural": dist_stats(raptor_nn_w),
                "classic_keep": dist_stats(raptor_cls_w),
                "paired_iter_total": dist_stats([a + b for a, b in zip(raptor_nn_w, raptor_cls_w)]),
                "classic_share_of_paired_pct": round(100.0 * sum(raptor_cls_w) / max(1e-9, sum(raptor_nn_w) + sum(raptor_cls_w)), 2),
                "total_compute_hours_paired": round((sum(raptor_nn_w) + sum(raptor_cls_w)) / 3600.0, 3),
            },
        },
        "arm_budget_fairness": {
            "mcnn_N16_always_paired": build_arm_fairness_table(mcnn_recs, "mc_nn_control", 16, methods_6),
            "raptor_N16_always_paired": build_arm_fairness_table(raptor_recs, "raptor", 16, methods_6),
            "raptor_N32_always_paired": build_arm_fairness_table(
                raptor_recs, "raptor", 32, ("random", "tilt", "margin", "ours_nodiv", "ours_v3_sv")
            ),
        },
        "classic_keep_caching_potential": {
            "mc_nn_control": analyze_cache_savings(mcnn_recs, mcnn_phys_prefix_key, mcnn_seeds),
            "raptor": analyze_cache_savings(raptor_recs, raptor_phys_prefix_key, raptor_seeds),
        },
        "retro_mcnn_s1_s3_summary": retro_arms,
    }

    out = P8_DIR / "track0_overhead_fairness.json"
    out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Wrote {out}")
    print("\n=== TRACK 0 SUMMARY ===")
    for plat in ("mc_nn_control", "raptor"):
        s = report["single_sim_wall_clock_s"][plat]
        print(
            f"[{plat:13s}] neural={s['neural']['mean']}s (med={s['neural']['median']}s, IQR={s['neural']['iqr']}s) "
            f"| classic={s['classic_keep']['mean']}s (med={s['classic_keep']['median']}s, IQR={s['classic_keep']['iqr']}s) "
            f"| cls_share={s['classic_share_of_paired_pct']}% | total_h={s['total_compute_hours_paired']}h (n={s['neural']['n']} iters)"
        )
    for k, tbl in report["arm_budget_fairness"].items():
        print(f"\n  Fairness [{k}] (cross-arm spread={tbl['cross_arm_total_wall_spread_pct']}%):")
        for m, v in tbl["arms"].items():
            print(
                f"    {v['official_name']:14s} (n={v['paired_seeds_count']}): "
                f"total={v['mean_seed_total_s']}s ({v['mean_seed_total_min']}m), "
                f"nn={v['mean_seed_nn_s']}s, cls={v['mean_seed_cls_s']}s ({v['classic_keep_share_pct']}%)"
            )
    print("\n  Classic-Keep Caching Potential:")
    for plat in ("mc_nn_control", "raptor"):
        c = report["classic_keep_caching_potential"][plat]
        print(f"    [{plat}]")
        for ck, cv in c.items():
            print(
                f"      {ck:46s}: hits={cv.get('classic_cache_hits', cv.get('total_evals',0)-cv.get('candidate_failures_requiring_classic',0))}/{cv['total_evals']} "
                f"-> cls_saved={cv['classic_runs_saved_pct']}%, total_wall_saved={cv['total_sitl_wall_saved_pct']}%"
            )


if __name__ == "__main__":
    main()
