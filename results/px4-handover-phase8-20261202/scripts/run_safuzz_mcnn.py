#!/usr/bin/env python3
"""
Phase 8 (Track 1A): Faithful In-Domain SaFUZZ-Style (ICSE 2026) Baseline on PX4 `mc_nn_control`
10-Seed x N=16 (`s1..s10`: 20261129..20261208, 320 SITL total with paired Classic-Keep twins).

Strict zero-drift guarantees:
  - Read-only imports of frozen Phase 5 `build_formal_oracle`, `run_single_mcnn_with_retry`,
    `compute_aucc`, and frozen Phase 1 `BOUNDS`, `ALL_FAMILIES`, `mutate_genome`, `_prune_heavy_files`.
  - Read-only load of frozen `phase5_v3_paper/mcnn_v3/initial_seeds_v3.json`.
  - Strictly NEVER reads -rho_nn, Delta_rho_twin, S_V, or J_k for parent/candidate selection.
  - Round 1 (it=1..10, 65% of N=16): Permuted FSpec combinatorial strata over
      4 families x 3 tau_sw_s timing bands x 4 wind_speed_m_s tiers (48 strata),
      with unbiased uniform legal sampling of all non-stratified continuous fields.
  - Round 2 (it=11..16, 35% of N=16): Failure feature-space centroid/farthest/random
      representative selection (it % 3) + identical `mutate_genome(parent, rng)`.
      Falls back to Round 1 stratified sampling if no SAFETY_FAILURE has been found yet.
  - Strictly isolated under `phase8_px4_polish/safuzz_mcnn/`.

Must be invoked with MCNN cleanroom venv python:
  /home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/venv/bin/python
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import pickle
import random
import sys
from pathlib import Path
from typing import Any

import numpy as np

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
OUT_ROOT = P8_DIR / "safuzz_mcnn"
P5_SEED_CACHE = P5_DIR / "mcnn_v3" / "initial_seeds_v3.json"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from decomposition import McnnPolicy
from oracle_metrics import build_formal_oracle
from phase1_mcnn_fuzz import (
    ALL_FAMILIES,
    BOUNDS,
    INITIAL_MILD_SEEDS,
    _clamp,
    _prune_heavy_files,
    mutate_genome,
)
from run_mcnn_v3 import compute_aucc, run_single_mcnn_with_retry

SEED_MAP: dict[str, int] = {
    "s1": 20261129,
    "s2": 20261130,
    "s3": 20261201,
    "s4": 20261202,
    "s5": 20261203,
    "s6": 20261204,
    "s7": 20261205,
    "s8": 20261206,
    "s9": 20261207,
    "s10": 20261208,
}

FEATURE_KEYS = (
    "speed_m_s",
    "t_accel_s",
    "t_brake_s",
    "t_decel_s",
    "tau_sw_s",
    "turn_radius_m",
    "t_turn_start_s",
    "stale_distance_m",
    "transit_speed_m_s",
    "neural1_dur_s",
    "classic_gap_s",
    "wind_speed_m_s",
    "wind_angle_deg",
    "payload_mass_kg",
    "payload_offset_x",
    "payload_offset_y",
)


def _atomic_write_text(path: Path, content: str) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(content, encoding="utf-8")
    os.replace(tmp, path)


def _atomic_write_pickle(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    with tmp.open("wb") as cf:
        pickle.dump(obj, cf)
    os.replace(tmp, path)


def load_frozen_initial_seeds() -> list[dict[str, Any]]:
    if not P5_SEED_CACHE.exists():
        raise FileNotFoundError(f"Missing frozen Phase 5 MCNN initial seeds: {P5_SEED_CACHE}")
    cached = json.loads(P5_SEED_CACHE.read_text(encoding="utf-8"))
    if len(cached) != len(INITIAL_MILD_SEEDS):
        raise ValueError(f"Expected {len(INITIAL_MILD_SEEDS)} initial seeds, got {len(cached)}")
    return cached


def mcnn_feature_vec(genome: dict[str, Any]) -> np.ndarray:
    """Normalized configuration feature vector in [0, 1] for SaFUZZ Step 6-7 representative selection."""
    fam_idx = ALL_FAMILIES.index(genome["family"]) if genome["family"] in ALL_FAMILIES else 0
    vals = [fam_idx / max(1.0, float(len(ALL_FAMILIES) - 1)), float(bool(genome.get("moving_reentry", False)))]
    for k in FEATURE_KEYS:
        lo, hi = BOUNDS[k]
        v = float(genome.get(k, 0.5 * (lo + hi)))
        vals.append((v - lo) / max(1e-9, hi - lo))
    return np.asarray(vals, dtype=np.float64)


def sample_safuzz_stratified_mcnn(rng: random.Random, stratum_idx: int) -> tuple[dict[str, Any], dict[str, Any]]:
    """
    Faithful SaFUZZ (ICSE 2026 Table 3) FSpec stratification on mc_nn_control:
      - 4 maneuver families (straight_brake, gentle_turn, two_stage_reentry, double_switch)
      - 3 handover timing bands (Short / Med / Long tau_sw_s)
      - 4 wind disturbance tiers (None / Low / Med / High wind_speed_m_s)
      - All non-stratified continuous fields sampled uniformly and unbiasedly in BOUNDS.
    """
    fam_idx = stratum_idx % 4
    timing_band = (stratum_idx // 4) % 3
    wind_tier = (stratum_idx // 12) % 4
    fam = ALL_FAMILIES[fam_idx]

    # Sample all continuous fields unbiasedly in BOUNDS
    g: dict[str, Any] = {"family": fam}
    for k, (lo, hi) in BOUNDS.items():
        if k in ("tau_sw_s", "wind_speed_m_s"):
            continue
        g[k] = round(rng.uniform(lo, hi), 4)
    g["moving_reentry"] = bool(rng.choice([False, True]))

    # Stratified timing band for tau_sw_s (3 equal bands across BOUNDS["tau_sw_s"])
    t_lo, t_hi = BOUNDS["tau_sw_s"]
    band_w = (t_hi - t_lo) / 3.0
    tau_sw = rng.uniform(t_lo + timing_band * band_w, t_lo + (timing_band + 1) * band_w)
    g["tau_sw_s"] = round(tau_sw, 4)

    # Stratified wind tier (0=None, 1=Low, 2=Med, 3=High across [0.0, 9.0])
    w_lo, w_hi = BOUNDS["wind_speed_m_s"]
    if wind_tier == 0:
        wind_spd = 0.0
    elif wind_tier == 1:
        wind_spd = rng.uniform(0.05 * w_hi, w_hi / 3.0)
    elif wind_tier == 2:
        wind_spd = rng.uniform(w_hi / 3.0, 2.0 * w_hi / 3.0)
    else:
        wind_spd = rng.uniform(2.0 * w_hi / 3.0, w_hi)
    g["wind_speed_m_s"] = round(wind_spd, 4)

    # Same zero-threshold rule as mutate_genome for payload_mass_kg
    if g["payload_mass_kg"] < 0.05 * BOUNDS["payload_mass_kg"][1]:
        g["payload_mass_kg"] = 0.0
        g["payload_offset_x"] = 0.0
        g["payload_offset_y"] = 0.0

    # Same temporal legality rules as phase1_mcnn_fuzz.mutate_genome (lines 348-356)
    if fam == "gentle_turn":
        g["t_brake_s"] = round(max(g["t_brake_s"], g["t_turn_start_s"] + 0.8), 4)
        g["tau_sw_s"] = round(_clamp(g["tau_sw_s"], g["t_turn_start_s"] - 0.2, g["t_brake_s"] + 0.5), 4)
    elif fam == "straight_brake":
        g["t_brake_s"] = round(max(g["t_brake_s"], g["t_accel_s"] + 0.6), 4)
        g["tau_sw_s"] = round(_clamp(g["tau_sw_s"], 1.5, g["t_brake_s"] + 0.4), 4)
    elif fam == "double_switch":
        g["t_brake_s"] = round(
            max(g["t_brake_s"], g["tau_sw_s"] + g["neural1_dur_s"] + g["classic_gap_s"] + 0.5), 4
        )

    diag = {
        "phase": "round1_fspec_stratified",
        "stratum_idx": int(stratum_idx),
        "family": fam,
        "timing_band": int(timing_band),
        "wind_tier": int(wind_tier),
        "selected_channel": None,
    }
    return g, diag


def select_safuzz_failure_rep(
    fail_pool: list[dict[str, Any]], iteration: int, rng: random.Random
) -> tuple[dict[str, Any], dict[str, Any]]:
    """
    SaFUZZ Step 6-7 representative failure selection in normalized configuration space:
      it % 3 == 0: closest failure to centroid
      it % 3 == 1: farthest failure from centroid
      it % 3 == 2: uniform random failure
    """
    mode = iteration % 3
    mode_name = ("centroid_nearest", "centroid_farthest", "random_failure")[mode]
    if len(fail_pool) == 1:
        rep = fail_pool[0]
        return rep, {
            "phase": "round2_failure_cluster_mutation",
            "rep_mode": mode_name,
            "fail_pool_size": 1,
            "parent_id": rep["run_id"],
            "selected_channel": None,
        }
    vecs = np.stack([mcnn_feature_vec(f["genome"]) for f in fail_pool], axis=0)
    centroid = np.mean(vecs, axis=0)
    dists = np.linalg.norm(vecs - centroid, axis=1)
    if mode == 0:
        idx = int(np.argmin(dists))
    elif mode == 1:
        idx = int(np.argmax(dists))
    else:
        idx = rng.randrange(len(fail_pool))
    rep = fail_pool[idx]
    return rep, {
        "phase": "round2_failure_cluster_mutation",
        "rep_mode": mode_name,
        "fail_pool_size": len(fail_pool),
        "rep_dist_to_centroid": round(float(dists[idx]), 4),
        "parent_id": rep["run_id"],
        "selected_channel": None,
    }


def run_safuzz_mcnn_seed(
    seed_tag: str,
    budget: int,
    seed_records: list[dict[str, Any]],
    policy: McnnPolicy,
    worker_cfg: dict[str, Any],
    ledger_path: Path,
) -> dict[str, Any]:
    if seed_tag not in SEED_MAP:
        raise ValueError(f"Unknown seed_tag: {seed_tag}")
    method = "safuzz_style"
    rng_seed = SEED_MAP[seed_tag]
    arm_dir = OUT_ROOT / f"{method}_{seed_tag}"
    arm_dir.mkdir(parents=True, exist_ok=True)
    summary_path = arm_dir / "arm_summary.json"
    ckpt_path = arm_dir / "checkpoint.pkl"

    if summary_path.exists():
        existing = json.loads(summary_path.read_text(encoding="utf-8"))
        if int(existing.get("budget", 0)) == budget and int(existing.get("completed_iters", 0)) == budget:
            print(f"[P8-SFZ-MCNN W{worker_cfg['worker_id']}] Skipping completed {method}_{seed_tag}", flush=True)
            return existing

    # Round 1 = first 65% of budget (it=1..10 for N=16)
    round1_limit = int(round(budget * 0.65))  # 10 for budget=16

    if ckpt_path.exists():
        with ckpt_path.open("rb") as f:
            ck = pickle.load(f)
        rng = ck["rng"]
        stratum_order = ck["stratum_order"]
        stratum_ptr = ck["stratum_ptr"]
        fail_pool = ck["fail_pool"]
        runs = ck["runs"]
        start_it = len(runs) + 1
        print(
            f"[P8-SFZ-MCNN W{worker_cfg['worker_id']}] Resuming {method}_{seed_tag} from it={start_it}/{budget}",
            flush=True,
        )
    else:
        rng = random.Random(rng_seed)
        stratum_order = list(range(48))  # 4 families x 3 timing bands x 4 wind tiers
        rng.shuffle(stratum_order)
        stratum_ptr = 0
        fail_pool = [copy.deepcopy(r) for r in seed_records if r.get("oracle", {}).get("state") == "SAFETY_FAILURE"]
        runs = []
        start_it = 1

    print(
        f"\n================ [P8-SFZ-MCNN W{worker_cfg['worker_id']}] ARM=SAFUZZ_STYLE SEED={seed_tag}({rng_seed}) "
        f"B={budget} (R1=1..{round1_limit}, R2={round1_limit+1}..{budget}) ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        if it <= round1_limit or not fail_pool:
            s_idx = stratum_order[stratum_ptr % len(stratum_order)]
            stratum_ptr += 1
            child_genome, sel_diag = sample_safuzz_stratified_mcnn(rng, s_idx)
            if it > round1_limit:
                sel_diag["fallback_reason"] = "no_failure_yet"
            parent_id = f"fspec_stratum_{s_idx:02d}"
        else:
            parent_rec, sel_diag = select_safuzz_failure_rep(fail_pool, it, rng)
            child_genome = mutate_genome(parent_rec["genome"], rng)
            parent_id = parent_rec["run_id"]

        run_id = f"p8m_{method}_{seed_tag}_i{it:02d}"
        nn_dir = arm_dir / run_id
        cls_dir = arm_dir / f"{run_id}_classic"

        pre_handover_invalid = False
        try:
            nn_res = run_single_mcnn_with_retry(
                run_id, child_genome, nn_dir, arm="mcnn_takeover", policy=policy, worker_cfg=worker_cfg, keep_ulog=True
            )
            cls_res = run_single_mcnn_with_retry(
                f"{run_id}_classic",
                child_genome,
                cls_dir,
                arm="classic_keep",
                policy=policy,
                worker_cfg=worker_cfg,
                keep_ulog=False,
            )
        except KeyError as ke:
            if str(ke).strip("'\"") == "t_sw_cmd_ms":
                # Vehicle crashed in Classic pre-handover prefix before reaching t_sw_cmd_ms -> physical INVALID!
                pre_handover_invalid = True
                nn_res = {"exec_status": "PRE_HANDOVER_CRASH", "attempts": 1, "wall_s": 25.0}
                cls_res = {"exec_status": "PRE_HANDOVER_CRASH", "attempts": 1, "wall_s": 0.0}
            else:
                raise

        if pre_handover_invalid:
            _prune_heavy_files(nn_dir)
            _prune_heavy_files(cls_dir)
            rec = {
                "platform": "mc_nn_control",
                "run_id": run_id,
                "method": method,
                "seed_tag": seed_tag,
                "rng_seed": rng_seed,
                "iter": it,
                "parent_id": parent_id,
                "selection_diag": sel_diag,
                "genome": child_genome,
                "exec_status": "OK",
                "pre_handover_classic_crash": True,
                "attempts_nn": 1,
                "attempts_cls": 0,
                "wall_s_nn": nn_res["wall_s"],
                "wall_s_cls": 0.0,
                "oracle": {
                    "state": "INVALID",
                    "is_invalid": True,
                    "invalid_reason": "pre_handover_classic_crash_before_t_sw",
                    "is_safety_failure": False,
                    "is_latent_violation": False,
                    "rho_safe_nn": -1.0,
                    "rho_safe_cls": -1.0,
                    "delta_rho_twin": 0.0,
                    "categories": [],
                    "strict_contract_categories": [],
                    "failure_family": None,
                    "nn_metrics": {"max_tilt_deg": 99.0, "max_alt_loss_m": 4.0},
                    "cls_metrics": {"max_tilt_deg": 99.0, "max_alt_loss_m": 4.0},
                },
                "out_dir": str(nn_dir),
            }
        elif nn_res["exec_status"] == "OK" and cls_res["exec_status"] == "OK":
            nn_ev = nn_res["eval"]
            orc = build_formal_oracle("mc_nn_control", child_genome, nn_ev, cls_res["physical"])
            if orc["state"] != "SAFETY_FAILURE":
                _prune_heavy_files(nn_dir)
            rec: dict[str, Any] = {
                "platform": "mc_nn_control",
                "run_id": run_id,
                "method": method,
                "seed_tag": seed_tag,
                "rng_seed": rng_seed,
                "iter": it,
                "parent_id": parent_id,
                "selection_diag": sel_diag,
                "genome": child_genome,
                "exec_status": "OK",
                "attempts_nn": nn_res["attempts"],
                "attempts_cls": cls_res["attempts"],
                "wall_s_nn": nn_res["wall_s"],
                "wall_s_cls": cls_res["wall_s"],
                "v3_metrics": nn_ev["v3_metrics"],
                "oracle": orc,
                "out_dir": str(nn_dir),
                "cls_out_dir": str(cls_dir),
            }
        else:
            _prune_heavy_files(nn_dir)
            _prune_heavy_files(cls_dir)
            rec = {
                "platform": "mc_nn_control",
                "run_id": run_id,
                "method": method,
                "seed_tag": seed_tag,
                "rng_seed": rng_seed,
                "iter": it,
                "parent_id": parent_id,
                "selection_diag": sel_diag,
                "genome": child_genome,
                "exec_status": "ERROR",
                "error_nn": nn_res.get("error"),
                "error_cls": cls_res.get("error"),
                "wall_s_nn": nn_res.get("wall_s", 0.0),
                "wall_s_cls": cls_res.get("wall_s", 0.0),
                "oracle": {
                    "state": "INVALID",
                    "is_invalid": True,
                    "is_safety_failure": False,
                    "is_latent_violation": False,
                    "rho_safe_nn": -1.0,
                    "rho_safe_cls": -1.0,
                    "delta_rho_twin": 0.0,
                    "categories": [],
                    "strict_contract_categories": [],
                    "failure_family": None,
                },
                "out_dir": str(nn_dir),
            }

        if rec["exec_status"] == "OK" and rec["oracle"]["state"] == "SAFETY_FAILURE":
            fail_pool.append(rec)

        runs.append(rec)
        _atomic_write_text(arm_dir / f"iter_{it:02d}.json", json.dumps(rec, indent=2))
        with ledger_path.open("a", encoding="utf-8") as lf:
            lf.write(json.dumps(rec) + "\n")
            lf.flush()
        _atomic_write_pickle(
            ckpt_path,
            {
                "rng": rng,
                "stratum_order": stratum_order,
                "stratum_ptr": stratum_ptr,
                "fail_pool": fail_pool,
                "runs": runs,
            },
        )

        orc = rec["oracle"]
        if rec["exec_status"] == "OK":
            nnm = orc["nn_metrics"]
            clm = orc["cls_metrics"]
            ph = "R1" if sel_diag["phase"].startswith("round1") else "R2"
            print(
                f"  [P8M-SFZ W{worker_cfg['worker_id']} {seed_tag} {it:02d}/{budget}] {ph} fam={child_genome['family']:17s} "
                f"par={parent_id[-16:]:16s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:5.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [P8M-SFZ W{worker_cfg['worker_id']} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
                flush=True,
            )

    fails = [r for r in runs if r["oracle"]["state"] == "SAFETY_FAILURE"]
    invalids = [r for r in runs if r["oracle"]["state"] == "INVALID"]
    latents = [r for r in runs if r["oracle"]["state"] == "LATENT_VIOLATION"]
    passes = [r for r in runs if r["oracle"]["state"] == "PASS"]
    ttff = min((int(r["iter"]) for r in fails), default=None)
    cats = sorted({c for r in fails for c in r["oracle"].get("categories", [])})
    ffams = sorted({r["genome"]["family"] for r in fails})
    aucc = compute_aucc(runs, budget, n_cats=4)

    summary = {
        "platform": "mc_nn_control",
        "method": method,
        "seed_tag": seed_tag,
        "rng_seed": rng_seed,
        "budget": budget,
        "round1_limit": round1_limit,
        "completed_iters": len(runs),
        "exec_errors": sum(1 for r in runs if r.get("exec_status") != "OK"),
        "confirmed_failures": len(fails),
        "invalid_count": len(invalids),
        "invalid_rate_pct": round(100.0 * len(invalids) / max(1, len(runs)), 2),
        "latent_violation_count": len(latents),
        "pass_count": len(passes),
        "ttff_confirmed": ttff,
        "categories_covered": cats,
        "num_categories_covered": len(cats),
        "failure_families_covered": ffams,
        "num_failure_families_covered": len(ffams),
        **aucc,
        "total_wall_s_nn": round(sum(float(r.get("wall_s_nn", 0.0)) for r in runs), 1),
        "total_wall_s_cls": round(sum(float(r.get("wall_s_cls", 0.0)) for r in runs), 1),
        "confirmed_failure_ids": [r["run_id"] for r in fails],
    }
    _atomic_write_text(summary_path, json.dumps(summary, indent=2))
    print(f"==> [P8-SFZ-MCNN W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: {json.dumps(summary)}", flush=True)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default=None)
    ap.add_argument("--budget", type=int, default=16)
    ap.add_argument("--seeds", type=str, required=True, help="Comma-separated seed tags, e.g. s1,s2,s3")
    ap.add_argument("--dry-run", action="store_true", help="Verify sampling and feature vector logic offline")
    args = ap.parse_args()

    if args.dry_run:
        rng = random.Random(SEED_MAP["s1"])
        order = list(range(48))
        rng.shuffle(order)
        samples = [sample_safuzz_stratified_mcnn(rng, order[i]) for i in range(10)]
        fams = [g["family"] for g, _ in samples]
        tiers = [d["wind_tier"] for _, d in samples]
        bands = [d["timing_band"] for _, d in samples]
        v0 = mcnn_feature_vec(samples[0][0])
        assert v0.shape == (2 + len(FEATURE_KEYS),)
        assert all(0.0 <= x <= 1.0 + 1e-6 for x in v0), f"Out of range feature: {v0}"
        print(f"DRY RUN OK: fams={fams}, wind_tiers={tiers}, timing_bands={bands}, vec_dim={v0.shape[0]}")
        return

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    worker_cfg = {
        "worker_id": args.worker_id,
        "instance": args.instance,
        "cpu_set": args.cpu_set,
    }
    policy = McnnPolicy()
    seeds = load_frozen_initial_seeds()
    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    for seed_tag in [s.strip() for s in args.seeds.split(",") if s.strip()]:
        run_safuzz_mcnn_seed(seed_tag, args.budget, seeds, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
