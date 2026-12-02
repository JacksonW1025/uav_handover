#!/usr/bin/env python3
"""
Phase 8 (Track 1B): Faithful In-Domain SaFUZZ-Style (ICSE 2026) Baseline on PX4 `RAPTOR`
5-Seed x N=32 (`s1..s5`: 20261129..20261203, 320 SITL total with paired Classic-Keep twins).

Outputs BOTH N=16 and N=32 slices in `arm_summary.json`.
Strictly isolated under `phase8_px4_polish/safuzz_raptor/`.
Must be invoked inside `source /home/car/uav_handover/tools/lab-env.sh raptor`.

Zero-drift guarantees:
  - Read-only imports of frozen Phase 5 `build_formal_oracle`, `run_single_raptor_with_retry`,
    `compute_aucc`, `SEED_MAP`, and frozen Phase 2 `BOUNDS`, `ALL_FAMILIES`, `mutate_genome`,
    `_prune_raptor_heavy`.
  - Read-only load of frozen `phase5_v3_paper/raptor_v3/initial_seeds_v3.json`.
  - Strictly NEVER reads -rho_nn, Delta_rho_twin, S_V, or J_k.
  - Round 1 (it=1..21, 65% of N=32): Permuted FSpec combinatorial strata over
      4 families x 3 tau_sw_s timing bands x 3 dynamic intensity / recovery-window tiers (36 strata),
      with unbiased uniform legal sampling of all non-stratified continuous fields.
  - Round 2 (it=22..32, 35% of N=32): Failure feature-space centroid/farthest/random
      representative selection (it % 3) + identical `mutate_genome(parent, rng)`.
      Falls back to Round 1 stratified sampling if no SAFETY_FAILURE has been found yet.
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
OUT_ROOT = P8_DIR / "safuzz_raptor"
P5_SEED_CACHE = P5_DIR / "raptor_v3" / "initial_seeds_v3.json"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))

from decomposition import RaptorPolicy
from oracle_metrics import build_formal_oracle
from phase2_raptor_fuzz import (
    ALL_FAMILIES,
    BOUNDS,
    INITIAL_MILD_SEEDS,
    _prune_raptor_heavy,
    mutate_genome,
)
from run_raptor_v3 import (
    SEED_MAP,
    compute_aucc,
    run_single_raptor_with_retry,
)

FEATURE_KEYS = (
    "speed_m_s",
    "t_accel_s",
    "tau_sw_s",
    "turn_radius_m",
    "yaw_offset_deg",
    "climb_z_m",
    "sp_rate_hz",
    "resume_after_s",
    "neural1_dur_s",
    "classic_gap_s",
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
        raise FileNotFoundError(f"Missing frozen Phase 5 RAPTOR initial seeds: {P5_SEED_CACHE}")
    cached = json.loads(P5_SEED_CACHE.read_text(encoding="utf-8"))
    if len(cached) != len(INITIAL_MILD_SEEDS):
        raise ValueError(f"Expected {len(INITIAL_MILD_SEEDS)} initial seeds, got {len(cached)}")
    return cached


def raptor_feature_vec(genome: dict[str, Any]) -> np.ndarray:
    """Normalized configuration feature vector in [0, 1] for SaFUZZ Step 6-7 representative selection."""
    fam_idx = ALL_FAMILIES.index(genome["family"]) if genome["family"] in ALL_FAMILIES else 0
    vals = [fam_idx / max(1.0, float(len(ALL_FAMILIES) - 1))]
    for k in FEATURE_KEYS:
        lo, hi = BOUNDS[k]
        v = float(genome.get(k, 0.5 * (lo + hi)))
        vals.append((v - lo) / max(1e-9, hi - lo))
    return np.asarray(vals, dtype=np.float64)


def sample_safuzz_stratified_raptor(rng: random.Random, stratum_idx: int) -> tuple[dict[str, Any], dict[str, Any]]:
    """
    Faithful SaFUZZ (ICSE 2026 Table 3) FSpec stratification on RAPTOR:
      - 4 maneuver families (line, turn, native_capture, double_switch)
      - 3 handover timing bands (Short / Med / Long tau_sw_s)
      - 3 dynamic intensity / recovery-window tiers:
          * native_capture -> 3 equal bands of resume_after_s in [0.05, 1.20]
          * line / turn / double_switch -> 3 equal bands of speed_m_s in [0.4, 3.0]
      - All remaining continuous fields sampled uniformly and unbiasedly in BOUNDS.
    """
    fam_idx = stratum_idx % 4
    timing_band = (stratum_idx // 4) % 3
    tier3 = (stratum_idx // 12) % 3
    fam = ALL_FAMILIES[fam_idx]

    tier_field = "resume_after_s" if fam == "native_capture" else "speed_m_s"

    g: dict[str, Any] = {"family": fam, "turn_sign": 1.0}
    for k, (lo, hi) in BOUNDS.items():
        if k in ("tau_sw_s", tier_field):
            continue
        val = rng.uniform(lo, hi)
        if k == "climb_z_m" and abs(val) < 0.10:
            val = 0.0
        g[k] = round(val, 4)

    # Stratified tau_sw_s across 3 equal bands
    t_lo, t_hi = BOUNDS["tau_sw_s"]
    t_w = (t_hi - t_lo) / 3.0
    g["tau_sw_s"] = round(rng.uniform(t_lo + timing_band * t_w, t_lo + (timing_band + 1) * t_w), 4)

    # Stratified intensity / recovery-window field across 3 equal bands
    f_lo, f_hi = BOUNDS[tier_field]
    f_w = (f_hi - f_lo) / 3.0
    g[tier_field] = round(rng.uniform(f_lo + tier3 * f_w, f_lo + (tier3 + 1) * f_w), 4)

    diag = {
        "phase": "round1_fspec_stratified",
        "stratum_idx": int(stratum_idx),
        "family": fam,
        "timing_band": int(timing_band),
        "intensity_tier": int(tier3),
        "intensity_field": tier_field,
        "selected_channel": None,
    }
    return g, diag


def select_safuzz_failure_rep(
    fail_pool: list[dict[str, Any]], iteration: int, rng: random.Random
) -> tuple[dict[str, Any], dict[str, Any]]:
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
    vecs = np.stack([raptor_feature_vec(f["genome"]) for f in fail_pool], axis=0)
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


def summarize_raptor_runs(
    runs: list[dict[str, Any]],
    method: str,
    seed_tag: str,
    rng_seed: int,
    budget: int,
) -> dict[str, Any]:
    fails = [r for r in runs if r["oracle"]["state"] == "SAFETY_FAILURE"]
    invalids = [r for r in runs if r["oracle"]["state"] == "INVALID"]
    latents = [r for r in runs if r["oracle"]["state"] == "LATENT_VIOLATION"]
    passes = [r for r in runs if r["oracle"]["state"] == "PASS"]
    ttff = min((int(r["iter"]) for r in fails), default=None)
    cats = sorted({c for r in fails for c in r["oracle"].get("categories", [])})
    ffams = sorted({r["genome"]["family"] for r in fails})
    aucc = compute_aucc(runs, budget, n_cats=4)
    return {
        "platform": "raptor",
        "method": method,
        "seed_tag": seed_tag,
        "rng_seed": rng_seed,
        "budget": budget,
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


def run_safuzz_raptor_seed(
    seed_tag: str,
    budget: int,
    seed_records: list[dict[str, Any]],
    policy: RaptorPolicy,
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
            print(f"[P8-SFZ-RAPTOR W{worker_cfg['worker_id']}] Skipping completed {method}_{seed_tag}", flush=True)
            return existing

    # Round 1 = first 65% of budget (it=1..21 for N=32)
    round1_limit = int(round(budget * 0.65))  # 21 for budget=32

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
            f"[P8-SFZ-RAPTOR W{worker_cfg['worker_id']}] Resuming {method}_{seed_tag} from it={start_it}/{budget}",
            flush=True,
        )
    else:
        rng = random.Random(rng_seed)
        stratum_order = list(range(36))  # 4 families x 3 timing bands x 3 intensity/recovery tiers
        rng.shuffle(stratum_order)
        stratum_ptr = 0
        fail_pool = [copy.deepcopy(r) for r in seed_records if r.get("oracle", {}).get("state") == "SAFETY_FAILURE"]
        runs = []
        start_it = 1

    print(
        f"\n================ [P8-SFZ-RAPTOR W{worker_cfg['worker_id']}] ARM=SAFUZZ_STYLE SEED={seed_tag}({rng_seed}) "
        f"B={budget} (R1=1..{round1_limit}, R2={round1_limit+1}..{budget}) ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        if it <= round1_limit or not fail_pool:
            s_idx = stratum_order[stratum_ptr % len(stratum_order)]
            stratum_ptr += 1
            child_genome, sel_diag = sample_safuzz_stratified_raptor(rng, s_idx)
            if it > round1_limit:
                sel_diag["fallback_reason"] = "no_failure_yet"
            parent_id = f"fspec_stratum_{s_idx:02d}"
        else:
            parent_rec, sel_diag = select_safuzz_failure_rep(fail_pool, it, rng)
            child_genome = mutate_genome(parent_rec["genome"], rng)
            parent_id = parent_rec["run_id"]

        run_id = f"p8r_{method}_{seed_tag}_i{it:02d}"
        nn_dir = arm_dir / run_id
        cls_dir = arm_dir / f"{run_id}_classic"

        nn_res = run_single_raptor_with_retry(
            child_genome, nn_dir, arm="raptor_takeover", policy=policy, worker_cfg=worker_cfg, keep_ulog=True
        )
        cls_res = run_single_raptor_with_retry(
            child_genome, cls_dir, arm="classic_keep", policy=policy, worker_cfg=worker_cfg, keep_ulog=False
        )

        if nn_res["exec_status"] == "OK" and cls_res["exec_status"] == "OK":
            nn_ev = nn_res["eval"]
            orc = build_formal_oracle("raptor", child_genome, nn_ev, cls_res["physical"])
            if orc["state"] != "SAFETY_FAILURE":
                _prune_raptor_heavy(nn_dir)
            rec: dict[str, Any] = {
                "platform": "raptor",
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
            _prune_raptor_heavy(nn_dir)
            _prune_raptor_heavy(cls_dir)
            rec = {
                "platform": "raptor",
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
                f"  [P8R-SFZ W{worker_cfg['worker_id']} {seed_tag} {it:02d}/{budget}] {ph} fam={child_genome['family']:14s} "
                f"par={parent_id[-16:]:16s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:4.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [P8R-SFZ W{worker_cfg['worker_id']} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
                flush=True,
            )

    summary = summarize_raptor_runs(runs, method, seed_tag, rng_seed, budget=budget)
    summary["round1_limit"] = round1_limit
    if budget >= 16:
        summary["slice_n16"] = summarize_raptor_runs(runs[:16], method, seed_tag, rng_seed, budget=16)
    _atomic_write_text(summary_path, json.dumps(summary, indent=2))
    print(f"==> [P8-SFZ-RAPTOR W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: fails={summary['confirmed_failures']} cats={summary['categories_covered']} aucc={summary['aucc_norm']} ttff={summary['ttff_confirmed']}", flush=True)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=21)
    ap.add_argument("--ros-domain", type=int, default=71)
    ap.add_argument("--agent-port", type=int, default=18888)
    ap.add_argument("--cpu-agent", type=str, default=None)
    ap.add_argument("--cpu-gz", type=str, default=None)
    ap.add_argument("--cpu-px4", type=str, default=None)
    ap.add_argument("--budget", type=int, default=32)
    ap.add_argument("--seeds", type=str, required=True, help="Comma-separated seed tags, e.g. s1,s2")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    if args.dry_run:
        rng = random.Random(SEED_MAP["s1"])
        order = list(range(36))
        rng.shuffle(order)
        samples = [sample_safuzz_stratified_raptor(rng, order[i]) for i in range(21)]
        v0 = raptor_feature_vec(samples[0][0])
        assert v0.shape == (1 + len(FEATURE_KEYS),)
        assert all(0.0 <= x <= 1.0 + 1e-6 for x in v0)
        print(f"DRY RUN OK (RAPTOR): n_R1={len(samples)}, fams={[g['family'] for g,_ in samples[:8]]}, vec_dim={v0.shape[0]}")
        return

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    worker_cfg = {
        "worker_id": args.worker_id,
        "instance": args.instance,
        "ros_domain_id": args.ros_domain,
        "agent_port": args.agent_port,
        "cpu_agent": args.cpu_agent,
        "cpu_gz": args.cpu_gz,
        "cpu_px4": args.cpu_px4,
    }
    policy = RaptorPolicy()
    seeds = load_frozen_initial_seeds()
    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    for seed_tag in [s.strip() for s in args.seeds.split(",") if s.strip()]:
        run_safuzz_raptor_seed(seed_tag, args.budget, seeds, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
