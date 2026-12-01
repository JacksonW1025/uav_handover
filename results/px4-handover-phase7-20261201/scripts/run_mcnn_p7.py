#!/usr/bin/env python3
"""
Phase 7 (Track 1): PX4 official `mc_nn_control` 10-Seed x N=16 Statistical Strengthening
(new unseen contiguous seeds s6..s10: 20261204..20261208).

Strictly isolated under `phase7_px4_strengthen/mcnn_s6_s10/`.
Zero algorithm drift & zero oracle drift: directly imports frozen Phase 5
`OursV3SVSelector`, `BaselineSelector`, `build_formal_oracle`, and `IsolatedMcnnRunner`
from `phase5_v3_paper/` (read-only) and loads cached `phase5_v3_paper/mcnn_v3/initial_seeds_v3.json`.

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

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P7_DIR = PILOT_DIR / "phase7_px4_strengthen"
OUT_ROOT = P7_DIR / "mcnn_s6_s10"
P5_SEED_CACHE = P5_DIR / "mcnn_v3" / "initial_seeds_v3.json"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from decomposition import McnnPolicy
from oracle_metrics import (
    MCNN_ALT_LOSS_LIM_M,
    MCNN_TILT_LIM_DEG,
    build_formal_oracle,
)
from ours_v3_sv import BaselineSelector, OursV3SVSelector
from phase1_mcnn_fuzz import INITIAL_MILD_SEEDS, _prune_heavy_files, mutate_genome
from run_mcnn_v3 import IsolatedMcnnRunner, compute_aucc, run_single_mcnn_with_retry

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
    """Read-only load of frozen Phase 5 MCNN initial seeds (4 mild seeds with Classic-Keep twins)."""
    if not P5_SEED_CACHE.exists():
        raise FileNotFoundError(f"Missing frozen Phase 5 MCNN initial seeds: {P5_SEED_CACHE}")
    cached = json.loads(P5_SEED_CACHE.read_text(encoding="utf-8"))
    if len(cached) != len(INITIAL_MILD_SEEDS):
        raise ValueError(f"Expected {len(INITIAL_MILD_SEEDS)} initial seeds, got {len(cached)}")
    print(f"[P7 MCNN] Read-only loaded {len(cached)} frozen initial seeds from {P5_SEED_CACHE}", flush=True)
    return cached


def run_mcnn_arm(
    method: str,
    seed_tag: str,
    budget: int,
    seed_records: list[dict[str, Any]],
    policy: McnnPolicy,
    worker_cfg: dict[str, Any],
    ledger_path: Path,
) -> dict[str, Any]:
    if seed_tag not in SEED_MAP:
        raise ValueError(f"Unknown seed_tag: {seed_tag}")
    rng_seed = SEED_MAP[seed_tag]
    arm_dir = OUT_ROOT / f"{method}_{seed_tag}"
    arm_dir.mkdir(parents=True, exist_ok=True)
    summary_path = arm_dir / "arm_summary.json"
    ckpt_path = arm_dir / "checkpoint.pkl"

    if summary_path.exists():
        existing = json.loads(summary_path.read_text(encoding="utf-8"))
        if int(existing.get("budget", 0)) == budget and int(existing.get("completed_iters", 0)) == budget:
            print(f"[P7 MCNN W{worker_cfg['worker_id']}] Skipping completed job {method}_{seed_tag}", flush=True)
            return existing

    if ckpt_path.exists():
        with ckpt_path.open("rb") as f:
            ck = pickle.load(f)
        rng = ck["rng"]
        valid_corpus = ck["valid_corpus"]
        selector = ck["selector"]
        runs = ck["runs"]
        start_it = len(runs) + 1
        print(
            f"[P7 MCNN W{worker_cfg['worker_id']}] Resuming {method}_{seed_tag} from iter {start_it}/{budget}",
            flush=True,
        )
    else:
        rng = random.Random(rng_seed)
        valid_corpus = [copy.deepcopy(r) for r in seed_records]
        if method == "ours_v3_sv":
            selector = OursV3SVSelector()
            init_info = selector.initialize_from_seeds(valid_corpus)
            print(f"[P7 MCNN W{worker_cfg['worker_id']}] Init Ours-v3-SV ({seed_tag}): {init_info}", flush=True)
        else:
            selector = BaselineSelector(
                method, fail_tilt_deg=MCNN_TILT_LIM_DEG, fail_alt_loss_m=MCNN_ALT_LOSS_LIM_M
            )
        runs = []
        start_it = 1

    print(
        f"\n================ [P7 MCNN W{worker_cfg['worker_id']}] ARM={method.upper()} SEED={seed_tag}({rng_seed}) B={budget} ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        if method == "ours_v3_sv":
            parent, sel_diag = selector.select(valid_corpus, iteration=it)
        else:
            parent, sel_diag = selector.select(valid_corpus, rng=rng)

        child_genome = mutate_genome(parent["genome"], rng)
        run_id = f"p7m_{method}_{seed_tag}_i{it:02d}"
        nn_dir = arm_dir / run_id
        cls_dir = arm_dir / f"{run_id}_classic"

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

        if nn_res["exec_status"] == "OK" and cls_res["exec_status"] == "OK":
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
                "parent_id": parent["run_id"],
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
                "parent_id": parent["run_id"],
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

        if rec["exec_status"] == "OK" and rec["oracle"]["state"] != "INVALID":
            valid_corpus.append(rec)

        if method == "ours_v3_sv":
            upd = selector.update(sel_diag["selected_channel"], rec, valid_corpus)
            rec["ucb_update"] = upd

        runs.append(rec)
        _atomic_write_text(arm_dir / f"iter_{it:02d}.json", json.dumps(rec, indent=2))
        with ledger_path.open("a", encoding="utf-8") as lf:
            lf.write(json.dumps(rec) + "\n")
            lf.flush()
        _atomic_write_pickle(
            ckpt_path, {"rng": rng, "valid_corpus": valid_corpus, "selector": selector, "runs": runs}
        )

        orc = rec["oracle"]
        if rec["exec_status"] == "OK":
            nnm = orc["nn_metrics"]
            clm = orc["cls_metrics"]
            sv = rec["v3_metrics"]["S_V"]
            ch_s = str(sel_diag.get("selected_channel"))
            print(
                f"  [P7M W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] fam={child_genome['family']:17s} "
                f"ch={ch_s:4s} par={parent['run_id'][-14:]:14s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:5.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) SV={sv:5.2f} | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [P7M W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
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
    print(f"==> [P7 MCNN W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: {json.dumps(summary)}", flush=True)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default=None)
    ap.add_argument("--budget", type=int, default=16)
    ap.add_argument("--jobs", type=str, required=True, help="Comma-separated method:seed_tag list")
    args = ap.parse_args()

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    worker_cfg = {
        "worker_id": args.worker_id,
        "instance": args.instance,
        "cpu_set": args.cpu_set,
    }
    policy = McnnPolicy()
    seeds = load_frozen_initial_seeds()

    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    jobs = [j.strip() for j in args.jobs.split(",") if j.strip()]
    for job in jobs:
        method, seed_tag = job.split(":")
        run_mcnn_arm(method, seed_tag, args.budget, seeds, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
