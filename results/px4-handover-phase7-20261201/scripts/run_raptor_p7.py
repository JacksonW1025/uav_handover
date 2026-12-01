#!/usr/bin/env python3
"""
Phase 7 (Track 2): PX4 `RAPTOR` 5-Seed Budget Extension N=16 -> N=32
(seamless zero-contamination continuation from copied Phase 5 checkpoints).

Strictly isolated under `phase7_px4_strengthen/raptor_b32/`.
Zero algorithm drift & zero oracle drift: directly imports frozen Phase 5
`OursV3SVSelector`, `BaselineSelector`, `build_formal_oracle`, and `IsolatedRaptorRunner`
from `phase5_v3_paper/` (read-only) and loads cached `phase5_v3_paper/raptor_v3/initial_seeds_v3.json`.

Must be invoked inside `source /home/car/uav_handover/tools/lab-env.sh raptor`.
"""

from __future__ import annotations

import argparse
import json
import os
import pickle
import sys
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P7_DIR = PILOT_DIR / "phase7_px4_strengthen"
OUT_ROOT = P7_DIR / "raptor_b32"
P5_RAPTOR_DIR = P5_DIR / "raptor_v3"
P5_SEED_CACHE = P5_RAPTOR_DIR / "initial_seeds_v3.json"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))

from decomposition import RaptorPolicy
from oracle_metrics import build_formal_oracle
from ours_v3_sv import BaselineSelector, OursV3SVSelector  # noqa: F401 (needed for unpickling)
from phase2_raptor_fuzz import INITIAL_MILD_SEEDS, _prune_raptor_heavy, mutate_genome
from run_raptor_v3 import (
    SEED_MAP,
    IsolatedRaptorRunner,  # noqa: F401
    compute_aucc,
    run_single_raptor_with_retry,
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
    """Read-only load of frozen Phase 5 RAPTOR initial seeds."""
    if not P5_SEED_CACHE.exists():
        raise FileNotFoundError(f"Missing frozen Phase 5 RAPTOR initial seeds: {P5_SEED_CACHE}")
    cached = json.loads(P5_SEED_CACHE.read_text(encoding="utf-8"))
    if len(cached) != len(INITIAL_MILD_SEEDS):
        raise ValueError(f"Expected {len(INITIAL_MILD_SEEDS)} initial seeds, got {len(cached)}")
    print(f"[P7 RAPTOR] Read-only loaded {len(cached)} frozen initial seeds from {P5_SEED_CACHE}", flush=True)
    return cached


def summarize_raptor_runs(
    runs: list[dict[str, Any]],
    method: str,
    seed_tag: str,
    rng_seed: int,
    budget: int,
) -> dict[str, Any]:
    """Compute exact Phase-5-compatible summary over a slice of runs."""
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


def verify_n16_matches_phase5(
    runs_16: list[dict[str, Any]], method: str, seed_tag: str, rng_seed: int
) -> dict[str, Any]:
    """Bit-for-bit assertion that the N=16 slice equals frozen Phase 5 arm_summary.json."""
    p5_sum_path = P5_RAPTOR_DIR / f"{method}_{seed_tag}" / "arm_summary.json"
    if not p5_sum_path.exists():
        raise FileNotFoundError(f"Missing Phase 5 reference arm_summary: {p5_sum_path}")
    p5_ref = json.loads(p5_sum_path.read_text(encoding="utf-8"))
    slice_16 = summarize_raptor_runs(runs_16, method, seed_tag, rng_seed, budget=16)
    if slice_16 != p5_ref:
        diffs = {k: (slice_16.get(k), p5_ref.get(k)) for k in set(slice_16) | set(p5_ref) if slice_16.get(k) != p5_ref.get(k)}
        raise AssertionError(f"N=16 slice mismatch vs Phase 5 for {method}_{seed_tag}: {diffs}")
    return slice_16


def run_raptor_arm_b32(
    method: str,
    seed_tag: str,
    budget: int,
    policy: RaptorPolicy,
    worker_cfg: dict[str, Any],
    ledger_path: Path,
) -> dict[str, Any]:
    if budget < 17:
        raise ValueError(f"Track 2 requires budget >= 17, got {budget}")
    rng_seed = SEED_MAP[seed_tag]
    arm_dir = OUT_ROOT / f"{method}_{seed_tag}"
    summary_path = arm_dir / "arm_summary.json"
    ckpt_path = arm_dir / "checkpoint.pkl"

    if summary_path.exists():
        existing = json.loads(summary_path.read_text(encoding="utf-8"))
        if int(existing.get("budget", 0)) == budget and int(existing.get("completed_iters", 0)) == budget:
            print(f"[P7 RAPTOR W{worker_cfg['worker_id']}] Skipping completed job {method}_{seed_tag}", flush=True)
            return existing

    if not ckpt_path.exists():
        raise FileNotFoundError(
            f"Missing copied Phase 5 checkpoint at {ckpt_path}; stage Phase 5 checkpoints into {OUT_ROOT} first!"
        )

    with ckpt_path.open("rb") as f:
        ck = pickle.load(f)
    rng = ck["rng"]
    valid_corpus = ck["valid_corpus"]
    selector = ck["selector"]
    runs = ck["runs"]
    start_it = len(runs) + 1
    if start_it < 17:
        raise AssertionError(f"Expected start_it >= 17 for {method}_{seed_tag}, got {start_it}")

    # Assert exact bit-for-bit match of N=16 prefix before continuing
    verify_n16_matches_phase5(runs[:16], method, seed_tag, rng_seed)
    print(
        f"\n================ [P7 RAPTOR W{worker_cfg['worker_id']}] ARM={method.upper()} SEED={seed_tag}({rng_seed}) "
        f"RESUME it={start_it}..{budget} (N=16 Phase5 bit-exact OK) ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        if method == "ours_v3_sv":
            parent, sel_diag = selector.select(valid_corpus, iteration=it)
        else:
            parent, sel_diag = selector.select(valid_corpus, rng=rng)

        child_genome = mutate_genome(parent["genome"], rng)
        run_id = f"p7r_{method}_{seed_tag}_i{it:02d}"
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
            _prune_raptor_heavy(nn_dir)
            _prune_raptor_heavy(cls_dir)
            rec = {
                "platform": "raptor",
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
                f"  [P7R W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] fam={child_genome['family']:14s} "
                f"ch={ch_s:4s} par={parent['run_id'][-14:]:14s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:4.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) SV={sv:5.2f} | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [P7R W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
                flush=True,
            )

    slice_16 = verify_n16_matches_phase5(runs[:16], method, seed_tag, rng_seed)
    summary = summarize_raptor_runs(runs, method, seed_tag, rng_seed, budget=budget)
    summary["slice_n16"] = slice_16
    summary["slice_n16_matches_phase5_exact"] = True
    summary["incremental_iters"] = len(runs) - 16
    summary["incremental_wall_s_nn"] = round(sum(float(r.get("wall_s_nn", 0.0)) for r in runs[16:]), 1)
    summary["incremental_wall_s_cls"] = round(sum(float(r.get("wall_s_cls", 0.0)) for r in runs[16:]), 1)

    _atomic_write_text(summary_path, json.dumps(summary, indent=2))
    print(
        f"==> [P7 RAPTOR W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: "
        f"N16_fails={slice_16['confirmed_failures']}->N{budget}_fails={summary['confirmed_failures']} "
        f"cats={slice_16['num_categories_covered']}->{summary['num_categories_covered']} "
        f"aucc={slice_16['aucc_norm']:.4f}->{summary['aucc_norm']:.4f} "
        f"ttff={summary['ttff_confirmed']} errs={summary['exec_errors']}",
        flush=True,
    )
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
    ap.add_argument("--jobs", type=str, required=True, help="Comma-separated method:seed_tag list")
    args = ap.parse_args()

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
    _ = load_frozen_initial_seeds()  # sanity check read-only seed cache exists

    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    jobs = [j.strip() for j in args.jobs.split(",") if j.strip()]
    for job in jobs:
        method, seed_tag = job.split(":")
        run_raptor_arm_b32(method, seed_tag, args.budget, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
