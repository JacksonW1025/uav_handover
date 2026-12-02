#!/usr/bin/env python3
"""
Phase 8 (Track 2): HP-CliffLock (`ours_v3_plus`) Seamless Continuation on PX4 `RAPTOR` N=16 -> N=32.
5-Seed x it=17..32 (160 incremental SITL runs).

Zero-contamination protocol:
  - Read-only copies `phase6_v3plus/raptor_v3plus/ours_v3_plus_s1..s5/checkpoint.pkl`
    (and `iter_01..16.json`) into `phase8_px4_polish/hp_clifflock_raptor_b32/`.
    NEVER modifies anything in `phase6_v3plus/`.
  - Asserts 100% bit-exact match of N=16 slice against frozen `phase6_v3plus/final_metrics_v3plus.json`
    before running it=17..32 and again upon completion.
  - Directly imports frozen `phase6_v3plus/ours_v3_plus.py` and `phase5_v3_paper/oracle_metrics.py`.

Must be invoked inside `source /home/car/uav_handover/tools/lab-env.sh raptor`.
"""

from __future__ import annotations

import argparse
import json
import os
import pickle
import shutil
import sys
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P6_DIR = PILOT_DIR / "phase6_v3plus"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
OUT_ROOT = P8_DIR / "hp_clifflock_raptor_b32"
P6_RAPTOR_DIR = P6_DIR / "raptor_v3plus"
P6_FINAL_JSON = P6_DIR / "final_metrics_v3plus.json"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, str(P6_DIR))

from decomposition import RaptorPolicy
from oracle_metrics import build_formal_oracle
from ours_v3_plus import OursV3PlusSelector  # noqa: F401 (needed for unpickling)
from phase2_raptor_fuzz import _prune_raptor_heavy, mutate_genome
from run_raptor_v3 import (
    SEED_MAP,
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


def verify_n16_matches_phase6(runs_16: list[dict[str, Any]], seed_tag: str, rng_seed: int) -> dict[str, Any]:
    """100% bit-exact assertion against frozen Phase 6 final_metrics_v3plus.json AND arm_summary.json."""
    method = "ours_v3_plus"
    p6_final = json.loads(P6_FINAL_JSON.read_text(encoding="utf-8"))
    p6_ref_final = {
        k: v
        for k, v in p6_final["raptor_5seed_benchmark"][method]["per_seed"][seed_tag].items()
        if k != "provenance"
    }
    p6_ref_arm = json.loads((P6_RAPTOR_DIR / f"{method}_{seed_tag}" / "arm_summary.json").read_text(encoding="utf-8"))
    slice_16 = summarize_raptor_runs(runs_16, method, seed_tag, rng_seed, budget=16)

    if slice_16 != p6_ref_final:
        diffs = {k: (slice_16.get(k), p6_ref_final.get(k)) for k in set(slice_16) | set(p6_ref_final) if slice_16.get(k) != p6_ref_final.get(k)}
        raise AssertionError(f"N=16 slice mismatch vs Phase 6 final_metrics for {seed_tag}: {diffs}")
    if slice_16 != p6_ref_arm:
        diffs = {k: (slice_16.get(k), p6_ref_arm.get(k)) for k in set(slice_16) | set(p6_ref_arm) if slice_16.get(k) != p6_ref_arm.get(k)}
        raise AssertionError(f"N=16 slice mismatch vs Phase 6 arm_summary for {seed_tag}: {diffs}")
    return slice_16


def stage_phase6_checkpoints() -> dict[str, Any]:
    """Read-only copy of Phase 6 checkpoints + iter_01..16.json into phase8_px4_polish/hp_clifflock_raptor_b32/."""
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    staged = {}
    for seed_tag in ("s1", "s2", "s3", "s4", "s5"):
        src_dir = P6_RAPTOR_DIR / f"ours_v3_plus_{seed_tag}"
        dst_dir = OUT_ROOT / f"ours_v3_plus_{seed_tag}"
        dst_dir.mkdir(parents=True, exist_ok=True)
        dst_ckpt = dst_dir / "checkpoint.pkl"
        if not dst_ckpt.exists():
            shutil.copy2(src_dir / "checkpoint.pkl", dst_ckpt)
            for it in range(1, 17):
                src_it = src_dir / f"iter_{it:02d}.json"
                if src_it.exists() and not (dst_dir / f"iter_{it:02d}.json").exists():
                    shutil.copy2(src_it, dst_dir / f"iter_{it:02d}.json")
        with dst_ckpt.open("rb") as f:
            ck = pickle.load(f)
        s16 = verify_n16_matches_phase6(ck["runs"][:16], seed_tag, SEED_MAP[seed_tag])
        staged[seed_tag] = {
            "runs_in_ckpt": len(ck["runs"]),
            "valid_corpus_len": len(ck["valid_corpus"]),
            "n16_bit_exact_match": True,
            "n16_fails": s16["confirmed_failures"],
            "n16_aucc": s16["aucc_norm"],
        }
    audit = {
        "arms_verified": len(staged),
        "arms_total": 5,
        "all_bit_exact_match": all(v["n16_bit_exact_match"] for v in staged.values()),
        "per_seed": staged,
    }
    _atomic_write_text(OUT_ROOT / "n16_bit_exact_precheck.json", json.dumps(audit, indent=2))
    print(f"[P8-CLIFFLOCK STAGE] Verified 5/5 Phase 6 checkpoints bit-exact: {json.dumps(audit)}", flush=True)
    return audit


def run_clifflock_seed_b32(
    seed_tag: str,
    budget: int,
    policy: RaptorPolicy,
    worker_cfg: dict[str, Any],
    ledger_path: Path,
) -> dict[str, Any]:
    method = "ours_v3_plus"
    rng_seed = SEED_MAP[seed_tag]
    arm_dir = OUT_ROOT / f"{method}_{seed_tag}"
    summary_path = arm_dir / "arm_summary.json"
    ckpt_path = arm_dir / "checkpoint.pkl"

    if summary_path.exists():
        existing = json.loads(summary_path.read_text(encoding="utf-8"))
        if int(existing.get("budget", 0)) == budget and int(existing.get("completed_iters", 0)) == budget:
            print(f"[P8-CLIFFLOCK W{worker_cfg['worker_id']}] Skipping completed {method}_{seed_tag}", flush=True)
            return existing

    if not ckpt_path.exists():
        raise FileNotFoundError(f"Missing staged checkpoint {ckpt_path}; run --stage-only first!")

    with ckpt_path.open("rb") as f:
        ck = pickle.load(f)
    rng = ck["rng"]
    valid_corpus = ck["valid_corpus"]
    selector = ck["selector"]
    runs = ck["runs"]
    start_it = len(runs) + 1
    assert isinstance(selector, OursV3PlusSelector), f"Unexpected selector type: {type(selector)}"
    assert start_it >= 17, f"Expected start_it >= 17, got {start_it}"

    verify_n16_matches_phase6(runs[:16], seed_tag, rng_seed)
    print(
        f"\n================ [P8-CLIFFLOCK W{worker_cfg['worker_id']}] ARM=HP-CLIFFLOCK SEED={seed_tag}({rng_seed}) "
        f"RESUME it={start_it}..{budget} (N=16 Phase6 bit-exact OK) ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        parent, sel_diag = selector.select(valid_corpus, iteration=it)
        child_genome = mutate_genome(parent["genome"], rng)
        run_id = f"p8r_clifflock_{seed_tag}_i{it:02d}"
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
                f"  [P8R-CL W{worker_cfg['worker_id']} {seed_tag} {it:02d}/{budget}] fam={child_genome['family']:14s} "
                f"ch={ch_s:4s} par={parent['run_id'][-14:]:14s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:4.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) SV={sv:5.2f} | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [P8R-CL W{worker_cfg['worker_id']} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
                flush=True,
            )

    slice_16 = verify_n16_matches_phase6(runs[:16], seed_tag, rng_seed)
    summary = summarize_raptor_runs(runs, method, seed_tag, rng_seed, budget=budget)
    summary["slice_n16"] = slice_16
    summary["slice_n16_matches_phase6_exact"] = True
    summary["incremental_iters"] = len(runs) - 16
    summary["incremental_wall_s_nn"] = round(sum(float(r.get("wall_s_nn", 0.0)) for r in runs[16:]), 1)
    summary["incremental_wall_s_cls"] = round(sum(float(r.get("wall_s_cls", 0.0)) for r in runs[16:]), 1)

    _atomic_write_text(summary_path, json.dumps(summary, indent=2))
    print(
        f"==> [P8-CLIFFLOCK W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: "
        f"N16_fails={slice_16['confirmed_failures']}->N{budget}_fails={summary['confirmed_failures']} "
        f"cats={slice_16['num_categories_covered']}->{summary['num_categories_covered']} "
        f"aucc={slice_16['aucc_norm']:.4f}->{summary['aucc_norm']:.4f} ttff={summary['ttff_confirmed']}",
        flush=True,
    )
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage-only", action="store_true", help="Copy Phase 6 checkpoints & assert bit-exact N=16")
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=21)
    ap.add_argument("--ros-domain", type=int, default=71)
    ap.add_argument("--agent-port", type=int, default=18888)
    ap.add_argument("--cpu-agent", type=str, default=None)
    ap.add_argument("--cpu-gz", type=str, default=None)
    ap.add_argument("--cpu-px4", type=str, default=None)
    ap.add_argument("--budget", type=int, default=32)
    ap.add_argument("--seeds", type=str, default="", help="Comma-separated seed tags, e.g. s1,s2")
    args = ap.parse_args()

    if args.stage_only:
        stage_phase6_checkpoints()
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
    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    for seed_tag in [s.strip() for s in args.seeds.split(",") if s.strip()]:
        run_clifflock_seed_b32(seed_tag, args.budget, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
