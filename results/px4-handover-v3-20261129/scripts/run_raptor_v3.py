#!/usr/bin/env python3
"""
Phase 5 (ISSTA 2027 Method Paper): Unified 5-Seed x N=16 Fuzzing Campaign on PX4 RAPTOR.
Must be invoked inside `source /home/car/uav_handover/tools/lab-env.sh raptor`.

Supports multi-worker parallel execution with strict per-worker isolation:
  - unique PX4 instance (`--instance`)
  - unique ROS_DOMAIN_ID (`--ros-domain`)
  - unique MicroXRCEAgent UDP port (`--agent-port`)
  - unique GZ_PARTITION per run
  - disjoint CPU pinning (`--cpu-agent`, `--cpu-gz`, `--cpu-px4`)
  - per-run process-group cleanup ONLY (never kills sibling workers!)
  - per-iteration checkpointing & full resumability.

Compares 5 arms identically under unified zero-drift formal Oracle (every iteration paired with Classic-Keep):
  1. random
  2. tilt
  3. margin      (-rho_safe)
  4. ours_nodiv  (scalar sum J_k)
  5. ours_v3_sv  (3-axis Ours-v3-SV)
"""

from __future__ import annotations

import argparse
import copy
import json
import os
import pickle
import random
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
OUT_ROOT = P5_DIR / "raptor_v3"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))

from decomposition import RaptorPolicy
from oracle_metrics import (
    RAPTOR_ALT_LOSS_LIM_M,
    RAPTOR_TILT_LIM_DEG,
    build_formal_oracle,
    evaluate_raptor_neural_run,
    evaluate_raptor_physical_safety,
)
from ours_v3_sv import BaselineSelector, OursV3SVSelector
from phase2_raptor_fuzz import (
    INITIAL_MILD_SEEDS,
    RAPTOR_BIN,
    RAPTOR_BUILD,
    RAPTOR_CHECKOUT,
    RAPTOR_POLICY_TAR,
    RESEARCH_GZ_PLUGINS,
    RESEARCH_MODELS,
    RaptorFuzzRunner,
    _prune_raptor_heavy,
    build_raptor_knots,
    eval_raptor_knots,
    mutate_genome,
)

SEED_MAP: dict[str, int] = {
    "s1": 20261129,
    "s2": 20261130,
    "s3": 20261201,
    "s4": 20261202,
    "s5": 20261203,
}


class IsolatedRaptorRunner(RaptorFuzzRunner):
    """Multi-worker-safe subclass of RaptorFuzzRunner with configurable instance/ports/CPUs and local-only cleanup."""

    def __init__(
        self,
        genome: dict[str, Any],
        out_dir: Path,
        arm: str = "raptor_takeover",
        rini: int = 0,
        rtgt: int = 0,
        rtdec: float = 2.0,
        rrec: float = 0.0,
        sim_seed: int = 20261129,
        instance: int = 21,
        ros_domain_id: int = 71,
        agent_port: int = 18888,
        cpu_agent: str | None = None,
        cpu_gz: str | None = None,
        cpu_px4: str | None = None,
    ) -> None:
        super().__init__(
            genome=genome,
            out_dir=out_dir,
            arm=arm,
            rini=rini,
            rtgt=rtgt,
            rtdec=rtdec,
            rrec=rrec,
            sim_seed=sim_seed,
        )
        self.instance = int(instance)
        self.ros_domain_id = int(ros_domain_id)
        self.agent_port = int(agent_port)
        self.cpu_agent = cpu_agent
        self.cpu_gz = cpu_gz
        self.cpu_px4 = cpu_px4

    def _spawn(self, name: str, argv: list[str], cwd: Path | None = None, cpus: str | None = None) -> subprocess.Popen:
        # Override hardcoded Phase 2 CPU pins with worker-specific disjoint CPU sets
        if name == "agent" and self.cpu_agent:
            cpus = self.cpu_agent
        elif name == "gazebo" and self.cpu_gz:
            cpus = self.cpu_gz
        elif name == "px4" and self.cpu_px4:
            cpus = self.cpu_px4
        return super()._spawn(name, argv, cwd=cwd, cpus=cpus)

    def run(self) -> dict[str, Any]:
        # Monkey-patch ensure_no_stray_raptor inside phase2_raptor_fuzz to no-op during worker execution
        # so sibling parallel workers are NEVER killed; local self.procs killpg handles our own cleanup!
        import phase2_raptor_fuzz as p2mod

        orig_clean = p2mod.ensure_no_stray_raptor
        p2mod.ensure_no_stray_raptor = lambda: None
        try:
            res = super().run()
        finally:
            p2mod.ensure_no_stray_raptor = orig_clean
            # Immediately remove rootfs after flight.ulg has been copied out (saves ~40 MB/run!)
            rf = self.out / "rootfs"
            if rf.is_dir():
                shutil.rmtree(rf, ignore_errors=True)
        return res


def run_single_raptor_with_retry(
    genome: dict[str, Any],
    out_dir: Path,
    arm: str,
    policy: RaptorPolicy,
    worker_cfg: dict[str, Any],
    max_attempts: int = 3,
    keep_ulog: bool = False,
) -> dict[str, Any]:
    """Run one RAPTOR SITL (neural or classic_keep) with infra-error retry."""
    last_err = None
    total_wall = 0.0
    for attempt in range(1, max_attempts + 1):
        runner = IsolatedRaptorRunner(
            genome=genome,
            out_dir=out_dir,
            arm=arm,
            rini=0,
            rtgt=0,
            rrec=0.0,
            sim_seed=20261129,
            instance=worker_cfg["instance"],
            ros_domain_id=worker_cfg["ros_domain_id"],
            agent_port=worker_cfg["agent_port"],
            cpu_agent=worker_cfg.get("cpu_agent"),
            cpu_gz=worker_cfg.get("cpu_gz"),
            cpu_px4=worker_cfg.get("cpu_px4"),
        )
        res = runner.run()
        total_wall += float(res.get("wall_s", 0.0))
        if not res.get("has_ulog"):
            last_err = f"attempt {attempt}: missing flight.ulg ({res.get('reason')})"
            time.sleep(1.0)
            continue

        if arm == "classic_keep":
            phys = evaluate_raptor_physical_safety(out_dir, run_res=res)
            if phys.get("status") == "OK":
                if not keep_ulog:
                    _prune_raptor_heavy(out_dir)
                return {
                    "exec_status": "OK",
                    "attempts": attempt,
                    "wall_s": round(total_wall, 2),
                    "run_result": res,
                    "physical": phys,
                    "out_dir": str(out_dir),
                }
            last_err = f"attempt {attempt}: classic eval {phys.get('status')}"
            time.sleep(1.0)
            continue

        ev = evaluate_raptor_neural_run(out_dir, genome, policy, run_res=res)
        if ev.get("status") == "OK":
            return {
                "exec_status": "OK",
                "attempts": attempt,
                "wall_s": round(total_wall, 2),
                "run_result": res,
                "eval": ev,
                "out_dir": str(out_dir),
            }
        last_err = f"attempt {attempt}: neural eval {ev.get('status')} ({res.get('reason')})"
        time.sleep(1.0)

    return {
        "exec_status": "ERROR",
        "attempts": max_attempts,
        "wall_s": round(total_wall, 2),
        "error": last_err or "unknown error",
        "out_dir": str(out_dir),
    }


def prepare_initial_seeds(policy: RaptorPolicy, worker_cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Evaluate Classic-Keep twins for the 4 shared Phase 2 mild seeds and cache enriched v3 seed records."""
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    seed_cache = OUT_ROOT / "initial_seeds_v3.json"
    if seed_cache.exists():
        cached = json.loads(seed_cache.read_text(encoding="utf-8"))
        if len(cached) == len(INITIAL_MILD_SEEDS):
            print(f"[RAPTOR] Loaded {len(cached)} cached v3 initial seeds from {seed_cache}", flush=True)
            return cached

    p2_seeds = json.loads((PILOT_DIR / "phase2_raptor/initial_seeds/seeds_summary.json").read_text(encoding="utf-8"))
    seed_dir = OUT_ROOT / "initial_seeds_classic"
    seed_dir.mkdir(parents=True, exist_ok=True)

    print("=== [RAPTOR] Preparing 4 Shared Mild Initial Seeds with Classic-Keep Twins ===", flush=True)
    enriched = []
    for s in p2_seeds:
        rid = s["run_id"]
        genome = s["genome"]
        nn_dir = Path(s["out_dir"])
        nn_ev = evaluate_raptor_neural_run(nn_dir, genome, policy, run_res=s.get("run_result"))
        assert nn_ev["status"] == "OK", f"Cached RAPTOR seed {rid} failed eval: {nn_ev}"

        cls_dir = seed_dir / f"{rid}_classic"
        cls_res = run_single_raptor_with_retry(
            genome, cls_dir, arm="classic_keep", policy=policy, worker_cfg=worker_cfg, keep_ulog=False
        )
        assert cls_res["exec_status"] == "OK", f"RAPTOR seed classic twin failed: {cls_res}"
        orc = build_formal_oracle("raptor", genome, nn_ev, cls_res["physical"])
        assert orc["state"] != "INVALID", f"Initial mild seed {rid} was INVALID: {orc}"

        rec = {
            "run_id": rid,
            "method": "init_seed",
            "genome": genome,
            "exec_status": "OK",
            "wall_s_nn": float(s.get("wall_s", 0.0)),
            "wall_s_cls": float(cls_res["wall_s"]),
            "v3_metrics": nn_ev["v3_metrics"],
            "oracle": orc,
            "out_dir": str(nn_dir),
            "cls_out_dir": str(cls_dir),
        }
        enriched.append(rec)
        print(
            f"  SEED {rid:22s}: state={orc['state']:16s} rho_nn={orc['rho_safe_nn']:+.3f} "
            f"rho_cls={orc['rho_safe_cls']:+.3f} d_rho={orc['delta_rho_twin']:+.3f} SV={nn_ev['v3_metrics']['S_V']:.4f} "
            f"cls_wall={cls_res['wall_s']:.1f}s",
            flush=True,
        )

    seed_cache.write_text(json.dumps(enriched, indent=2), encoding="utf-8")
    print(f"[RAPTOR] Saved {seed_cache}", flush=True)
    return enriched


def compute_aucc(runs: list[dict[str, Any]], budget: int, n_cats: int = 4) -> dict[str, Any]:
    seen: set[str] = set()
    curve: list[int] = []
    by_it = {int(r["iter"]): r for r in runs}
    for it in range(1, budget + 1):
        r = by_it.get(it)
        if r and r.get("oracle", {}).get("state") == "SAFETY_FAILURE":
            seen.update(r["oracle"].get("categories", []))
        curve.append(len(seen))
    aucc_raw = float(sum(curve) / max(1, budget))
    aucc_norm = float(aucc_raw / max(1, n_cats))
    return {"aucc_norm": round(aucc_norm, 4), "aucc_raw": round(aucc_raw, 4), "coverage_curve": curve}


def run_raptor_arm(
    method: str,
    seed_tag: str,
    budget: int,
    seed_records: list[dict[str, Any]],
    policy: RaptorPolicy,
    worker_cfg: dict[str, Any],
    ledger_path: Path,
) -> dict[str, Any]:
    rng_seed = SEED_MAP[seed_tag]
    arm_dir = OUT_ROOT / f"{method}_{seed_tag}"
    arm_dir.mkdir(parents=True, exist_ok=True)
    summary_path = arm_dir / "arm_summary.json"
    ckpt_path = arm_dir / "checkpoint.pkl"

    if summary_path.exists():
        existing = json.loads(summary_path.read_text(encoding="utf-8"))
        if int(existing.get("budget", 0)) == budget and int(existing.get("completed_iters", 0)) == budget:
            print(f"[RAPTOR W{worker_cfg['worker_id']}] Skipping completed job {method}_{seed_tag}", flush=True)
            return existing

    # Initialize or resume from checkpoint
    if ckpt_path.exists():
        with ckpt_path.open("rb") as f:
            ck = pickle.load(f)
        rng = ck["rng"]
        valid_corpus = ck["valid_corpus"]
        selector = ck["selector"]
        runs = ck["runs"]
        start_it = len(runs) + 1
        print(f"[RAPTOR W{worker_cfg['worker_id']}] Resuming {method}_{seed_tag} from iter {start_it}/{budget}", flush=True)
    else:
        rng = random.Random(rng_seed)
        valid_corpus = [copy.deepcopy(r) for r in seed_records]
        if method == "ours_v3_sv":
            selector = OursV3SVSelector()
            init_info = selector.initialize_from_seeds(valid_corpus)
            print(f"[RAPTOR W{worker_cfg['worker_id']}] Init Ours-v3-SV ({seed_tag}): {init_info}", flush=True)
        else:
            selector = BaselineSelector(method, fail_tilt_deg=RAPTOR_TILT_LIM_DEG, fail_alt_loss_m=RAPTOR_ALT_LOSS_LIM_M)
        runs = []
        start_it = 1

    print(
        f"\n================ [RAPTOR W{worker_cfg['worker_id']}] ARM={method.upper()} SEED={seed_tag}({rng_seed}) B={budget} ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        if method == "ours_v3_sv":
            parent, sel_diag = selector.select(valid_corpus, iteration=it)
        else:
            parent, sel_diag = selector.select(valid_corpus, rng=rng)

        child_genome = mutate_genome(parent["genome"], rng)
        run_id = f"p5r_{method}_{seed_tag}_i{it:02d}"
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
            # Keep full ULog only for confirmed SAFETY_FAILURE; prune PASS / LATENT_VIOLATION / INVALID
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

        # Valid non-INVALID runs enter elite corpus; INVALID is discarded from corpus!
        if rec["exec_status"] == "OK" and rec["oracle"]["state"] != "INVALID":
            valid_corpus.append(rec)

        if method == "ours_v3_sv":
            upd = selector.update(sel_diag["selected_channel"], rec, valid_corpus)
            rec["ucb_update"] = upd

        runs.append(rec)
        (arm_dir / f"iter_{it:02d}.json").write_text(json.dumps(rec, indent=2), encoding="utf-8")
        with ledger_path.open("a", encoding="utf-8") as lf:
            lf.write(json.dumps(rec) + "\n")
            lf.flush()
        with ckpt_path.open("wb") as cf:
            pickle.dump({"rng": rng, "valid_corpus": valid_corpus, "selector": selector, "runs": runs}, cf)

        orc = rec["oracle"]
        if rec["exec_status"] == "OK":
            nnm = orc["nn_metrics"]
            clm = orc["cls_metrics"]
            sv = rec["v3_metrics"]["S_V"]
            ch_s = str(sel_diag.get("selected_channel"))
            print(
                f"  [R W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] fam={child_genome['family']:14s} "
                f"ch={ch_s:4s} par={parent['run_id'][-14:]:14s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:4.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) SV={sv:5.2f} | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [R W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
                flush=True,
            )

    # Summarize arm
    states = [r["oracle"]["state"] for r in runs]
    fails = [r for r in runs if r["oracle"]["state"] == "SAFETY_FAILURE"]
    invalids = [r for r in runs if r["oracle"]["state"] == "INVALID"]
    latents = [r for r in runs if r["oracle"]["state"] == "LATENT_VIOLATION"]
    passes = [r for r in runs if r["oracle"]["state"] == "PASS"]
    ttff = min((int(r["iter"]) for r in fails), default=None)
    cats = sorted({c for r in fails for c in r["oracle"].get("categories", [])})
    ffams = sorted({r["genome"]["family"] for r in fails})
    aucc = compute_aucc(runs, budget, n_cats=4)

    summary = {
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
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"==> [RAPTOR W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: {json.dumps(summary)}", flush=True)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=0)
    ap.add_argument("--instance", type=int, default=21)
    ap.add_argument("--ros-domain", type=int, default=71)
    ap.add_argument("--agent-port", type=int, default=18888)
    ap.add_argument("--cpu-agent", type=str, default=None)
    ap.add_argument("--cpu-gz", type=str, default=None)
    ap.add_argument("--cpu-px4", type=str, default=None)
    ap.add_argument("--budget", type=int, default=16)
    ap.add_argument("--prepare-seeds-only", action="store_true")
    ap.add_argument("--jobs", type=str, default="", help="Comma-separated method:seed_tag list, e.g. ours_v3_sv:s1,margin:s1")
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
    seeds = prepare_initial_seeds(policy, worker_cfg)
    if args.prepare_seeds_only:
        return

    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    jobs = [j.strip() for j in args.jobs.split(",") if j.strip()]
    for job in jobs:
        method, seed_tag = job.split(":")
        run_raptor_arm(method, seed_tag, args.budget, seeds, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
