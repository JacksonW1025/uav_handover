#!/usr/bin/env python3
"""
Phase 5 (ISSTA 2027 Method Paper): Unified 5-Seed x N=16 Fuzzing Campaign on PX4 official `mc_nn_control`.
Must be invoked with the MCNN cleanroom venv python (`/home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/venv/bin/python`).

Supports multi-worker parallel execution with strict per-worker isolation:
  - unique PX4 instance (`--instance` in 1..8 -> MAVLink UDP 14540+instance)
  - unique Zenoh TCP port (`7447 + instance`)
  - unique GZ_PARTITION (`mcnn_<pid>_<instance>_<uuid>`)
  - local-only process-tree cleanup (never kills sibling workers!)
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
import subprocess
import sys
import time
import uuid
from pathlib import Path
from typing import Any

from pymavlink import mavutil

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
OUT_ROOT = P5_DIR / "mcnn_v3"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from decomposition import McnnPolicy
from oracle_metrics import (
    MCNN_ALT_LOSS_LIM_M,
    MCNN_TILT_LIM_DEG,
    build_formal_oracle,
    evaluate_mcnn_neural_run,
    evaluate_mcnn_physical_safety,
)
from ours_v3_sv import BaselineSelector, OursV3SVSelector
from phase1_mcnn_fuzz import (
    INITIAL_MILD_SEEDS,
    FuzzSitlRunner,
    _prune_heavy_files,
    genome_to_spec,
    mutate_genome,
)
from run_sitl import BINS_DIR, DEFAULT_SEED, GZ_PLUGIN_BUILD, PX4_DIR

SEED_MAP: dict[str, int] = {
    "s1": 20261129,
    "s2": 20261130,
    "s3": 20261201,
    "s4": 20261202,
    "s5": 20261203,
}


class IsolatedMcnnRunner(FuzzSitlRunner):
    """Multi-worker-safe subclass of FuzzSitlRunner with isolated PX4 instance, MAVLink port, Zenoh port, and GZ_PARTITION."""

    def __init__(
        self,
        spec: dict[str, Any],
        out_dir: Path,
        px4_instance: int = 1,
        cpu_set: str | None = None,
    ) -> None:
        self.px4_instance = int(px4_instance)
        self.cpu_set = cpu_set
        spec = dict(spec)
        spec["zenoh_port"] = 7447 + self.px4_instance
        super().__init__(spec, out_dir)

    def _start_gz(self, world_sdf: Path, models_dir: Path) -> None:
        seed = int(self.spec.get("seed", DEFAULT_SEED))
        env = os.environ.copy()
        env["GZ_IP"] = "127.0.0.1"
        env["GZ_CONFIG_PATH"] = "/usr/share/gz"
        env["GZ_SIM_SERVER_CONFIG_PATH"] = str(PX4_DIR / "src/modules/simulation/gz_bridge/server.config")
        env["GZ_SIM_RESOURCE_PATH"] = ":".join(
            [
                str(models_dir),
                str(PX4_DIR / "Tools/simulation/gz/models"),
                str(PX4_DIR / "Tools/simulation/gz/worlds"),
                env.get("GZ_SIM_RESOURCE_PATH", ""),
            ]
        )
        env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = ":".join(
            [
                str(GZ_PLUGIN_BUILD),
                str(PX4_DIR / "build/px4_sitl_mcnn_vanilla/src/modules/simulation/gz_plugins"),
                env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
            ]
        )
        env["GZ_PARTITION"] = f"mcnn_i{self.px4_instance}_{uuid.uuid4().hex[:10]}"
        self.gz_partition = env["GZ_PARTITION"]

        cmd = ["gz", "sim", "-s", "-r", "--seed", str(seed), str(world_sdf)]
        if self.cpu_set:
            cmd = ["taskset", "-c", self.cpu_set] + cmd
        gz_log = (self.out_dir / "gz.log").open("w", encoding="utf-8")
        self.gz_proc = subprocess.Popen(
            cmd,
            cwd=str(self.out_dir),
            env=env,
            stdout=gz_log,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
        )
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30.0:
            r = subprocess.run(
                ["gz", "service", "-i", "--service", "/world/mcnn_world/scene/info"],
                env=env,
                capture_output=True,
                text=True,
            )
            if "Service providers" in r.stdout:
                return
            time.sleep(0.3)
        raise RuntimeError("Gazebo world did not become ready in time")

    def _start_px4(self) -> Path:
        variant = self.spec.get("px4_variant", "obs")
        px4_bin = BINS_DIR / variant / "px4"
        if not px4_bin.exists():
            raise FileNotFoundError(f"PX4 binary not found: {px4_bin}")
        obs_log_path = self.out_dir / "mcnn_obs.csv"

        env = os.environ.copy()
        env["PATH"] = f"{px4_bin.parent}:{env.get('PATH', '')}"
        env["GZ_IP"] = "127.0.0.1"
        env["GZ_CONFIG_PATH"] = "/usr/share/gz"
        env["GZ_PARTITION"] = self.gz_partition
        env["PX4_SYS_AUTOSTART"] = "4001"
        env["PX4_GZ_STANDALONE"] = "1"
        env["PX4_GZ_WORLD"] = "mcnn_world"
        env["PX4_GZ_MODEL_NAME"] = "x500_mcnn_0"
        env["PX4_ROS2_MIDDLEWARE"] = "zenoh"
        env["HEADLESS"] = "1"
        if variant in ("obs", "cf_probe"):
            env["MCNN_OBS_LOG"] = str(obs_log_path)
        if variant == "cf_probe" and self.spec.get("cf_trim_tau_s") is not None:
            env["MCNN_CF_TRIM_TAU_S"] = str(self.spec["cf_trim_tau_s"])
        if variant == "cf_probe" and self.spec.get("cf_trim_mode") is not None:
            env["MCNN_CF_TRIM_MODE"] = str(self.spec["cf_trim_mode"])
        if variant == "cf_probe" and self.spec.get("cf_nom_hover_u") is not None:
            env["MCNN_CF_NOM_HOVER_U"] = str(self.spec["cf_nom_hover_u"])

        cmd = [str(px4_bin), "-d", "-i", str(self.px4_instance), "-w", str(self.out_dir), str(BINS_DIR / "etc")]
        if self.cpu_set:
            cmd = ["taskset", "-c", self.cpu_set] + cmd
        px4_log = (self.out_dir / "px4.log").open("w", encoding="utf-8")
        self.px4_proc = subprocess.Popen(
            cmd,
            cwd=str(self.out_dir),
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=px4_log,
            stderr=subprocess.STDOUT,
            preexec_fn=os.setsid,
        )
        return obs_log_path

    def _connect_mavlink(self) -> None:
        port = 14540 + self.px4_instance
        self.mav = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}")
        hb = self.mav.wait_heartbeat(timeout=35.0)
        if hb is None:
            raise RuntimeError(f"No MAVLink heartbeat received from PX4 on port {port}")
        for msg_id, interval_us in [(32, 4000), (30, 10000), (245, 100000)]:
            self.mav.mav.command_long_send(
                self.mav.target_system,
                self.mav.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                interval_us,
                0,
                0,
                0,
                0,
                0,
            )


def run_single_mcnn_with_retry(
    run_id: str,
    genome: dict[str, Any],
    out_dir: Path,
    arm: str,
    policy: McnnPolicy,
    worker_cfg: dict[str, Any],
    max_attempts: int = 3,
    keep_ulog: bool = False,
) -> dict[str, Any]:
    """Run one MCNN SITL (neural or classic_keep) with infra-error retry."""
    last_err = None
    total_wall = 0.0
    for attempt in range(1, max_attempts + 1):
        if out_dir.exists():
            shutil.rmtree(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        spec = genome_to_spec(genome, run_id=run_id, arm=arm, group="P5_V3")
        (out_dir / "spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")

        t0 = time.monotonic()
        meta = None
        err = None
        try:
            runner = IsolatedMcnnRunner(
                spec,
                out_dir,
                px4_instance=worker_cfg["instance"],
                cpu_set=worker_cfg.get("cpu_set"),
            )
            meta = runner.run()
        except Exception as exc:
            err = repr(exc)
        total_wall += time.monotonic() - t0

        if err is not None or meta is None or not meta.get("ulog_path"):
            last_err = f"attempt {attempt}: {err or 'missing ulog'}"
            time.sleep(1.0)
            continue

        if arm == "classic_keep":
            phys = evaluate_mcnn_physical_safety(out_dir, is_classic=True)
            if phys.get("status") == "OK":
                if not keep_ulog:
                    _prune_heavy_files(out_dir)
                return {
                    "exec_status": "OK",
                    "attempts": attempt,
                    "wall_s": round(total_wall, 2),
                    "physical": phys,
                    "out_dir": str(out_dir),
                }
            last_err = f"attempt {attempt}: classic eval {phys.get('status')}"
            time.sleep(1.0)
            continue

        ev = evaluate_mcnn_neural_run(out_dir, policy)
        if ev.get("status") == "OK":
            return {
                "exec_status": "OK",
                "attempts": attempt,
                "wall_s": round(total_wall, 2),
                "eval": ev,
                "out_dir": str(out_dir),
            }
        last_err = f"attempt {attempt}: neural eval {ev.get('status')}"
        time.sleep(1.0)

    return {
        "exec_status": "ERROR",
        "attempts": max_attempts,
        "wall_s": round(total_wall, 2),
        "error": last_err or "unknown error",
        "out_dir": str(out_dir),
    }


def prepare_initial_seeds(policy: McnnPolicy, worker_cfg: dict[str, Any]) -> list[dict[str, Any]]:
    """Evaluate Classic-Keep twins for the 4 shared Phase 1 mild seeds and cache enriched v3 seed records."""
    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    seed_cache = OUT_ROOT / "initial_seeds_v3.json"
    if seed_cache.exists():
        cached = json.loads(seed_cache.read_text(encoding="utf-8"))
        if len(cached) == len(INITIAL_MILD_SEEDS):
            print(f"[MCNN] Loaded {len(cached)} cached v3 initial seeds from {seed_cache}", flush=True)
            return cached

    p1_seeds = json.loads((PILOT_DIR / "phase1_mcnn/initial_seeds/seeds_summary.json").read_text(encoding="utf-8"))
    seed_dir = OUT_ROOT / "initial_seeds_classic"
    seed_dir.mkdir(parents=True, exist_ok=True)

    print("=== [MCNN] Preparing 4 Shared Mild Initial Seeds with Classic-Keep Twins ===", flush=True)
    enriched = []
    for s in p1_seeds:
        rid = s["run_id"]
        genome = s["genome"]
        nn_dir = Path(s["out_dir"])
        nn_ev = evaluate_mcnn_neural_run(nn_dir, policy)
        assert nn_ev["status"] == "OK", f"Cached MCNN seed {rid} failed eval: {nn_ev}"

        cls_dir = seed_dir / f"{rid}_classic"
        cls_res = run_single_mcnn_with_retry(
            f"{rid}_classic", genome, cls_dir, arm="classic_keep", policy=policy, worker_cfg=worker_cfg, keep_ulog=False
        )
        assert cls_res["exec_status"] == "OK", f"MCNN seed classic twin failed: {cls_res}"
        orc = build_formal_oracle("mc_nn_control", genome, nn_ev, cls_res["physical"])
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
    print(f"[MCNN] Saved {seed_cache}", flush=True)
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


def run_mcnn_arm(
    method: str,
    seed_tag: str,
    budget: int,
    seed_records: list[dict[str, Any]],
    policy: McnnPolicy,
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
            print(f"[MCNN W{worker_cfg['worker_id']}] Skipping completed job {method}_{seed_tag}", flush=True)
            return existing

    if ckpt_path.exists():
        with ckpt_path.open("rb") as f:
            ck = pickle.load(f)
        rng = ck["rng"]
        valid_corpus = ck["valid_corpus"]
        selector = ck["selector"]
        runs = ck["runs"]
        start_it = len(runs) + 1
        print(f"[MCNN W{worker_cfg['worker_id']}] Resuming {method}_{seed_tag} from iter {start_it}/{budget}", flush=True)
    else:
        rng = random.Random(rng_seed)
        valid_corpus = [copy.deepcopy(r) for r in seed_records]
        if method == "ours_v3_sv":
            selector = OursV3SVSelector()
            init_info = selector.initialize_from_seeds(valid_corpus)
            print(f"[MCNN W{worker_cfg['worker_id']}] Init Ours-v3-SV ({seed_tag}): {init_info}", flush=True)
        else:
            selector = BaselineSelector(method, fail_tilt_deg=MCNN_TILT_LIM_DEG, fail_alt_loss_m=MCNN_ALT_LOSS_LIM_M)
        runs = []
        start_it = 1

    print(
        f"\n================ [MCNN W{worker_cfg['worker_id']}] ARM={method.upper()} SEED={seed_tag}({rng_seed}) B={budget} ================",
        flush=True,
    )

    for it in range(start_it, budget + 1):
        if method == "ours_v3_sv":
            parent, sel_diag = selector.select(valid_corpus, iteration=it)
        else:
            parent, sel_diag = selector.select(valid_corpus, rng=rng)

        child_genome = mutate_genome(parent["genome"], rng)
        run_id = f"p5m_{method}_{seed_tag}_i{it:02d}"
        nn_dir = arm_dir / run_id
        cls_dir = arm_dir / f"{run_id}_classic"

        nn_res = run_single_mcnn_with_retry(
            run_id, child_genome, nn_dir, arm="mcnn_takeover", policy=policy, worker_cfg=worker_cfg, keep_ulog=True
        )
        cls_res = run_single_mcnn_with_retry(
            f"{run_id}_classic", child_genome, cls_dir, arm="classic_keep", policy=policy, worker_cfg=worker_cfg, keep_ulog=False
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
                f"  [M W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] fam={child_genome['family']:17s} "
                f"ch={ch_s:4s} par={parent['run_id'][-14:]:14s} | "
                f"nn=({nnm['max_tilt_deg']:4.1f}d,{nnm['max_alt_loss_m']*100:5.1f}cm,rho={orc['rho_safe_nn']:+.2f}) "
                f"cls=({clm['max_tilt_deg']:4.1f}d,rho={orc['rho_safe_cls']:+.2f}) SV={sv:5.2f} | "
                f"{orc['state']:16s} {orc['categories']} ({rec['wall_s_nn']:.0f}+{rec['wall_s_cls']:.0f}s)",
                flush=True,
            )
        else:
            print(
                f"  [M W{worker_cfg['worker_id']} {method:10s} {seed_tag} {it:02d}/{budget}] ERROR nn={rec.get('error_nn')} cls={rec.get('error_cls')}",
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
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"==> [MCNN W{worker_cfg['worker_id']}] DONE {method}_{seed_tag}: {json.dumps(summary)}", flush=True)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=0)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default=None)
    ap.add_argument("--budget", type=int, default=16)
    ap.add_argument("--prepare-seeds-only", action="store_true")
    ap.add_argument("--jobs", type=str, default="", help="Comma-separated method:seed_tag list")
    args = ap.parse_args()

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    worker_cfg = {
        "worker_id": args.worker_id,
        "instance": args.instance,
        "cpu_set": args.cpu_set,
    }
    policy = McnnPolicy()
    seeds = prepare_initial_seeds(policy, worker_cfg)
    if args.prepare_seeds_only:
        return

    ledger_path = OUT_ROOT / f"ledger_w{args.worker_id}.jsonl"
    jobs = [j.strip() for j in args.jobs.split(",") if j.strip()]
    for job in jobs:
        method, seed_tag = job.split(":")
        run_mcnn_arm(method, seed_tag, args.budget, seeds, policy, worker_cfg, ledger_path)


if __name__ == "__main__":
    main()
