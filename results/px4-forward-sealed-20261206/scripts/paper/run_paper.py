#!/usr/bin/env python3
"""
Paper-Scale Parallel Closed-Loop Switching Fuzzer Runner for PX4 `mc_nn_control` & `mc_raptor`.

Matrix:
  - 5 paired arms: Ours (Ours-v2 CorpP20), Abl-HardMin-STL, Abl-Hx-Only, Abl-Bu-Only, Random-Uniform
  - 5 paired random seeds: 202612051..202612055
  - Budgets: mc_nn_control N=24 (4 workers); mc_raptor N=30 (3 workers)
  - Greedy LPT partitioning across permanent 1-to-1 worker slots (zero ROS_DOMAIN_ID/port switching),
    full JSON checkpoint resumability, and immediate per-pair _tmp/rootfs/.ulg purge (< 500 MiB total).
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path
from typing import Any

import numpy as np

SCRIPTS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS_DIR))

from common_env import PAPER_ROOT
from fuzzer_core import (
    GENOME_DIM,
    GUIDED_ARMS,
    PAPER_ARMS,
    PAPER_SEEDS,
    CampaignState,
    CorpusEntry,
    cold_start_genomes,
    compute_hx_stl,
    genome_delta,
    genome_to_scenario,
    mutate_adaptive_momentum,
    select_parent,
    should_push_momentum,
)


def _worker_slots(stack: str, n_workers: int) -> list[dict[str, Any]]:
    if stack == "mc_nn_control":
        base = [
            {"slot": 0, "instance": 1, "cpu_set": "0-2"},
            {"slot": 1, "instance": 2, "cpu_set": "3-5"},
            {"slot": 2, "instance": 3, "cpu_set": "6-8"},
            {"slot": 3, "instance": 4, "cpu_set": "9-11"},
        ]
        return base[:n_workers]
    if stack == "mc_raptor":
        base = [
            {"slot": 0, "instance": 21, "ros_domain_id": 71, "agent_port": 18888, "cpu_agent": "0", "cpu_gz": "1", "cpu_px4": "2-3"},
            {"slot": 1, "instance": 22, "ros_domain_id": 72, "agent_port": 18898, "cpu_agent": "4", "cpu_gz": "5", "cpu_px4": "6-7"},
            {"slot": 2, "instance": 23, "ros_domain_id": 73, "agent_port": 18908, "cpu_agent": "8", "cpu_gz": "9", "cpu_px4": "10-11"},
        ]
        return base[:n_workers]
    raise ValueError(f"Unknown stack: {stack}")


def _make_invalid_fallback_summary(stack: str, scenario: dict[str, Any], err_msg: str) -> dict[str, Any]:
    return {
        "stack": stack,
        "pair_id": scenario["pair_id"],
        "stratum": scenario.get("stratum", "paper"),
        "scenario": scenario,
        "runner_exception_invalid": err_msg,
        "classic": {"dominant_modality": "hard", "rho_6dof": -1.0},
        "handover": {"dominant_modality": "hard", "rho_6dof": -1.0},
        "feedback": {
            "B_u": 0.0,
            "H_x": 0.0,
            "H_x_stl": 0.0,
            "mod_sum_deg": 0.0,
            "passive": {},
        },
        "oracle": {
            "eps_default": 0.05,
            "verdict": "INVALID",
            "verdicts_by_eps": {"0.03": "INVALID", "0.05": "INVALID", "0.10": "INVALID"},
            "rho_C": -1.0,
            "rho_N": -1.0,
            "delta_rho": 0.0,
            "single_run_fail": True,
            "single_run_fp_at_005": True,
            "violated_modalities": [],
            "failure_signature": None,
        },
        "wall_s_classic": 0.0,
        "wall_s_handover": 0.0,
    }


def _eval_pair_on_slot(stack: str, scenario: dict[str, Any], out_dir: Path, slot: dict[str, Any]) -> dict[str, Any]:
    pair_id = scenario["pair_id"]
    json_path = out_dir / "json" / f"{pair_id}.json"
    if json_path.exists():
        return json.loads(json_path.read_text(encoding="utf-8"))

    if stack == "mc_nn_control":
        from run_mcnn_pair import run_mcnn_twin_pair
        try:
            return run_mcnn_twin_pair(
                scenario, out_dir,
                instance=slot["instance"],
                cpu_set=slot["cpu_set"],
                keep_temp=False,
                max_attempts=3,
            )
        except Exception as exc:
            err = repr(exc)
            print(f"[WARN {stack} s{slot['slot']}] {pair_id} runner exception -> INVALID: {err}", flush=True)
            summary = _make_invalid_fallback_summary(stack, scenario, err)
            json_path.parent.mkdir(parents=True, exist_ok=True)
            json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
            return summary

    if stack == "mc_raptor":
        from run_raptor_pair import run_raptor_twin_pair
        try:
            return run_raptor_twin_pair(
                scenario, out_dir,
                instance=slot["instance"],
                ros_domain_id=slot["ros_domain_id"],
                agent_port=slot["agent_port"],
                cpu_agent=slot["cpu_agent"],
                cpu_gz=slot["cpu_gz"],
                cpu_px4=slot["cpu_px4"],
                keep_temp=False,
                dump_param_audit=False,
                max_attempts=3,
            )
        except Exception as exc:
            err = repr(exc)
            print(f"[WARN {stack} s{slot['slot']}] {pair_id} runner exception -> INVALID: {err}", flush=True)
            summary = _make_invalid_fallback_summary(stack, scenario, err)
            json_path.parent.mkdir(parents=True, exist_ok=True)
            json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
            return summary

    raise ValueError(f"Unknown stack: {stack}")


def _run_shared_init_one(args: tuple[str, int, str, str, list[float], dict[str, Any]]) -> dict[str, Any]:
    stack, idx, cid, desc, u_list, slot = args
    init_dir = PAPER_ROOT / stack / "shared_init"
    u = np.asarray(u_list, dtype=np.float64)
    sc = genome_to_scenario(stack, u, pair_id=cid, sim_seed=20001 + idx, stratum=desc)
    res = _eval_pair_on_slot(stack, sc, init_dir, slot)
    o = res["oracle"]
    fb = res["feedback"]
    cmd0 = res.get("timing", {}).get("switch_cmd_rel_s", [0.0])[0]
    print(
        f"[INIT {stack:13s}] {cid:20s} | {o['verdict']:7s} | rho_C={o['rho_C']:+.3f} rho_N={o['rho_N']:+.3f} "
        f"| Bu={fb['B_u']:.4f} Hx={fb['H_x']:.4f} Hx_stl={fb.get('H_x_stl', compute_hx_stl(o['rho_C'], o['rho_N'])):.4f} "
        f"| cmd0={cmd0:+.4f}s | wall={res.get('wall_s_classic',0):.0f}+{res.get('wall_s_handover',0):.0f}s",
        flush=True,
    )
    return res


def _history_record(
    iter_idx: int,
    summary: dict[str, Any],
    u: np.ndarray,
    sel_diag: dict[str, Any] | None,
    mut_meta: dict[str, Any] | None,
    mom_pushed: bool,
    mom_reason: str,
    is_shared_init: bool = False,
) -> dict[str, Any]:
    o = summary["oracle"]
    fb = summary["feedback"]
    sc = summary["scenario"]
    t_info = summary.get("timing", {})
    pa = summary.get("prefix_audit", {})
    hx_stl = float(fb.get("H_x_stl", compute_hx_stl(o["rho_C"], o["rho_N"])))
    cmd_rel = t_info.get("switch_cmd_rel_s", [])
    return {
        "iter": int(iter_idx),
        "pair_id": summary["pair_id"],
        "is_shared_init": bool(is_shared_init),
        "verdict": o["verdict"],
        "verdicts_by_eps": o.get("verdicts_by_eps", {}),
        "rho_C": float(o["rho_C"]),
        "rho_N": float(o["rho_N"]),
        "delta_rho": float(o["delta_rho"]),
        "single_run_fail": bool(o.get("single_run_fail", o["rho_N"] <= 0.0)),
        "single_run_fp_at_005": bool(o.get("single_run_fp_at_005", o["rho_C"] < 0.05 and o["rho_N"] <= 0.0)),
        "dominant_modality_N": summary["handover"].get("dominant_modality", "hard"),
        "dominant_modality_C": summary["classic"].get("dominant_modality", "hard"),
        "violated_modalities": o.get("violated_modalities", []),
        "failure_signature": o.get("failure_signature"),
        "k_switches": int(sc.get("k_switches", 1)),
        "maneuver": sc.get("maneuver", ""),
        "speed_m_s": float(sc.get("speed_m_s", 0.0)),
        "B_u": float(fb["B_u"]),
        "H_x": float(fb["H_x"]),
        "H_x_stl": hx_stl,
        "passive_Bu": fb.get("passive", {}),
        "cmd_rel_0_s": float(cmd_rel[0]) if cmd_rel else None,
        "pre_dp_m": float(pa["max_dp_m"]) if "max_dp_m" in pa else None,
        "selection": sel_diag,
        "mutation": mut_meta,
        "momentum_pushed": bool(mom_pushed),
        "momentum_reason": mom_reason,
        "genome": [round(float(x), 6) for x in u],
        "wall_s": round(float(summary.get("wall_s_classic", 0.0)) + float(summary.get("wall_s_handover", 0.0)), 2),
        "runner_exception_invalid": summary.get("runner_exception_invalid"),
    }


def _arm_slug(arm: str) -> str:
    return arm.lower().replace("-", "_").replace(" ", "_")


def _run_one_campaign(
    stack: str,
    arm: str,
    seed: int,
    budget: int,
    shared_init_records: list[dict[str, Any]],
    slot: dict[str, Any],
) -> dict[str, Any]:
    t_camp0 = time.monotonic()
    slug = _arm_slug(arm)
    camp_dir = PAPER_ROOT / stack / "campaigns" / f"{slug}_s{seed}"
    ckpt_path = camp_dir / "checkpoint.json"
    camp_dir.mkdir(parents=True, exist_ok=True)

    if ckpt_path.exists():
        state, rng = CampaignState.load(ckpt_path)
        print(
            f"[RESUME {stack:13s} | s{slot['slot']}] {arm:15s} s{seed} at iter={len(state.history)}/{budget}",
            flush=True,
        )
    else:
        state = CampaignState(stack=stack, arm=arm, seed=seed, budget=budget)
        rng = np.random.default_rng(seed)

        if arm in GUIDED_ARMS:
            for i_init, init_sum in enumerate(shared_init_records, start=1):
                u_init = np.asarray(init_sum["scenario"]["genome"], dtype=np.float64)
                o = init_sum["oracle"]
                fb = init_sum["feedback"]
                hx_stl = float(fb.get("H_x_stl", compute_hx_stl(o["rho_C"], o["rho_N"])))
                if o["verdict"] in ("PASS", "FAILURE"):
                    state.corpus.append(CorpusEntry(
                        iter_idx=i_init,
                        pair_id=init_sum["pair_id"],
                        genome=u_init,
                        verdict=o["verdict"],
                        rho_C=float(o["rho_C"]),
                        rho_N=float(o["rho_N"]),
                        B_u=float(fb["B_u"]),
                        H_x=float(fb["H_x"]),
                        H_x_stl=hx_stl,
                        failure_signature=o.get("failure_signature"),
                        n_sel=0,
                    ))
                else:
                    state.invalid_count += 1
                state.history.append(_history_record(
                    iter_idx=i_init,
                    summary=init_sum,
                    u=u_init,
                    sel_diag=None,
                    mut_meta={"op": "shared_cold_start"},
                    mom_pushed=False,
                    mom_reason="init",
                    is_shared_init=True,
                ))
            state.save(ckpt_path, rng)

    start_iter = len(state.history) + 1
    for it in range(start_iter, budget + 1):
        pair_id = f"{slug}_s{seed}_t{it:02d}"
        sim_seed = int((seed * 100 + it) % 2_000_000_000)

        sel_diag = None
        mut_meta = None
        parent_entry = None

        if arm == "Random-Uniform":
            child_u = rng.uniform(0.0, 1.0, size=GENOME_DIM)
            mut_meta = {"op": "random_uniform"}
        else:
            parent_idx, sel_diag = select_parent(state.corpus, arm=arm, rng=rng)
            parent_entry = state.corpus[parent_idx]
            parent_entry.n_sel += 1
            child_u, mut_meta = mutate_adaptive_momentum(
                parent_entry.genome,
                parent_entry.rho_N,
                state.momentum_queue,
                rng,
            )

        sc = genome_to_scenario(stack, child_u, pair_id=pair_id, sim_seed=sim_seed, stratum=f"{arm}_s{seed}")
        if parent_entry is not None:
            sc["parent_pair_id"] = parent_entry.pair_id
            sc["perturbation_desc"] = mut_meta["op"]

        summary = _eval_pair_on_slot(stack, sc, camp_dir, slot)
        o = summary["oracle"]
        fb = summary["feedback"]
        verdict = str(o["verdict"])
        hx_stl = float(fb.get("H_x_stl", compute_hx_stl(o["rho_C"], o["rho_N"])))

        mom_pushed = False
        mom_reason = "random"
        if verdict in ("PASS", "FAILURE"):
            if arm in GUIDED_ARMS and parent_entry is not None:
                corpus_rho_min = min(e.rho_N for e in state.corpus)
                mom_pushed, mom_reason = should_push_momentum(
                    arm=arm,
                    parent=parent_entry,
                    child_hx=float(fb["H_x"]),
                    child_hx_stl=hx_stl,
                    child_bu=float(fb["B_u"]),
                    child_verdict=verdict,
                    child_rho_n=float(o["rho_N"]),
                    corpus_rho_min=float(corpus_rho_min),
                )
                if mom_pushed:
                    state.momentum_queue.append(genome_delta(parent_entry.genome, child_u))
            state.corpus.append(CorpusEntry(
                iter_idx=it,
                pair_id=pair_id,
                genome=child_u,
                verdict=verdict,
                rho_C=float(o["rho_C"]),
                rho_N=float(o["rho_N"]),
                B_u=float(fb["B_u"]),
                H_x=float(fb["H_x"]),
                H_x_stl=hx_stl,
                failure_signature=o.get("failure_signature"),
                n_sel=0,
            ))
        else:
            state.invalid_count += 1
            mom_reason = "invalid"

        rec = _history_record(
            iter_idx=it,
            summary=summary,
            u=child_u,
            sel_diag=sel_diag,
            mut_meta=mut_meta,
            mom_pushed=mom_pushed,
            mom_reason=mom_reason,
            is_shared_init=False,
        )
        state.history.append(rec)
        state.save(ckpt_path, rng)

        n_fail = sum(1 for h in state.history if h["verdict"] == "FAILURE")
        op_tag = mut_meta["op"][:3] if mut_meta else "rnd"
        cmd_s = f"{rec['cmd_rel_0_s']:+.3f}" if rec["cmd_rel_0_s"] is not None else "  nan"
        print(
            f"[{stack:13s} s{slot['slot']}] {arm:15s} s{seed % 10} t={it:02d}/{budget} ({op_tag}) | "
            f"{verdict:7s} rC={o['rho_C']:+.2f} rN={o['rho_N']:+.2f} Bu={fb['B_u']:.3f} Hx={fb['H_x']:.2f} "
            f"c0={cmd_s} sig={str(o.get('failure_signature')):9s} | F={n_fail:2d} inv={state.invalid_count} "
            f"q={len(state.momentum_queue):2d} ({rec['wall_s']:.0f}s)",
            flush=True,
        )

    tmp_dir = camp_dir / "_tmp"
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir, ignore_errors=True)

    wall_min = (time.monotonic() - t_camp0) / 60.0
    n_fail = sum(1 for h in state.history if h["verdict"] == "FAILURE")
    sigs = sorted({h["failure_signature"] for h in state.history if h["failure_signature"]})
    ttff = next((h["iter"] for h in state.history if h["verdict"] == "FAILURE"), None)
    out = {
        "stack": stack,
        "arm": arm,
        "seed": seed,
        "budget": budget,
        "n_failure": n_fail,
        "n_invalid": state.invalid_count,
        "ttff": ttff,
        "div_sig": len(sigs),
        "signatures": sigs,
        "wall_min": round(wall_min, 2),
        "checkpoint": str(ckpt_path),
    }
    (camp_dir / "campaign_result.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(
        f"=== DONE [{stack}] {arm:15s} s{seed} | FAIL={n_fail:2d} TTFF={str(ttff):4s} "
        f"DivSig={len(sigs)} INV={state.invalid_count} | {wall_min:.1f} min ===",
        flush=True,
    )
    return out


def _run_slot_worker(
    stack: str,
    slot: dict[str, Any],
    assigned_jobs: list[tuple[str, int]],
    budget: int,
    shared_init_records: list[dict[str, Any]],
) -> list[dict[str, Any]]:
    out: list[dict[str, Any]] = []
    for arm, seed in assigned_jobs:
        out.append(_run_one_campaign(stack, arm, seed, budget, shared_init_records, slot))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stack", required=True, choices=["mc_nn_control", "mc_raptor"])
    ap.add_argument("--workers", type=int, default=0, help="0=auto (4 for MCNN, 3 for RAPTOR)")
    ap.add_argument("--budget", type=int, default=0, help="0=auto (24 for MCNN, 30 for RAPTOR)")
    ap.add_argument("--arms", nargs="+", default=list(PAPER_ARMS))
    ap.add_argument("--seeds", nargs="+", type=int, default=list(PAPER_SEEDS))
    args = ap.parse_args()

    stack = args.stack
    n_workers = args.workers if args.workers > 0 else (4 if stack == "mc_nn_control" else 3)
    budget = args.budget if args.budget > 0 else (24 if stack == "mc_nn_control" else 30)
    slots = _worker_slots(stack, n_workers)

    t0 = time.monotonic()
    print(
        f"=== PAPER CAMPAIGN START: stack={stack} workers={n_workers} budget={budget} "
        f"arms={args.arms} seeds={args.seeds} ===",
        flush=True,
    )

    # Phase A: Run (or reuse) 3 shared mild PASS cold-start seeds
    init_defs = cold_start_genomes()
    init_tasks = [
        (stack, idx, cid, desc, u.tolist(), slots[idx % len(slots)])
        for idx, (cid, desc, u) in enumerate(init_defs)
    ]
    with ProcessPoolExecutor(max_workers=min(len(init_tasks), n_workers)) as ex:
        shared_init_records = list(ex.map(_run_shared_init_one, init_tasks))

    for r in shared_init_records:
        o = r["oracle"]
        if o["verdict"] != "PASS":
            raise RuntimeError(f"Shared cold-start seed {r['pair_id']} is NOT PASS: {o}")
    init_tmp = PAPER_ROOT / stack / "shared_init" / "_tmp"
    if init_tmp.exists():
        shutil.rmtree(init_tmp, ignore_errors=True)

    # Phase B: Greedy LPT partitioning across permanent 1-to-1 worker slots
    weighted_jobs: list[tuple[int, str, int]] = []
    for arm in args.arms:
        w = budget if arm == "Random-Uniform" else max(1, budget - 3)
        for seed in args.seeds:
            weighted_jobs.append((w, arm, seed))
    weighted_jobs.sort(key=lambda x: (-x[0], x[1], x[2]))

    slot_buckets: list[list[tuple[str, int]]] = [[] for _ in range(n_workers)]
    slot_loads = [0] * n_workers
    for w, arm, seed in weighted_jobs:
        k_min = int(np.argmin(slot_loads))
        slot_buckets[k_min].append((arm, seed))
        slot_loads[k_min] += w

    for k, b in enumerate(slot_buckets):
        print(f"[PLAN {stack}] slot={k} (active_pairs={slot_loads[k]}) -> {[(a, s % 10) for a, s in b]}", flush=True)

    results: list[dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = [
            ex.submit(_run_slot_worker, stack, slots[k], slot_buckets[k], budget, shared_init_records)
            for k in range(n_workers)
            if slot_buckets[k]
        ]
        for fut in as_completed(futs):
            results.extend(fut.result())

    results.sort(key=lambda r: (PAPER_ARMS.index(r["arm"]) if r["arm"] in PAPER_ARMS else 99, r["seed"]))
    total_min = (time.monotonic() - t0) / 60.0
    summary_path = PAPER_ROOT / stack / "paper_stack_summary.json"
    summary_path.write_text(json.dumps({
        "stack": stack,
        "budget": budget,
        "workers": n_workers,
        "total_wall_min": round(total_min, 2),
        "shared_init": [
            {
                "pair_id": r["pair_id"],
                "verdict": r["oracle"]["verdict"],
                "rho_C": r["oracle"]["rho_C"],
                "rho_N": r["oracle"]["rho_N"],
                "B_u": r["feedback"]["B_u"],
                "H_x": r["feedback"]["H_x"],
                "H_x_stl": r["feedback"].get("H_x_stl"),
            }
            for r in shared_init_records
        ],
        "campaigns": results,
    }, indent=2), encoding="utf-8")
    print(f"=== PAPER CAMPAIGN COMPLETE [{stack}] in {total_min:.1f} min -> {summary_path} ===", flush=True)


if __name__ == "__main__":
    main()
