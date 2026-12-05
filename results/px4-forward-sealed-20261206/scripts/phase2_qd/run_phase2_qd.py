#!/usr/bin/env python3
"""
Phase 2 Parallel Closed-Loop QD + Non-Contraction Runner for PX4 `mc_nn_control` & `mc_raptor`.

Matrix per stack:
  - 4 guided arms: SingleObj_Hx, SingleObj_HxNC, ICov2_Hx, ICov2_HxNC
    (Random-Uniform is reused directly from px4_paper/ with identical 5 paired seeds & 26.5s+SYNCT=0!)
  - 5 paired random seeds: 202612051..202612055
  - Budgets: mc_nn_control N=24 (4 workers); mc_raptor N=30 (3 workers)
  - Shared paired LHS4 cold start (t=1..4) evaluated ONCE per (stack, seed) so all 4 guided arms
    start from 100% bit-identical evaluated LHS4 corpora per seed, saving 120 redundant SITL pairs!
  - Permanent 1-to-1 worker-to-slot binding, full JSON checkpoint resumability, immediate _tmp purge (< 350 MiB).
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

from common_env import PHASE2_QD_ROOT
from fuzzer_core import (
    LHS_COUNT,
    PHASE2_GUIDED_ARMS,
    PHASE2_SEEDS,
    CampaignState,
    CorpusEntry,
    generate_lhs4_genomes,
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
    k_sw = int(scenario.get("k_switches", 1))
    return {
        "stack": stack,
        "pair_id": scenario["pair_id"],
        "stratum": scenario.get("stratum", "phase2_qd"),
        "scenario": scenario,
        "runner_exception_invalid": err_msg,
        "classic": {"dominant_modality": "hard", "rho_6dof": -1.0},
        "handover": {"dominant_modality": "hard", "rho_6dof": -1.0},
        "feedback": {"B_u": 0.0, "H_x": 0.0, "H_x_stl": 0.0, "mod_sum_deg": 0.0, "passive": {}},
        "non_contraction": {
            "e_early": 0.0, "e_late": 0.0, "nc_tail": 0.0,
            "nc_ratio": 0.0, "nc_pos_growth": 0.0, "e_reentry": None, "hard_fail_padded": False,
        },
        "interface_cell": {
            "cell_id": 0, "cell_label": f"V0D0A0K{k_sw}",
            "v_bin": 0, "dyn_bin": 0, "asym_bin": 0, "k_bin": 1 if k_sw == 2 else 0,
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


def _run_lhs_slot_worker(
    stack: str,
    slot: dict[str, Any],
    items: list[tuple[int, int, list[float]]],
) -> list[tuple[int, int, dict[str, Any]]]:
    init_dir = PHASE2_QD_ROOT / stack / "shared_lhs4"
    out = []
    for seed, t_idx, u_list in items:
        pair_id = f"lhs4_s{seed}_t{t_idx:02d}"
        sim_seed = int((seed * 100 + t_idx) % 2_000_000_000)
        u = np.asarray(u_list, dtype=np.float64)
        sc = genome_to_scenario(stack, u, pair_id=pair_id, sim_seed=sim_seed, stratum=f"lhs4_s{seed}")
        res = _eval_pair_on_slot(stack, sc, init_dir, slot)
        o = res["oracle"]
        fb = res["feedback"]
        nc = res["non_contraction"]
        ic = res["interface_cell"]
        cmd0 = res.get("timing", {}).get("switch_cmd_rel_s", [0.0])[0]
        print(
            f"[LHS4 {stack:13s} s{slot['slot']}] s{seed % 10} t={t_idx:02d} | {o['verdict']:7s} "
            f"rC={o['rho_C']:+.2f} rN={o['rho_N']:+.2f} Hx={fb['H_x']:.2f} eL={nc['e_late']:.2f} "
            f"cell={ic['cell_label']} c0={cmd0:+.3f}s | ({res.get('wall_s_classic',0)+res.get('wall_s_handover',0):.0f}s)",
            flush=True,
        )
        out.append((seed, t_idx, res))
    return out


def _history_record(
    iter_idx: int,
    summary: dict[str, Any],
    u: np.ndarray,
    sel_diag: dict[str, Any] | None,
    mut_meta: dict[str, Any] | None,
    mom_pushed: bool,
    mom_reason: str,
    is_shared_lhs: bool = False,
) -> dict[str, Any]:
    o = summary["oracle"]
    fb = summary["feedback"]
    nc = summary["non_contraction"]
    ic = summary["interface_cell"]
    sc = summary["scenario"]
    t_info = summary.get("timing", {})
    pa = summary.get("prefix_audit", {})
    cmd_rel = t_info.get("switch_cmd_rel_s", [])
    return {
        "iter": int(iter_idx),
        "pair_id": summary["pair_id"],
        "is_shared_lhs": bool(is_shared_lhs),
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
        "B_u": float(fb.get("B_u", 0.0)),
        "H_x": float(fb["H_x"]),
        "e_early": float(nc["e_early"]),
        "e_late": float(nc["e_late"]),
        "nc_ratio": float(nc["nc_ratio"]),
        "nc_pos_growth": float(nc["nc_pos_growth"]),
        "e_reentry": nc.get("e_reentry"),
        "cell_id": int(ic["cell_id"]),
        "cell_label": str(ic["cell_label"]),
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
    lhs_records_for_seed: list[dict[str, Any]],
    slot: dict[str, Any],
) -> dict[str, Any]:
    t_camp0 = time.monotonic()
    slug = _arm_slug(arm)
    camp_dir = PHASE2_QD_ROOT / stack / "campaigns" / f"{slug}_s{seed}"
    ckpt_path = camp_dir / "checkpoint.json"
    camp_dir.mkdir(parents=True, exist_ok=True)

    if ckpt_path.exists():
        state, rng = CampaignState.load(ckpt_path)
        print(
            f"[RESUME {stack:13s} | s{slot['slot']}] {arm:14s} s{seed} at iter={len(state.history)}/{budget}",
            flush=True,
        )
    else:
        state = CampaignState(stack=stack, arm=arm, seed=seed, budget=budget)
        rng = np.random.default_rng(seed)

        for i_lhs, lhs_sum in enumerate(lhs_records_for_seed, start=1):
            u_lhs = np.asarray(lhs_sum["scenario"]["genome"], dtype=np.float64)
            o = lhs_sum["oracle"]
            fb = lhs_sum["feedback"]
            nc = lhs_sum["non_contraction"]
            ic = lhs_sum["interface_cell"]
            if o["verdict"] in ("PASS", "FAILURE"):
                state.corpus.append(CorpusEntry(
                    iter_idx=i_lhs,
                    pair_id=lhs_sum["pair_id"],
                    genome=u_lhs,
                    verdict=o["verdict"],
                    rho_C=float(o["rho_C"]),
                    rho_N=float(o["rho_N"]),
                    H_x=float(fb["H_x"]),
                    e_late=float(nc["e_late"]),
                    k_switches=int(lhs_sum["scenario"]["k_switches"]),
                    cell_id=int(ic["cell_id"]),
                    cell_label=str(ic["cell_label"]),
                    failure_signature=o.get("failure_signature"),
                    n_sel=0,
                ))
            else:
                state.invalid_count += 1
            state.history.append(_history_record(
                iter_idx=i_lhs,
                summary=lhs_sum,
                u=u_lhs,
                sel_diag=None,
                mut_meta={"op": "lhs4_cold_start"},
                mom_pushed=False,
                mom_reason="init",
                is_shared_lhs=True,
            ))
        state.save(ckpt_path, rng)

    start_iter = len(state.history) + 1
    for it in range(start_iter, budget + 1):
        pair_id = f"{slug}_s{seed}_t{it:02d}"
        sim_seed = int((seed * 100 + it) % 2_000_000_000)

        if not state.corpus:
            # Extremely unlikely fallback if all 4 LHS4 points were INVALID: draw uniform sample
            sel_diag = None
            parent_entry = None
            child_u = rng.uniform(0.0, 1.0, size=21)
            mut_meta = {"op": "fallback_uniform"}
        else:
            parent_idx, sel_diag = select_parent(state.corpus, arm=arm, cell_sel_counts=state.cell_sel_counts, rng=rng)
            parent_entry = state.corpus[parent_idx]
            parent_entry.n_sel += 1
            state.cell_sel_counts[parent_entry.cell_id] = state.cell_sel_counts.get(parent_entry.cell_id, 0) + 1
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
        nc = summary["non_contraction"]
        ic = summary["interface_cell"]
        verdict = str(o["verdict"])

        mom_pushed = False
        mom_reason = "none"
        if verdict in ("PASS", "FAILURE"):
            if parent_entry is not None:
                mom_pushed, mom_reason = should_push_momentum(
                    arm=arm,
                    parent=parent_entry,
                    child_hx=float(fb["H_x"]),
                    child_e_late=float(nc["e_late"]),
                    child_rho_n=float(o["rho_N"]),
                    child_verdict=verdict,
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
                H_x=float(fb["H_x"]),
                e_late=float(nc["e_late"]),
                k_switches=int(sc["k_switches"]),
                cell_id=int(ic["cell_id"]),
                cell_label=str(ic["cell_label"]),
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
            is_shared_lhs=False,
        )
        state.history.append(rec)
        state.save(ckpt_path, rng)

        n_fail = sum(1 for h in state.history if h["verdict"] == "FAILURE")
        n_cells = len({e.cell_id for e in state.corpus})
        op_tag = mut_meta["op"][:3]
        cmd_s = f"{rec['cmd_rel_0_s']:+.3f}" if rec["cmd_rel_0_s"] is not None else "  nan"
        print(
            f"[{stack:13s} s{slot['slot']}] {arm:14s} s{seed % 10} t={it:02d}/{budget} ({op_tag}) | "
            f"{verdict:7s} rC={o['rho_C']:+.2f} rN={o['rho_N']:+.2f} Hx={fb['H_x']:.2f} eL={nc['e_late']:.2f} "
            f"cell={ic['cell_label']}({n_cells:2d}/16) c0={cmd_s} sig={str(o.get('failure_signature')):9s} | "
            f"F={n_fail:2d} inv={state.invalid_count} q={len(state.momentum_queue):2d} ({rec['wall_s']:.0f}s)",
            flush=True,
        )

    tmp_dir = camp_dir / "_tmp"
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir, ignore_errors=True)

    wall_min = (time.monotonic() - t_camp0) / 60.0
    n_fail = sum(1 for h in state.history if h["verdict"] == "FAILURE")
    sigs = sorted({h["failure_signature"] for h in state.history if h["failure_signature"]})
    ttff = next((h["iter"] for h in state.history if h["verdict"] == "FAILURE"), None)
    n_cells = len({e.cell_id for e in state.corpus})
    n_fail_cells = len({e.cell_id for e in state.corpus if e.verdict == "FAILURE"})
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
        "cell_cov": n_cells,
        "fail_cells": n_fail_cells,
        "wall_min": round(wall_min, 2),
        "checkpoint": str(ckpt_path),
    }
    (camp_dir / "campaign_result.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(
        f"=== DONE [{stack}] {arm:14s} s{seed} | FAIL={n_fail:2d} TTFF={str(ttff):4s} "
        f"DivSig={len(sigs)} Cells={n_cells:2d}/16 FailCells={n_fail_cells:2d} INV={state.invalid_count} | {wall_min:.1f} min ===",
        flush=True,
    )
    return out


def _run_slot_worker(
    stack: str,
    slot: dict[str, Any],
    assigned_jobs: list[tuple[str, int]],
    budget: int,
    lhs_by_seed: dict[int, list[dict[str, Any]]],
) -> list[dict[str, Any]]:
    return [
        _run_one_campaign(stack, arm, seed, budget, lhs_by_seed[seed], slot)
        for arm, seed in assigned_jobs
    ]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stack", required=True, choices=["mc_nn_control", "mc_raptor"])
    ap.add_argument("--workers", type=int, default=0, help="0=auto (4 for MCNN, 3 for RAPTOR)")
    ap.add_argument("--budget", type=int, default=0, help="0=auto (24 for MCNN, 30 for RAPTOR)")
    ap.add_argument("--arms", nargs="+", default=list(PHASE2_GUIDED_ARMS))
    ap.add_argument("--seeds", nargs="+", type=int, default=list(PHASE2_SEEDS))
    args = ap.parse_args()

    stack = args.stack
    n_workers = args.workers if args.workers > 0 else (4 if stack == "mc_nn_control" else 3)
    budget = args.budget if args.budget > 0 else (24 if stack == "mc_nn_control" else 30)
    slots = _worker_slots(stack, n_workers)

    t0 = time.monotonic()
    print(
        f"=== PHASE 2 QD+NC START: stack={stack} workers={n_workers} budget={budget} "
        f"arms={args.arms} seeds={args.seeds} ===",
        flush=True,
    )

    # Phase A: Evaluate (or reuse) shared paired LHS4 cold-start sets (5 seeds x 4 = 20 pairs)
    lhs_items: list[tuple[int, int, list[float]]] = []
    for seed in args.seeds:
        gs = generate_lhs4_genomes(seed)
        for t_idx, u in enumerate(gs, start=1):
            lhs_items.append((seed, t_idx, u.tolist()))
    lhs_buckets: list[list[tuple[int, int, list[float]]]] = [[] for _ in range(n_workers)]
    for i, item in enumerate(lhs_items):
        lhs_buckets[i % n_workers].append(item)

    lhs_results: list[tuple[int, int, dict[str, Any]]] = []
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = [
            ex.submit(_run_lhs_slot_worker, stack, slots[k], lhs_buckets[k])
            for k in range(n_workers)
            if lhs_buckets[k]
        ]
        for fut in as_completed(futs):
            lhs_results.extend(fut.result())

    lhs_by_seed: dict[int, list[dict[str, Any]]] = {s: [] for s in args.seeds}
    for seed, t_idx, rec in sorted(lhs_results, key=lambda x: (x[0], x[1])):
        lhs_by_seed[seed].append(rec)
    lhs_tmp = PHASE2_QD_ROOT / stack / "shared_lhs4" / "_tmp"
    if lhs_tmp.exists():
        shutil.rmtree(lhs_tmp, ignore_errors=True)

    # Phase B: Partition 20 guided campaigns evenly across permanent isolated worker slots
    all_jobs = [(arm, seed) for arm in args.arms for seed in args.seeds]
    slot_buckets: list[list[tuple[str, int]]] = [[] for _ in range(n_workers)]
    for idx, job in enumerate(all_jobs):
        slot_buckets[idx % n_workers].append(job)
    for k, b in enumerate(slot_buckets):
        print(f"[PLAN {stack}] slot={k} (campaigns={len(b)}) -> {[(a, s % 10) for a, s in b]}", flush=True)

    results: list[dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = [
            ex.submit(_run_slot_worker, stack, slots[k], slot_buckets[k], budget, lhs_by_seed)
            for k in range(n_workers)
            if slot_buckets[k]
        ]
        for fut in as_completed(futs):
            results.extend(fut.result())

    results.sort(key=lambda r: (PHASE2_GUIDED_ARMS.index(r["arm"]) if r["arm"] in PHASE2_GUIDED_ARMS else 99, r["seed"]))
    total_min = (time.monotonic() - t0) / 60.0
    summary_path = PHASE2_QD_ROOT / stack / "phase2_stack_summary.json"
    summary_path.write_text(json.dumps({
        "stack": stack,
        "budget": budget,
        "workers": n_workers,
        "total_wall_min": round(total_min, 2),
        "lhs4_count_per_seed": LHS_COUNT,
        "campaigns": results,
    }, indent=2), encoding="utf-8")
    print(f"=== PHASE 2 QD+NC COMPLETE [{stack}] in {total_min:.1f} min -> {summary_path} ===", flush=True)


if __name__ == "__main__":
    main()
