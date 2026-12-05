#!/usr/bin/env python3
"""
S-TaLiRo Style Simulated Annealing Baseline (`SA-TaLiRo`) for PX4 `mc_nn_control` & `mc_raptor`.

Strictly aligned with the locked Phase 2 environment & cross-platform held-out evaluation protocol:
  - Same 21-D normalized genome -> 4D legal physical space (`genome_to_scenario`).
  - Same 5 paired seeds (`202612051..202612055`) and exact budgets (`mc_nn_control`: N=24, `mc_raptor`: N=30).
  - Same zero-drift `26.5 s + UXRCE_DDS_SYNCT=0` runner and matched-prefix 6-DoF twin validity filter
    (`INVALID` candidates are discarded and cannot replace the SA chain state).
  - Single-run STL robustness objective: minimizes rho_6DoF(tau_N) via Metropolis-Hastings Simulated Annealing
    (no twin H_x, no e_late, no 16-cell coverage map, no LHS4 warm start, no block momentum).
  - Geometric cooling over budget t=1..N:
      sigma(t) = 0.25 * (0.07 / 0.25)^((t-1)/(N-1))
      T(t)     = 0.30 * (0.02 / 0.30)^((t-1)/(N-1))
  - Runs full budget N (no early stop on first failure) with per-iteration resumable checkpointing
    and immediate _tmp / rootfs / .ulg cleanup.
"""

from __future__ import annotations

import argparse
import json
import math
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
    GENOME_DIM,
    PHASE2_SEEDS,
    genome_to_scenario,
    wrap_and_clip_genome,
)
from run_phase2_qd import (
    _eval_pair_on_slot,
    _history_record,
    _worker_slots,
)

SA_ARM_NAME = "SA-TaLiRo"
SA_ARM_SLUG = "sa_taliro"
SA_SIGMA_INIT = 0.25
SA_SIGMA_MIN = 0.07
SA_TEMP_INIT = 0.30
SA_TEMP_MIN = 0.02


def sa_schedule(iter_idx: int, budget: int) -> tuple[float, float]:
    """Geometric cooling schedule for proposal scale sigma(t) and temperature T(t)."""
    prog = float(iter_idx - 1) / float(max(1, budget - 1))
    prog = min(1.0, max(0.0, prog))
    sigma = SA_SIGMA_INIT * ((SA_SIGMA_MIN / SA_SIGMA_INIT) ** prog)
    temp = SA_TEMP_INIT * ((SA_TEMP_MIN / SA_TEMP_INIT) ** prog)
    return float(sigma), float(temp)


def sa_propose(
    cur_u: np.ndarray | None,
    sigma: float,
    rng: np.random.Generator,
) -> tuple[np.ndarray, dict[str, Any]]:
    """Propose next point in [0,1]^21: uniform if no valid state yet, else isotropic Gaussian perturbation."""
    if cur_u is None:
        u = wrap_and_clip_genome(rng.uniform(0.0, 1.0, size=GENOME_DIM))
        return u, {"op": "sa_init_uniform", "sigma": round(sigma, 5)}
    noise = rng.normal(0.0, sigma, size=GENOME_DIM)
    u = wrap_and_clip_genome(cur_u + noise)
    return u, {"op": "sa_gaussian", "sigma": round(sigma, 5)}


def sa_metropolis_accept(
    cur_rho: float | None,
    cand_rho: float,
    cand_verdict: str,
    temp: float,
    rng: np.random.Generator,
) -> tuple[bool, float, str]:
    """
    Metropolis-Hastings acceptance minimizing single-run robustness rho_6DoF(tau_N).
    INVALID twin evaluations are always rejected/discarded.
    """
    if cand_verdict not in ("PASS", "FAILURE"):
        return False, 0.0, "discard_invalid"
    if cur_rho is None:
        return True, 1.0, "init_valid"
    delta = float(cand_rho) - float(cur_rho)
    if delta <= 0.0:
        return True, 1.0, "downhill"
    p_acc = float(math.exp(-delta / max(1e-9, float(temp))))
    u_draw = float(rng.random())
    if u_draw < p_acc:
        return True, p_acc, "uphill_accept"
    return False, p_acc, "uphill_reject"


def _save_sa_checkpoint(
    path: Path,
    stack: str,
    seed: int,
    budget: int,
    sa_state: dict[str, Any],
    history: list[dict[str, Any]],
    invalid_count: int,
    rng: np.random.Generator,
) -> None:
    payload = {
        "stack": stack,
        "arm": SA_ARM_NAME,
        "seed": int(seed),
        "budget": int(budget),
        "invalid_count": int(invalid_count),
        "sa_state": sa_state,
        "history": history,
        "rng_state": rng.bit_generator.state,
    }
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    tmp.replace(path)


def _load_sa_checkpoint(path: Path) -> tuple[dict[str, Any], list[dict[str, Any]], int, np.random.Generator]:
    d = json.loads(path.read_text(encoding="utf-8"))
    rng = np.random.default_rng(int(d["seed"]))
    rng.bit_generator.state = d["rng_state"]
    return d["sa_state"], list(d["history"]), int(d["invalid_count"]), rng


def _run_one_sa_campaign(
    stack: str,
    seed: int,
    budget: int,
    slot: dict[str, Any],
) -> dict[str, Any]:
    t_camp0 = time.monotonic()
    camp_dir = PHASE2_QD_ROOT / stack / "campaigns" / f"{SA_ARM_SLUG}_s{seed}"
    ckpt_path = camp_dir / "checkpoint.json"
    camp_dir.mkdir(parents=True, exist_ok=True)

    if ckpt_path.exists():
        sa_state, history, invalid_count, rng = _load_sa_checkpoint(ckpt_path)
        print(
            f"[RESUME {stack:13s} | s{slot['slot']}] {SA_ARM_NAME:14s} s{seed} at iter={len(history)}/{budget}",
            flush=True,
        )
    else:
        sa_state = {
            "cur_u": None,
            "cur_rho": None,
            "cur_pair_id": None,
            "cur_iter": None,
            "accept_count": 0,
            "reject_count": 0,
        }
        history = []
        invalid_count = 0
        rng = np.random.default_rng(seed)
        _save_sa_checkpoint(ckpt_path, stack, seed, budget, sa_state, history, invalid_count, rng)

    start_iter = len(history) + 1
    for it in range(start_iter, budget + 1):
        pair_id = f"{SA_ARM_SLUG}_s{seed}_t{it:02d}"
        sim_seed = int((seed * 100 + it) % 2_000_000_000)

        sigma, temp = sa_schedule(it, budget)
        cur_u = np.asarray(sa_state["cur_u"], dtype=np.float64) if sa_state["cur_u"] is not None else None
        cur_rho = float(sa_state["cur_rho"]) if sa_state["cur_rho"] is not None else None

        cand_u, mut_meta = sa_propose(cur_u, sigma, rng)
        mut_meta["temp"] = round(temp, 5)
        sc = genome_to_scenario(stack, cand_u, pair_id=pair_id, sim_seed=sim_seed, stratum=f"{SA_ARM_NAME}_s{seed}")
        if sa_state["cur_pair_id"] is not None:
            sc["parent_pair_id"] = sa_state["cur_pair_id"]
            sc["perturbation_desc"] = mut_meta["op"]

        summary = _eval_pair_on_slot(stack, sc, camp_dir, slot)
        o = summary["oracle"]
        fb = summary["feedback"]
        nc = summary["non_contraction"]
        ic = summary["interface_cell"]
        verdict = str(o["verdict"])
        cand_rho = float(o["rho_N"])

        accepted, p_acc, acc_reason = sa_metropolis_accept(cur_rho, cand_rho, verdict, temp, rng)
        if verdict not in ("PASS", "FAILURE"):
            invalid_count += 1
            sa_state["reject_count"] += 1
        elif accepted:
            sa_state["cur_u"] = [round(float(x), 6) for x in cand_u]
            sa_state["cur_rho"] = cand_rho
            sa_state["cur_pair_id"] = pair_id
            sa_state["cur_iter"] = int(it)
            sa_state["accept_count"] += 1
        else:
            sa_state["reject_count"] += 1

        sel_diag = {
            "parent_pair_id": sc.get("parent_pair_id"),
            "parent_rho_N": cur_rho,
            "sigma": round(sigma, 5),
            "temp": round(temp, 5),
            "accepted": bool(accepted),
            "p_accept": round(p_acc, 5),
            "accept_reason": acc_reason,
            "cur_rho_after": sa_state["cur_rho"],
        }

        rec = _history_record(
            iter_idx=it,
            summary=summary,
            u=cand_u,
            sel_diag=sel_diag,
            mut_meta=mut_meta,
            mom_pushed=False,
            mom_reason="none",
            is_shared_lhs=False,
        )
        history.append(rec)
        _save_sa_checkpoint(ckpt_path, stack, seed, budget, sa_state, history, invalid_count, rng)

        n_fail = sum(1 for h in history if h["verdict"] == "FAILURE")
        n_cells = len({h["cell_id"] for h in history if h["verdict"] in ("PASS", "FAILURE")})
        cmd_s = f"{rec['cmd_rel_0_s']:+.3f}" if rec["cmd_rel_0_s"] is not None else "  nan"
        acc_tag = "ACC" if accepted else "REJ"
        print(
            f"[{stack:13s} s{slot['slot']}] {SA_ARM_NAME:14s} s{seed % 10} t={it:02d}/{budget} "
            f"(s={sigma:.2f} T={temp:.2f} {acc_tag}:{acc_reason[:4]}) | "
            f"{verdict:7s} rC={o['rho_C']:+.2f} rN={o['rho_N']:+.2f} Hx={fb['H_x']:.2f} eL={nc['e_late']:.2f} "
            f"cell={ic['cell_label']}({n_cells:2d}/16) c0={cmd_s} sig={str(o.get('failure_signature')):9s} | "
            f"F={n_fail:2d} inv={invalid_count} ({rec['wall_s']:.0f}s)",
            flush=True,
        )

    tmp_dir = camp_dir / "_tmp"
    if tmp_dir.exists():
        shutil.rmtree(tmp_dir, ignore_errors=True)

    wall_min = (time.monotonic() - t_camp0) / 60.0
    n_fail = sum(1 for h in history if h["verdict"] == "FAILURE")
    sigs = sorted({h["failure_signature"] for h in history if h["failure_signature"]})
    ttff = next((h["iter"] for h in history if h["verdict"] == "FAILURE"), None)
    valid_h = [h for h in history if h["verdict"] in ("PASS", "FAILURE")]
    n_cells = len({h["cell_id"] for h in valid_h})
    n_fail_cells = len({h["cell_id"] for h in valid_h if h["verdict"] == "FAILURE"})
    out = {
        "stack": stack,
        "arm": SA_ARM_NAME,
        "seed": seed,
        "budget": budget,
        "n_failure": n_fail,
        "n_invalid": invalid_count,
        "ttff": ttff,
        "div_sig": len(sigs),
        "signatures": sigs,
        "cell_cov": n_cells,
        "fail_cells": n_fail_cells,
        "accept_count": sa_state["accept_count"],
        "reject_count": sa_state["reject_count"],
        "wall_min": round(wall_min, 2),
        "checkpoint": str(ckpt_path),
    }
    (camp_dir / "campaign_result.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print(
        f"=== DONE [{stack}] {SA_ARM_NAME:14s} s{seed} | FAIL={n_fail:2d} TTFF={str(ttff):4s} "
        f"DivSig={len(sigs)} Cells={n_cells:2d}/16 FailCells={n_fail_cells:2d} "
        f"ACC={sa_state['accept_count']}/{budget} INV={invalid_count} | {wall_min:.1f} min ===",
        flush=True,
    )
    return out


def _run_sa_slot_worker(
    stack: str,
    slot: dict[str, Any],
    assigned_seeds: list[int],
    budget: int,
) -> list[dict[str, Any]]:
    return [_run_one_sa_campaign(stack, seed, budget, slot) for seed in assigned_seeds]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stack", required=True, choices=["mc_nn_control", "mc_raptor"])
    ap.add_argument("--workers", type=int, default=0, help="0=auto (4 for MCNN, 3 for RAPTOR)")
    ap.add_argument("--budget", type=int, default=0, help="0=auto (24 for MCNN, 30 for RAPTOR)")
    ap.add_argument("--seeds", nargs="+", type=int, default=list(PHASE2_SEEDS))
    args = ap.parse_args()

    stack = args.stack
    n_workers = args.workers if args.workers > 0 else (4 if stack == "mc_nn_control" else 3)
    budget = args.budget if args.budget > 0 else (24 if stack == "mc_nn_control" else 30)
    slots = _worker_slots(stack, n_workers)

    t0 = time.monotonic()
    print(
        f"=== SA-TaLiRo BASELINE START: stack={stack} workers={n_workers} budget={budget} seeds={args.seeds} ===",
        flush=True,
    )

    slot_buckets: list[list[int]] = [[] for _ in range(n_workers)]
    for idx, seed in enumerate(args.seeds):
        slot_buckets[idx % n_workers].append(seed)
    for k, b in enumerate(slot_buckets):
        print(f"[PLAN {stack}] slot={k} (seeds={[s % 10 for s in b]})", flush=True)

    results: list[dict[str, Any]] = []
    with ProcessPoolExecutor(max_workers=n_workers) as ex:
        futs = [
            ex.submit(_run_sa_slot_worker, stack, slots[k], slot_buckets[k], budget)
            for k in range(n_workers)
            if slot_buckets[k]
        ]
        for fut in as_completed(futs):
            results.extend(fut.result())

    results.sort(key=lambda r: r["seed"])
    total_min = (time.monotonic() - t0) / 60.0
    summary_path = PHASE2_QD_ROOT / stack / "sa_taliro_summary.json"
    summary_path.write_text(json.dumps({
        "stack": stack,
        "arm": SA_ARM_NAME,
        "budget": budget,
        "workers": n_workers,
        "total_wall_min": round(total_min, 2),
        "sa_params": {
            "sigma_init": SA_SIGMA_INIT,
            "sigma_min": SA_SIGMA_MIN,
            "temp_init": SA_TEMP_INIT,
            "temp_min": SA_TEMP_MIN,
            "objective": "min rho_6DoF(tau_N) with INVALID discarded",
        },
        "campaigns": results,
    }, indent=2), encoding="utf-8")
    print(f"=== SA-TaLiRo BASELINE COMPLETE [{stack}] in {total_min:.1f} min -> {summary_path} ===", flush=True)


if __name__ == "__main__":
    main()
