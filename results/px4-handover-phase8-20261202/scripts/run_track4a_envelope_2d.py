#!/usr/bin/env python3
"""
Phase 8 (Track 4A): PX4 `mc_nn_control` 6 x 6 = 36-Cell 2D Physical Safety Redline Envelope
(`obs` vs `cf_probe` bumpless_steady vs `classic_keep` = 108 SITL, zero recompile).

Fixed representative base maneuver:
  `gentle_turn`, speed=1.5 m/s, turn_radius=5.0 m, t_accel=2.0 s, t_turn_start=2.2 s,
  t_brake=5.5 s, t_decel=2.0 s, tau_sw=3.5 s, stale_distance=0.0, wind_angle_deg=0.0 (crosswind).
Grid:
  payload_mass_kg in {0.00, 0.12, 0.24, 0.36, 0.48, 0.60}
  wind_speed_m_s  in {0.0,  1.0,  2.0,  3.0,  4.0,  5.0}

Strictly isolated under `phase8_px4_polish/track4_mcnn_envelope_and_patch/envelope_2d/`.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import time
from pathlib import Path
from typing import Any

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
OUT_ROOT = P8_DIR / "track4_mcnn_envelope_and_patch" / "envelope_2d"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from oracle_metrics import CLASSIC_RHO_VALID_THR, evaluate_mcnn_physical_safety
from phase1_mcnn_fuzz import _prune_heavy_files, genome_to_spec
from run_mcnn_v3 import IsolatedMcnnRunner

PAYLOAD_GRID = (0.00, 0.12, 0.24, 0.36, 0.48, 0.60)
WIND_GRID = (0.0, 1.0, 2.0, 3.0, 4.0, 5.0)
WIND_ANGLE_DEG = 0.0  # pure lateral crosswind relative to +90 deg NED (East) heading


def _atomic_write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def make_cell_genome(payload_kg: float, wind_ms: float) -> dict[str, Any]:
    return {
        "family": "gentle_turn",
        "speed_m_s": 1.5,
        "t_accel_s": 2.0,
        "t_brake_s": 5.5,
        "t_decel_s": 2.0,
        "tau_sw_s": 3.5,
        "turn_radius_m": 5.0,
        "t_turn_start_s": 2.2,
        "stale_distance_m": 0.0,
        "transit_speed_m_s": 0.6,
        "moving_reentry": False,
        "neural1_dur_s": 1.2,
        "classic_gap_s": 1.0,
        "wind_speed_m_s": float(wind_ms),
        "wind_angle_deg": float(WIND_ANGLE_DEG),
        "payload_mass_kg": float(payload_kg),
        "payload_offset_x": 0.0,
        "payload_offset_y": 0.0,
    }


def _run_one_arm(spec: dict[str, Any], sdir: Path, instance: int, cpu_set: str | None) -> dict[str, Any]:
    is_cls = spec["arm"] == "classic_keep"
    last_err = None
    for attempt in range(1, 4):
        if sdir.exists():
            shutil.rmtree(sdir)
        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
        t0 = time.monotonic()
        try:
            runner = IsolatedMcnnRunner(spec, sdir, px4_instance=instance, cpu_set=cpu_set)
            runner.run()
            wall_s = time.monotonic() - t0
            phys = evaluate_mcnn_physical_safety(sdir, is_classic=is_cls)
            if phys.get("status") == "OK":
                _prune_heavy_files(sdir)
                return {
                    "status": "OK",
                    "attempts": attempt,
                    "wall_s": round(wall_s, 2),
                    "max_tilt_deg": round(float(phys["max_tilt_deg"]), 2),
                    "max_alt_loss_m": round(float(phys["max_alt_loss_m"]), 4),
                    "min_h_m": round(float(phys["min_h_m"]), 3),
                    "rho_safe": round(float(phys["rho_safe"]), 4),
                    "safe": bool(phys["safe"]),
                    "verdict": "SAFE" if phys["safe"] else "FAIL",
                    "failure_reasons": phys.get("failure_reasons", []),
                }
            last_err = f"attempt {attempt}: eval {phys.get('status')}"
        except Exception as exc:
            last_err = f"attempt {attempt}: {exc!r}"
        time.sleep(1.0)
    return {"status": "ERROR", "error": last_err, "verdict": "ERROR", "safe": False}


def run_cell(pi: int, wi: int, instance: int, cpu_set: str | None) -> dict[str, Any]:
    pm = PAYLOAD_GRID[pi]
    ws = WIND_GRID[wi]
    cid = f"p{pi}_w{wi}_m{pm:.2f}_v{ws:.1f}".replace(".", "p")
    cdir = OUT_ROOT / cid
    res_path = cdir / "cell_result.json"
    if res_path.exists():
        old = json.loads(res_path.read_text(encoding="utf-8"))
        if all(old.get(k, {}).get("status") == "OK" for k in ("obs", "cf_probe", "classic_keep")):
            print(f"[T4A-ENV] Skipping completed {cid}", flush=True)
            return old

    genome = make_cell_genome(pm, ws)
    sp_obs = genome_to_spec(genome, f"{cid}_obs", arm="mcnn_takeover", group="P8_T4A")
    sp_obs["px4_variant"] = "obs"

    sp_cf = genome_to_spec(genome, f"{cid}_cf", arm="mcnn_takeover", group="P8_T4A")
    sp_cf["px4_variant"] = "cf_probe"
    sp_cf["cf_trim_mode"] = "bumpless_steady"
    sp_cf["cf_trim_tau_s"] = 0.30
    sp_cf["cf_nom_hover_u"] = 0.5675

    sp_cls = genome_to_spec(genome, f"{cid}_cls", arm="classic_keep", group="P8_T4A")
    sp_cls["px4_variant"] = "obs"

    r_obs = _run_one_arm(sp_obs, cdir / "obs", instance, cpu_set)
    r_cf = _run_one_arm(sp_cf, cdir / "cf_probe", instance, cpu_set)
    r_cls = _run_one_arm(sp_cls, cdir / "classic_keep", instance, cpu_set)

    cls_valid = bool(r_cls.get("safe") and float(r_cls.get("rho_safe", -1.0)) >= CLASSIC_RHO_VALID_THR)
    cell = {
        "cell_id": cid,
        "payload_idx": pi,
        "wind_idx": wi,
        "payload_mass_kg": pm,
        "wind_speed_m_s": ws,
        "wind_angle_deg": WIND_ANGLE_DEG,
        "classic_valid": cls_valid,
        "obs": r_obs,
        "cf_probe": r_cf,
        "classic_keep": r_cls,
        "obs_verdict_differential": ("INVALID" if not cls_valid else ("SAFE" if r_obs.get("safe") else "SAFETY_FAILURE")),
        "cf_probe_verdict_differential": ("INVALID" if not cls_valid else ("SAFE" if r_cf.get("safe") else "SAFETY_FAILURE")),
    }
    _atomic_write_json(res_path, cell)
    print(
        f"  [T4A i{instance}] ({pi},{wi}) m={pm:.2f}kg w={ws:.1f}m/s | "
        f"cls={r_cls.get('verdict')}({r_cls.get('max_tilt_deg')}d,rho={r_cls.get('rho_safe')}) | "
        f"obs={cell['obs_verdict_differential']}({r_obs.get('max_tilt_deg')}d,{r_obs.get('max_alt_loss_m',0)*100:.1f}cm) | "
        f"cf={cell['cf_probe_verdict_differential']}({r_cf.get('max_tilt_deg')}d,{r_cf.get('max_alt_loss_m',0)*100:.1f}cm)",
        flush=True,
    )
    return cell


def aggregate_envelope() -> dict[str, Any]:
    cells = []
    for pi in range(len(PAYLOAD_GRID)):
        for wi in range(len(WIND_GRID)):
            pm, ws = PAYLOAD_GRID[pi], WIND_GRID[wi]
            cid = f"p{pi}_w{wi}_m{pm:.2f}_v{ws:.1f}".replace(".", "p")
            rp = OUT_ROOT / cid / "cell_result.json"
            if rp.exists():
                cells.append(json.loads(rp.read_text(encoding="utf-8")))

    n_tot = len(cells)
    n_cls_valid = sum(1 for c in cells if c["classic_valid"])
    obs_fail_valid = sum(1 for c in cells if c["classic_valid"] and not c["obs"]["safe"])
    cf_fail_valid = sum(1 for c in cells if c["classic_valid"] and not c["cf_probe"]["safe"])
    obs_fail_all = sum(1 for c in cells if not c["obs"]["safe"])
    cf_fail_all = sum(1 for c in cells if not c["cf_probe"]["safe"])

    obs_fail_pct_valid = round(100.0 * obs_fail_valid / max(1, n_cls_valid), 2)
    cf_fail_pct_valid = round(100.0 * cf_fail_valid / max(1, n_cls_valid), 2)
    reduction_factor = round(obs_fail_valid / cf_fail_valid, 2) if cf_fail_valid > 0 else None
    reduction_pct = round(100.0 * (obs_fail_valid - cf_fail_valid) / max(1, obs_fail_valid), 2) if obs_fail_valid > 0 else 0.0
    total_wall_s = round(
        sum(float(c[k].get("wall_s", 0.0)) for c in cells for k in ("obs", "cf_probe", "classic_keep")), 1
    )

    summary = {
        "platform": "mc_nn_control",
        "base_maneuver": make_cell_genome(0.0, 0.0),
        "payload_grid_kg": list(PAYLOAD_GRID),
        "wind_grid_m_s": list(WIND_GRID),
        "wind_angle_deg": WIND_ANGLE_DEG,
        "total_grid_cells": len(PAYLOAD_GRID) * len(WIND_GRID),
        "completed_cells": n_tot,
        "total_sitl_runs": n_tot * 3,
        "total_wall_s": total_wall_s,
        "classic_valid_cells": n_cls_valid,
        "classic_valid_area_pct": round(100.0 * n_cls_valid / max(1, n_tot), 2),
        "obs_fail_cells_in_valid": obs_fail_valid,
        "obs_fail_area_pct_of_valid": obs_fail_pct_valid,
        "obs_fail_cells_all": obs_fail_all,
        "cf_probe_fail_cells_in_valid": cf_fail_valid,
        "cf_probe_fail_area_pct_of_valid": cf_fail_pct_valid,
        "cf_probe_fail_cells_all": cf_fail_all,
        "failure_area_reduction_factor": reduction_factor,
        "failure_area_reduction_pct": reduction_pct,
        "cells": cells,
    }
    _atomic_write_json(OUT_ROOT / "envelope_2d_summary.json", summary)
    print(
        f"[T4A-ENV] Aggregated {n_tot}/36 cells: classic_valid={n_cls_valid}/36, "
        f"obs_fail={obs_fail_valid}/{n_cls_valid} ({obs_fail_pct_valid}%), "
        f"cf_probe_fail={cf_fail_valid}/{n_cls_valid} ({cf_fail_pct_valid}%), "
        f"reduction={reduction_factor}x ({reduction_pct}%)",
        flush=True,
    )
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default=None)
    ap.add_argument("--mod", type=int, default=1)
    ap.add_argument("--rem", type=int, default=0)
    ap.add_argument("--aggregate-only", action="store_true")
    args = ap.parse_args()

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    if args.aggregate_only:
        aggregate_envelope()
        return

    coords = [(pi, wi) for pi in range(len(PAYLOAD_GRID)) for wi in range(len(WIND_GRID))]
    my_coords = [c for i, c in enumerate(coords) if i % args.mod == args.rem]
    print(f"[T4A-ENV W{args.worker_id}] Running {len(my_coords)}/{len(coords)} cells (instance={args.instance}, cpu={args.cpu_set})", flush=True)
    for pi, wi in my_coords:
        run_cell(pi, wi, instance=args.instance, cpu_set=args.cpu_set)


if __name__ == "__main__":
    main()
