#!/usr/bin/env python3
"""
Phase 8 (Track 4B): Expanded PX4 `mc_nn_control` Benign-Flight Transparency Suite
(4 existing mild seeds + 12 new diverse benign flights = 16/16; 12 x 2 = 24 fresh SITL, zero recompile).

Compares paired `obs` vs `cf_probe` (`bumpless_steady`, tau=0.30, nom_hover_u=0.5675).
Strictly isolated under `phase8_px4_polish/track4_mcnn_envelope_and_patch/benign_transparency/`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P4_DIR = PILOT_DIR / "phase4_followup"
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
OUT_ROOT = P8_DIR / "track4_mcnn_envelope_and_patch" / "benign_transparency"
P4_EXISTING_TRANS = P4_DIR / "tail_pool" / "benign_transparency_mcnn" / "transparency_mcnn.json"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P4_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from oracle_metrics import evaluate_mcnn_physical_safety
from phase1_mcnn_fuzz import _prune_heavy_files, genome_to_spec
from run_mcnn_v3 import IsolatedMcnnRunner
from run_sitl import DEFAULT_H_M, DEFAULT_SEED
from tail_bug_hunt_and_overhead import _extract_ulog_metrics, eval_custom_probe_traj


def _atomic_write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2), encoding="utf-8")
    os.replace(tmp, path)


class BenignExtendedRunner(IsolatedMcnnRunner):
    """Adds support for gentle climb/descent (`descent_brake` with +/- vz) cleanly on IsolatedMcnnRunner."""

    def _run_standard_maneuver(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        if self.spec["trajectory"] == "descent_brake":
            tau_sw = float(self.spec.get("tau_sw_s", 2.2))
            tau_end = tau_sw + float(self.spec.get("eval_after_s", 4.0))
            switched = False
            last_pub_ms = -1
            while True:
                self._drain_mav(state)
                sim_ms = state["sim_ms"]
                tau = (sim_ms - t_start_ms) * 1e-3
                if not switched and tau >= tau_sw:
                    if self.spec["arm"] == "mcnn_takeover":
                        self._set_mode_neural()
                    meta["events"]["t_sw_cmd_ms"] = sim_ms
                    switched = True
                if sim_ms != last_pub_ms:
                    sp = eval_custom_probe_traj(self.spec, tau)
                    self._publish_sp(
                        sp["pos"], sp["vel"], sp["acc"], sp["yaw"],
                        sp["use_pos"], sp["use_vel"], sp["use_acc"],
                        send_sp=True,
                    )
                    last_pub_ms = sim_ms
                if not state["armed"] or state["pos"][2] > -0.35:
                    meta["events"]["early_stop_reason"] = "disarmed" if not state["armed"] else "ground_contact"
                    meta["events"]["early_stop_ms"] = sim_ms
                    break
                if tau >= tau_end:
                    break
                time.sleep(0.002)
            return
        super()._run_standard_maneuver(state, meta, t_start_ms)


def build_12_benign_cases() -> list[dict[str, Any]]:
    def _g_spec(cid: str, fam: str, **kw: Any) -> dict[str, Any]:
        g = {
            "family": fam,
            "speed_m_s": 1.0,
            "t_accel_s": 2.0,
            "t_brake_s": 5.5,
            "t_decel_s": 2.0,
            "tau_sw_s": 3.0,
            "turn_radius_m": 6.5,
            "t_turn_start_s": 2.2,
            "stale_distance_m": 0.0,
            "transit_speed_m_s": 0.6,
            "moving_reentry": False,
            "neural1_dur_s": 1.2,
            "classic_gap_s": 1.0,
            "wind_speed_m_s": 0.0,
            "wind_angle_deg": 0.0,
            "payload_mass_kg": 0.0,
            "payload_offset_x": 0.0,
            "payload_offset_y": 0.0,
        }
        g.update(kw)
        sp = genome_to_spec(g, cid, arm="mcnn_takeover", group="P8_T4B")
        return sp

    def _custom(cid: str, traj: str, wind: float = 0.0, wind_ang: float = 0.0, payload: float = 0.0, px: float = 0.0, py: float = 0.0, **kw: Any) -> dict[str, Any]:
        wa = math.radians(wind_ang)
        w_enu = [round(wind * math.cos(wa), 4), round(wind * math.sin(wa), 4), 0.0] if wind > 1e-4 else [0.0, 0.0, 0.0]
        sp = {
            "run_id": cid,
            "group": "P8_T4B",
            "arm": "mcnn_takeover",
            "trajectory": traj,
            "px4_variant": "obs",
            "use_relay_plugin": True,
            "hold_duration_ms": 0.0,
            "ref_gap_ms": 0.0,
            "wind_enu": w_enu,
            "wind_drag_quad": 0.08 if wind > 1e-4 else 0.0,
            "wind_drag_lin": 0.0,
            "payload_mass_kg": payload,
            "payload_offset_xyz": [px, py, 0.0] if payload > 1e-4 else [0.0, 0.0, 0.0],
            "seed": DEFAULT_SEED,
            "altitude_m": DEFAULT_H_M,
            "hover_alt_m": DEFAULT_H_M,
            "t_maneuver_start_ms": 18000,
            "yaw_ref_deg": 90.0,
            "eval_after_s": 4.0,
            "tau_sw_s": 2.5,
        }
        sp.update(kw)
        return sp

    return [
        {"id": "BT01_hover_clean", "desc": "Clean zero-wind hover", "custom_eval": False,
         "spec": _custom("BT01_hover_clean", "hover", tau_sw_s=2.0)},
        {"id": "BT02_hover_light_wind", "desc": "Hover under 2.0 m/s crosswind", "custom_eval": False,
         "spec": _custom("BT02_hover_light_wind", "hover", wind=2.0, wind_ang=0.0, tau_sw_s=2.0)},
        {"id": "BT03_hover_micro_offset", "desc": "Hover with +0.10 kg micro-offset payload", "custom_eval": False,
         "spec": _custom("BT03_hover_micro_offset", "hover", payload=0.10, px=0.008, py=-0.005, tau_sw_s=2.0)},
        {"id": "BT04_cruise_1p0_clean", "desc": "Steady straight cruise 1.0 m/s", "custom_eval": False,
         "spec": _g_spec("BT04_cruise_1p0_clean", "straight_brake", speed_m_s=1.0, tau_sw_s=3.0)},
        {"id": "BT05_cruise_1p6_clean", "desc": "Steady straight cruise 1.6 m/s", "custom_eval": False,
         "spec": _g_spec("BT05_cruise_1p6_clean", "straight_brake", speed_m_s=1.6, t_brake_s=5.8, tau_sw_s=3.2)},
        {"id": "BT06_cruise_tailwind", "desc": "Straight cruise 1.2 m/s + 2.5 m/s tailwind", "custom_eval": False,
         "spec": _g_spec("BT06_cruise_tailwind", "straight_brake", speed_m_s=1.2, wind_speed_m_s=2.5, wind_angle_deg=90.0, tau_sw_s=3.0)},
        {"id": "BT07_cruise_headwind_offset", "desc": "Straight cruise 1.0 m/s + 2.0 m/s headwind + 0.12 kg offset", "custom_eval": False,
         "spec": _g_spec("BT07_cruise_headwind_offset", "straight_brake", speed_m_s=1.0, wind_speed_m_s=2.0, wind_angle_deg=270.0, payload_mass_kg=0.12, payload_offset_x=0.01, payload_offset_y=0.005)},
        {"id": "BT08_wide_turn_1p0_R7", "desc": "Wide smooth turn 1.0 m/s, R=7.0 m", "custom_eval": False,
         "spec": _g_spec("BT08_wide_turn_1p0_R7", "gentle_turn", speed_m_s=1.0, turn_radius_m=7.0, tau_sw_s=3.2)},
        {"id": "BT09_wide_turn_1p4_R6_wind", "desc": "Smooth turn 1.4 m/s, R=6.0 m + 2.0 m/s crosswind", "custom_eval": False,
         "spec": _g_spec("BT09_wide_turn_1p4_R6_wind", "gentle_turn", speed_m_s=1.4, turn_radius_m=6.0, wind_speed_m_s=2.0, wind_angle_deg=0.0, tau_sw_s=3.2)},
        {"id": "BT10_gentle_climb", "desc": "Gentle climb (vz=-0.6 m/s) during 0.8 m/s cruise", "custom_eval": True,
         "spec": _custom("BT10_gentle_climb", "descent_brake", altitude_m=4.0, hover_alt_m=4.0, speed_m_s=0.8, descent_vz_m_s=-0.6, t_desc_start_s=1.4, t_desc_dur_s=2.0, tau_sw_s=2.2)},
        {"id": "BT11_gentle_descent", "desc": "Gentle descent (vz=+0.6 m/s from 5.0 m) during 0.8 m/s cruise", "custom_eval": True,
         "spec": _custom("BT11_gentle_descent", "descent_brake", altitude_m=5.0, hover_alt_m=5.0, speed_m_s=0.8, descent_vz_m_s=0.6, t_desc_start_s=1.4, t_desc_dur_s=2.0, tau_sw_s=2.2)},
        {"id": "BT12_smooth_double_switch", "desc": "Smooth C->N->C->N double switch (0.8 m/s, 1.5 m/s wind, +0.08 kg)", "custom_eval": False,
         "spec": _g_spec("BT12_smooth_double_switch", "double_switch", speed_m_s=0.8, tau_sw_s=2.4, t_brake_s=6.5, wind_speed_m_s=1.5, wind_angle_deg=45.0, payload_mass_kg=0.08, payload_offset_x=0.005, payload_offset_y=-0.005)},
    ]


def _run_variant(spec: dict[str, Any], sdir: Path, custom_eval: bool, instance: int, cpu_set: str | None) -> dict[str, Any]:
    last_err = None
    for attempt in range(1, 4):
        if sdir.exists():
            shutil.rmtree(sdir)
        sdir.mkdir(parents=True, exist_ok=True)
        (sdir / "spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
        t0 = time.monotonic()
        try:
            runner = BenignExtendedRunner(spec, sdir, px4_instance=instance, cpu_set=cpu_set)
            meta = runner.run()
            wall_s = time.monotonic() - t0
            if custom_eval:
                t_sw_s = float(meta["events"].get("t_sw_cmd_ms", 19000)) * 1e-3
                m = _extract_ulog_metrics(sdir, t_sw_s)
                if m.get("ok"):
                    _prune_heavy_files(sdir)
                    return {
                        "status": "OK",
                        "wall_s": round(wall_s, 2),
                        "max_tilt_deg": round(float(m["max_tilt_deg"]), 2),
                        "max_alt_loss_m": round(float(m["max_alt_loss_m"]), 4),
                        "safe": not bool(m["failed"]),
                    }
                last_err = f"attempt {attempt}: custom eval failed"
            else:
                phys = evaluate_mcnn_physical_safety(sdir, is_classic=False)
                if phys.get("status") == "OK":
                    _prune_heavy_files(sdir)
                    return {
                        "status": "OK",
                        "wall_s": round(wall_s, 2),
                        "max_tilt_deg": round(float(phys["max_tilt_deg"]), 2),
                        "max_alt_loss_m": round(float(phys["max_alt_loss_m"]), 4),
                        "rho_safe": round(float(phys["rho_safe"]), 4),
                        "safe": bool(phys["safe"]),
                    }
                last_err = f"attempt {attempt}: eval {phys.get('status')}"
        except Exception as exc:
            last_err = f"attempt {attempt}: {exc!r}"
        time.sleep(1.0)
    return {"status": "ERROR", "error": last_err, "safe": False}


def run_case(case: dict[str, Any], instance: int, cpu_set: str | None) -> dict[str, Any]:
    cid = case["id"]
    cdir = OUT_ROOT / cid
    rp = cdir / "pair_result.json"
    if rp.exists():
        old = json.loads(rp.read_text(encoding="utf-8"))
        if old.get("obs", {}).get("status") == "OK" and old.get("cf_probe", {}).get("status") == "OK":
            print(f"[T4B-BENIGN] Skipping completed {cid}", flush=True)
            return old

    sp_obs = dict(case["spec"], px4_variant="obs", run_id=f"{cid}_obs")
    sp_cf = dict(
        case["spec"],
        px4_variant="cf_probe",
        run_id=f"{cid}_cf",
        cf_trim_mode="bumpless_steady",
        cf_trim_tau_s=0.30,
        cf_nom_hover_u=0.5675,
    )
    r_obs = _run_variant(sp_obs, cdir / "obs", case["custom_eval"], instance, cpu_set)
    r_cf = _run_variant(sp_cf, cdir / "cf_probe", case["custom_eval"], instance, cpu_set)

    out = {
        "id": cid,
        "desc": case["desc"],
        "obs": r_obs,
        "cf_probe": r_cf,
        "tilt_delta_deg": round(float(r_cf.get("max_tilt_deg", 0.0)) - float(r_obs.get("max_tilt_deg", 0.0)), 2),
        "dh_delta_cm": round((float(r_cf.get("max_alt_loss_m", 0.0)) - float(r_obs.get("max_alt_loss_m", 0.0))) * 100.0, 2),
        "zero_regression": bool(r_obs.get("safe") and r_cf.get("safe")),
    }
    _atomic_write_json(rp, out)
    print(
        f"  [T4B i{instance}] {cid:26s}: obs=({r_obs.get('max_tilt_deg')}d,{r_obs.get('max_alt_loss_m',0)*100:.1f}cm,safe={r_obs.get('safe')}) "
        f"-> cf=({r_cf.get('max_tilt_deg')}d,{r_cf.get('max_alt_loss_m',0)*100:.1f}cm,safe={r_cf.get('safe')}) "
        f"delta=({out['tilt_delta_deg']:+.2f}d, {out['dh_delta_cm']:+.2f}cm)",
        flush=True,
    )
    return out


def aggregate_benign() -> dict[str, Any]:
    existing4 = json.loads(P4_EXISTING_TRANS.read_text(encoding="utf-8"))["cases"]
    cases12 = build_12_benign_cases()
    new12 = []
    for c in cases12:
        rp = OUT_ROOT / c["id"] / "pair_result.json"
        if rp.exists():
            new12.append(json.loads(rp.read_text(encoding="utf-8")))

    all16_rows = []
    for r in existing4:
        all16_rows.append({
            "id": r["seed"],
            "source": "phase4_existing_4",
            "obs_tilt_deg": r["orig_obs_tilt_deg"],
            "cf_tilt_deg": r["mitigated_tilt_deg"],
            "tilt_delta_deg": r["tilt_delta_deg"],
            "obs_dh_cm": r["orig_obs_dh_cm"],
            "cf_dh_cm": r["mitigated_dh_cm"],
            "dh_delta_cm": r["dh_delta_cm"],
            "obs_safe": True,
            "cf_safe": bool(r["mitigated_safe"]),
        })
    for r in new12:
        all16_rows.append({
            "id": r["id"],
            "source": "phase8_new_12",
            "desc": r["desc"],
            "obs_tilt_deg": r["obs"]["max_tilt_deg"],
            "cf_tilt_deg": r["cf_probe"]["max_tilt_deg"],
            "tilt_delta_deg": r["tilt_delta_deg"],
            "obs_dh_cm": round(r["obs"]["max_alt_loss_m"] * 100.0, 2),
            "cf_dh_cm": round(r["cf_probe"]["max_alt_loss_m"] * 100.0, 2),
            "dh_delta_cm": r["dh_delta_cm"],
            "obs_safe": bool(r["obs"]["safe"]),
            "cf_safe": bool(r["cf_probe"]["safe"]),
        })

    n16 = len(all16_rows)
    safe_16 = sum(1 for x in all16_rows if x["obs_safe"] and x["cf_safe"])
    summary = {
        "platform": "mc_nn_control",
        "existing_4_count": len(existing4),
        "new_12_completed": len(new12),
        "total_combined_cases": n16,
        "all_obs_safe_count": sum(1 for x in all16_rows if x["obs_safe"]),
        "all_cf_safe_count": sum(1 for x in all16_rows if x["cf_safe"]),
        "zero_regression_count": safe_16,
        "zero_regression_100pct": (safe_16 == n16 and n16 == 16),
        "mean_tilt_delta_deg_all16": round(float(np.mean([x["tilt_delta_deg"] for x in all16_rows])), 3) if all16_rows else None,
        "mean_dh_delta_cm_all16": round(float(np.mean([x["dh_delta_cm"] for x in all16_rows])), 3) if all16_rows else None,
        "mean_tilt_delta_deg_new12": round(float(np.mean([x["tilt_delta_deg"] for x in new12])), 3) if new12 else None,
        "mean_dh_delta_cm_new12": round(float(np.mean([x["dh_delta_cm"] for x in new12])), 3) if new12 else None,
        "new_12_total_sitl_runs": len(new12) * 2,
        "new_12_total_wall_s": round(sum(float(r["obs"].get("wall_s", 0.0)) + float(r["cf_probe"].get("wall_s", 0.0)) for r in new12), 1),
        "combined_16_cases": all16_rows,
    }
    _atomic_write_json(OUT_ROOT / "benign_transparency_16_summary.json", summary)
    print(
        f"[T4B-BENIGN] Aggregated {n16}/16 cases: zero_regression={safe_16}/{n16}, "
        f"mean_d_tilt={summary['mean_tilt_delta_deg_all16']:+.3f}d, mean_d_dh={summary['mean_dh_delta_cm_all16']:+.3f}cm",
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
        aggregate_benign()
        return

    cases = build_12_benign_cases()
    my_cases = [c for i, c in enumerate(cases) if i % args.mod == args.rem]
    print(f"[T4B-BENIGN W{args.worker_id}] Running {len(my_cases)}/{len(cases)} pairs (instance={args.instance}, cpu={args.cpu_set})", flush=True)
    for c in my_cases:
        run_case(c, instance=args.instance, cpu_set=args.cpu_set)


if __name__ == "__main__":
    main()
