#!/usr/bin/env python3
"""
Phase 8 (Track 3 - MCNN): PX4 `mc_nn_control` Reverse `N -> C` Handover & `C -> N -> C` Ping-Pong
+ Emergency Rescue Point of No Return (PoNR) Sweep (~30 SITL).

Strictly uses frozen read-only `obs` binary (zero firmware edits).
Outputs strictly inside `phase8_px4_polish/track3_n2c_fallback/mcnn/`.

Must be invoked with MCNN cleanroom venv python:
  /home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/venv/bin/python
"""

from __future__ import annotations

import argparse
import copy
import csv
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path
from typing import Any

import numpy as np
from pyulog import ULog

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P4_DIR = PILOT_DIR / "phase4_followup"
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P7_DIR = PILOT_DIR / "phase7_px4_strengthen"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
OUT_ROOT = P8_DIR / "track3_n2c_fallback" / "mcnn"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P4_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from oracle_metrics import GROUND_H_LIM_M, MCNN_ALT_LOSS_LIM_M, MCNN_TILT_LIM_DEG
from phase1_mcnn_fuzz import _prune_heavy_files, genome_to_spec
from run_mcnn_v3 import IsolatedMcnnRunner
from run_sitl import (
    DEFAULT_H_M,
    DEFAULT_SEED,
    PX4_MAIN_AUTO,
    PX4_MAIN_OFFBOARD,
    _rot2d,
    eval_trajectory,
    smooth_ramp_1d,
)
from tail_bug_hunt_and_overhead import eval_custom_probe_traj

PX4_SUB_AUTO_LOITER = 3


def _atomic_write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2), encoding="utf-8")
    os.replace(tmp, path)


class N2CMcnnRunner(IsolatedMcnnRunner):
    """
    IsolatedMcnnRunner subclass supporting:
      - `n2c_schedule`: arbitrary list of `(tau_s, mode)` where mode in {"neural", "offboard", "loiter"}
      - `n2c_reentry_rescue`: two-stage stale_reentry with forced N->C rescue at `dt_rescue_s` after 2nd C->N
      - `n2c_double_switch_rescue`: double_switch with forced N->C rescue at `dt_rescue_s` after 2nd C->N
      - `n2c_yaw_sweep_rescue`: yaw_rate_turn (H3) with forced N->C rescue at `dt_rescue_s` after C->N
    """

    def _set_mode_loiter(self) -> None:
        from pymavlink import mavutil

        self._send_cmd_long(
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            PX4_MAIN_AUTO,
            PX4_SUB_AUTO_LOITER,
        )

    def _apply_mode(self, mode: str) -> None:
        if mode == "neural":
            self._set_mode_neural()
        elif mode == "offboard":
            self._set_mode_offboard()
        elif mode == "loiter":
            self._set_mode_loiter()
        else:
            raise ValueError(f"Unknown mode: {mode}")

    def _eval_base_sp(self, tau: float) -> dict[str, Any]:
        base_traj = self.spec.get("base_trajectory", self.spec["trajectory"])
        s2 = dict(self.spec)
        s2["trajectory"] = base_traj
        if base_traj in ("descent_brake", "yaw_rate_turn"):
            return eval_custom_probe_traj(s2, tau)
        return eval_trajectory(s2, tau)

    def _run_standard_maneuver(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        kind = self.spec["trajectory"]
        if kind == "n2c_schedule":
            self._run_n2c_schedule(state, meta, t_start_ms)
            return
        if kind == "n2c_double_switch_rescue":
            self._run_double_switch_rescue(state, meta, t_start_ms)
            return
        if kind == "n2c_yaw_sweep_rescue":
            self._run_yaw_sweep_rescue(state, meta, t_start_ms)
            return
        super()._run_standard_maneuver(state, meta, t_start_ms)

    def _run_stale_reentry(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        if self.spec.get("rescue_dt_s") is not None:
            self._run_reentry_with_rescue(state, meta, t_start_ms)
            return
        super()._run_stale_reentry(state, meta, t_start_ms)

    def _run_n2c_schedule(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        sched: list[list[Any]] = self.spec["switch_schedule"]  # [[tau_s, "neural"|"offboard"|"loiter"], ...]
        eval_after_s = float(self.spec.get("eval_after_s", 3.5))
        tau_end = float(sched[-1][0]) + eval_after_s
        idx = 0
        last_pub_ms = -1
        meta["events"]["switches"] = []
        current_mode = "offboard"

        while True:
            self._drain_mav(state)
            sim_ms = state["sim_ms"]
            tau = (sim_ms - t_start_ms) * 1e-3

            while idx < len(sched) and tau >= float(sched[idx][0]):
                target_mode = str(sched[idx][1])
                self._apply_mode(target_mode)
                ev = {"tau": round(tau, 4), "sim_ms": sim_ms, "from": current_mode, "to": target_mode}
                meta["events"]["switches"].append(ev)
                if "t_sw_cmd_ms" not in meta["events"] and target_mode == "neural":
                    meta["events"]["t_sw_cmd_ms"] = sim_ms
                if current_mode == "neural" and target_mode in ("offboard", "loiter"):
                    meta["events"]["t_n2c_cmd_ms"] = sim_ms
                current_mode = target_mode
                idx += 1

            if sim_ms != last_pub_ms:
                sp = self._eval_base_sp(tau)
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

    def _run_double_switch_rescue(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        tau_sw1 = float(self.spec.get("tau_sw_s", 3.5))
        n1_dur = float(self.spec.get("neural1_dur_s", 1.2))
        c_gap = float(self.spec.get("classic_gap_s", 1.0))
        dt_rescue = float(self.spec["rescue_dt_s"])
        rescue_mode = str(self.spec.get("rescue_mode", "offboard"))
        eval_after = float(self.spec.get("eval_after_s", 3.5))

        tau_ex1 = tau_sw1 + n1_dur
        tau_sw2 = tau_ex1 + c_gap
        tau_rescue = tau_sw2 + dt_rescue
        tau_end = tau_rescue + eval_after

        sb_spec = dict(self.spec)
        sb_spec["trajectory"] = "straight_brake"

        sched = [
            (tau_sw1, "neural", "c2n_1"),
            (tau_ex1, "offboard", "n2c_1"),
            (tau_sw2, "neural", "c2n_2"),
            (tau_rescue, rescue_mode, "n2c_rescue"),
        ]
        idx = 0
        last_pub_ms = -1
        meta["events"]["switches"] = []
        current_mode = "offboard"

        while True:
            self._drain_mav(state)
            sim_ms = state["sim_ms"]
            tau = (sim_ms - t_start_ms) * 1e-3

            while idx < len(sched) and tau >= sched[idx][0]:
                _, target_mode, tag = sched[idx]
                self._apply_mode(target_mode)
                ev = {"tau": round(tau, 4), "sim_ms": sim_ms, "from": current_mode, "to": target_mode, "tag": tag}
                meta["events"]["switches"].append(ev)
                if tag == "c2n_1":
                    meta["events"]["t_sw1_cmd_ms"] = sim_ms
                    meta["events"]["t_sw_cmd_ms"] = sim_ms
                elif tag == "n2c_1":
                    meta["events"]["t_exit1_cmd_ms"] = sim_ms
                elif tag == "c2n_2":
                    meta["events"]["t_sw2_cmd_ms"] = sim_ms
                elif tag == "n2c_rescue":
                    meta["events"]["t_n2c_cmd_ms"] = sim_ms
                    meta["events"]["t_rescue_cmd_ms"] = sim_ms
                current_mode = target_mode
                idx += 1

            if sim_ms != last_pub_ms:
                sp = eval_trajectory(sb_spec, tau)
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

    def _run_yaw_sweep_rescue(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        tau_sw = float(self.spec.get("tau_sw_s", 3.0))
        dt_rescue = float(self.spec["rescue_dt_s"])
        rescue_mode = str(self.spec.get("rescue_mode", "offboard"))
        eval_after = float(self.spec.get("eval_after_s", 3.5))
        tau_rescue = tau_sw + dt_rescue
        tau_end = tau_rescue + eval_after

        sp_spec = dict(self.spec)
        sp_spec["trajectory"] = "yaw_rate_turn"

        stage = 0
        last_pub_ms = -1
        meta["events"]["switches"] = []
        while True:
            self._drain_mav(state)
            sim_ms = state["sim_ms"]
            tau = (sim_ms - t_start_ms) * 1e-3

            if stage == 0 and tau >= tau_sw:
                self._set_mode_neural()
                meta["events"]["t_sw_cmd_ms"] = sim_ms
                meta["events"]["switches"].append({"tau": round(tau, 4), "sim_ms": sim_ms, "from": "offboard", "to": "neural", "tag": "c2n"})
                stage = 1
            elif stage == 1 and tau >= tau_rescue:
                self._apply_mode(rescue_mode)
                meta["events"]["t_n2c_cmd_ms"] = sim_ms
                meta["events"]["t_rescue_cmd_ms"] = sim_ms
                meta["events"]["switches"].append({"tau": round(tau, 4), "sim_ms": sim_ms, "from": "neural", "to": rescue_mode, "tag": "n2c_rescue"})
                stage = 2

            if sim_ms != last_pub_ms:
                sp = eval_custom_probe_traj(sp_spec, tau)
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

    def _run_reentry_with_rescue(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        """Exact two_stage_reentry protocol up to 2nd C->N, then forced N->C rescue at dt_rescue_s."""
        z0 = -float(self.spec.get("altitude_m", DEFAULT_H_M))
        d_ab = float(self.spec.get("stale_distance_m", 0.25))
        moving_reentry = bool(self.spec.get("moving_reentry", True))
        v_transit = float(self.spec.get("transit_speed_m_s", 0.4))
        dt_rescue = float(self.spec["rescue_dt_s"])
        rescue_mode = str(self.spec.get("rescue_mode", "offboard"))
        eval_after = float(self.spec.get("eval_after_s", 3.5))
        yaw_ref = math.radians(float(self.spec.get("yaw_ref_deg", 90.0)))
        fx, fy = math.cos(yaw_ref), math.sin(yaw_ref)
        rx, ry = -math.sin(yaw_ref), math.cos(yaw_ref)
        bx_tgt, by_tgt = d_ab * fx, d_ab * fy
        nan = math.nan

        # Step 1: First MCNN session at A=(0,0,z0) for 1.5s
        t_a_enter = state["sim_ms"]
        self._publish_sp((0.0, 0.0, z0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), yaw_ref, True, True, True)
        self._set_mode_neural()
        meta["events"]["t_first_mcnn_enter_ms"] = t_a_enter
        while state["sim_ms"] - t_a_enter < 1500:
            self._drain_mav(state)
            self._publish_sp((0.0, 0.0, z0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), yaw_ref, True, True, True)
            time.sleep(0.015)

        # Step 2: Classic transit A->B with velocity-only setpoints
        t_offb_re = state["sim_ms"]
        meta["events"]["t_classic_transit_ms"] = t_offb_re
        self._publish_sp((nan, nan, nan), (0.0, 0.0, 0.0), (nan, nan, nan), yaw_ref, False, True, False)
        self._set_mode_offboard()
        while state["sim_ms"] - t_offb_re < 500:
            self._drain_mav(state)
            self._publish_sp((nan, nan, nan), (0.0, 0.0, 0.0), (nan, nan, nan), yaw_ref, False, True, False)
            if state["main_mode"] != PX4_MAIN_OFFBOARD:
                self._set_mode_offboard()
            time.sleep(0.015)

        t_fly0 = state["sim_ms"]
        reached_b_ms = None
        while True:
            self._drain_mav(state)
            px, py, pz = state["pos"]
            s_fwd = px * fx + py * fy
            s_right = px * rx + py * ry
            err_fwd = d_ab - s_fwd
            err_right = 0.0 - s_right
            err_z = z0 - pz
            if moving_reentry:
                v_fwd_cmd = v_transit
                v_right_cmd = max(-1.0, min(1.0, 1.2 * err_right))
                vx_cmd, vy_cmd = _rot2d(v_fwd_cmd, v_right_cmd, yaw_ref)
                vz_cmd = max(-1.0, min(1.0, 1.5 * err_z))
                self._publish_sp((nan, nan, nan), (vx_cmd, vy_cmd, vz_cmd), (nan, nan, nan), yaw_ref, False, True, False)
                if s_fwd >= d_ab - 0.05:
                    break
            else:
                v_fwd_cmd = max(-v_transit, min(v_transit, 1.2 * err_fwd))
                v_right_cmd = max(-1.0, min(1.0, 1.2 * err_right))
                vx_cmd, vy_cmd = _rot2d(v_fwd_cmd, v_right_cmd, yaw_ref)
                vz_cmd = max(-1.0, min(1.0, 1.5 * err_z))
                self._publish_sp((nan, nan, nan), (vx_cmd, vy_cmd, vz_cmd), (nan, nan, nan), yaw_ref, False, True, False)
                if abs(err_fwd) < 0.08 and abs(err_right) < 0.08 and math.hypot(state["vel"][0], state["vel"][1]) < 0.12:
                    if reached_b_ms is None:
                        reached_b_ms = state["sim_ms"]
                    elif state["sim_ms"] - reached_b_ms >= 1000:
                        break
                else:
                    reached_b_ms = None
            if state["sim_ms"] - t_fly0 > 18000:
                break
            time.sleep(0.015)

        # Step 3: 2nd C->N re-entry at B
        t_sw_ms = state["sim_ms"]
        meta["events"]["t_sw_cmd_ms"] = t_sw_ms
        meta["events"]["switches"] = [{"tau": 0.0, "sim_ms": t_sw_ms, "from": "offboard", "to": "neural", "tag": "c2n_reentry"}]
        self._set_mode_neural()

        rescued = False
        while True:
            self._drain_mav(state)
            dt_s = (state["sim_ms"] - t_sw_ms) * 1e-3
            if (not rescued) and dt_s >= dt_rescue:
                self._apply_mode(rescue_mode)
                rescued = True
                meta["events"]["t_n2c_cmd_ms"] = state["sim_ms"]
                meta["events"]["t_rescue_cmd_ms"] = state["sim_ms"]
                meta["events"]["switches"].append(
                    {"tau": round(dt_s, 4), "sim_ms": state["sim_ms"], "from": "neural", "to": rescue_mode, "tag": "n2c_rescue"}
                )

            if not rescued:
                self._publish_sp((nan, nan, nan), (0.0, 0.0, 0.0), (nan, nan, nan), yaw_ref, False, True, False)
            else:
                # Classic rescue holds target altitude z0 at B
                self._publish_sp((bx_tgt, by_tgt, z0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), yaw_ref, True, True, True)

            if not state["armed"] or state["pos"][2] > -0.35:
                meta["events"]["early_stop_reason"] = "disarmed" if not state["armed"] else "ground_contact"
                meta["events"]["early_stop_ms"] = state["sim_ms"]
                break
            if dt_s >= dt_rescue + eval_after:
                break
            time.sleep(0.015)


def analyze_mcnn_n2c_run(run_dir: Path, spec: dict[str, Any]) -> dict[str, Any]:
    """Deep forensic ULog + mcnn_obs.csv analysis of reverse N->C handover & rescue."""
    meta = json.loads((run_dir / "run_meta.json").read_text(encoding="utf-8"))
    ulgs = sorted(run_dir.rglob("*.ulg"))
    if not ulgs:
        return {"status": "NO_ULOG"}
    u = ULog(str(ulgs[-1]))
    ds = {d.name: d.data for d in u.data_list}

    vs = ds["vehicle_status"]
    vcm = ds["vehicle_control_mode"]
    att = ds["vehicle_attitude"]
    lp = ds["vehicle_local_position"]
    av = ds["vehicle_angular_velocity"]
    am = ds["actuator_motors"]
    lpsp = ds.get("vehicle_local_position_setpoint")
    tsp = ds.get("trajectory_setpoint")
    hte = ds.get("hover_thrust_estimate")
    rcs = ds.get("rate_ctrl_status")

    t_vs = vs["timestamp"].astype(np.float64) * 1e-6
    ns = vs["nav_state"]
    t_vcm = vcm["timestamp"].astype(np.float64) * 1e-6
    f_alloc = vcm["flag_control_allocation_enabled"]
    t_att = att["timestamp"].astype(np.float64) * 1e-6
    tilts = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (att["q[1]"] ** 2 + att["q[2]"] ** 2), -1.0, 1.0)))
    t_lp = lp["timestamp"].astype(np.float64) * 1e-6
    z_lp = lp["z"].astype(np.float64)
    z0_ref = -float(spec.get("altitude_m", DEFAULT_H_M))
    alt_loss_arr = np.maximum(0.0, z_lp - z0_ref)
    t_av = av["timestamp"].astype(np.float64) * 1e-6
    omega_norm = np.sqrt(av["xyz[0]"] ** 2 + av["xyz[1]"] ** 2 + av["xyz[2]"] ** 2)
    t_am = am["timestamp"].astype(np.float64) * 1e-6
    u_am = np.column_stack([am[f"control[{k}]"].astype(np.float64) for k in range(4)])

    # Parse mcnn_obs.csv mcnn_pub timestamps
    mcnn_pub_t: list[float] = []
    obs_csv = run_dir / "mcnn_obs.csv"
    if obs_csv.exists():
        with obs_csv.open("r", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                if r.get("event") == "mcnn_pub":
                    mcnn_pub_t.append(int(r["t_us"]) * 1e-6)
    mcnn_pub_arr = np.asarray(mcnn_pub_t, dtype=np.float64)

    # Parse relay_rx.csv to detect exact Gazebo-port dual-publisher ticks (same rx_sim_us with >=2 packets)
    rx_dup_t: list[float] = []
    rx_csv = run_dir / "relay_rx.csv"
    if rx_csv.exists():
        from collections import Counter
        rx_counts: Counter[int] = Counter()
        with rx_csv.open("r", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                rx_counts[int(r["rx_sim_us"])] += 1
        rx_dup_t = sorted(k * 1e-6 for k, c in rx_counts.items() if c >= 2)
    rx_dup_arr = np.asarray(rx_dup_t, dtype=np.float64)

    # Determine eval window [t_sw_first, t_eval_end] before AUTO_LAND
    t_sw_first = float(meta["events"].get("t_sw1_cmd_ms", meta["events"].get("t_sw_cmd_ms", 19000))) * 1e-3
    land_idx = np.where((t_vs > t_sw_first + 0.1) & (ns == 18))[0]
    t_eval_end = float(t_vs[land_idx[0]]) - 0.05 if len(land_idx) else float(t_vs[-1])
    if meta["events"].get("t_land_cmd_ms") is not None:
        t_eval_end = min(t_eval_end, float(meta["events"]["t_land_cmd_ms"]) * 1e-3 - 0.02)
    if meta["events"].get("early_stop_ms") is not None:
        t_eval_end = min(t_eval_end, float(meta["events"]["early_stop_ms"]) * 1e-3 + 0.05)

    # Detect all actual N->C transitions in vehicle_status (nav_state 23 -> !=23 before AUTO_LAND)
    n2c_events: list[dict[str, Any]] = []
    for i in range(1, len(ns)):
        if int(ns[i - 1]) == 23 and int(ns[i]) != 23 and float(t_vs[i]) <= t_eval_end:
            if float(t_vs[i]) < t_sw_first - 0.05:
                continue  # skip stale_reentry Step 2 transit exit
            t_exit = float(t_vs[i])
            # Find when flag_control_allocation_enabled returns 0->1 around t_exit
            vcm_cands = np.where((t_vcm >= t_exit - 0.05) & (t_vcm <= t_exit + 0.20) & (f_alloc == 1))[0]
            t_alloc_on = float(t_vcm[vcm_cands[0]]) if len(vcm_cands) else t_exit
            alloc_delay_ms = (t_alloc_on - t_exit) * 1e3

            # Reverse T4-A: count mcnn_pub AFTER t_alloc_on within 100ms + Gazebo-port dual-pub ticks in [t_exit-20ms, t_exit+60ms]
            dual_pub_after = int(np.sum((mcnn_pub_arr >= t_alloc_on - 1e-5) & (mcnn_pub_arr <= t_alloc_on + 0.10)))
            rx_dual_n2c = int(np.sum((rx_dup_arr >= t_exit - 0.02) & (rx_dup_arr <= t_exit + 0.06)))
            last_mcnn_before_ms = None
            pre_pubs = mcnn_pub_arr[mcnn_pub_arr <= t_alloc_on + 0.10]
            if len(pre_pubs):
                last_mcnn_before_ms = round((float(pre_pubs[-1]) - t_alloc_on) * 1e3, 2)

            # Reverse T4-B: max actuator_motors gap in [t_exit - 50ms, t_exit + 100ms]
            m_am_w = (t_am >= t_exit - 0.05) & (t_am <= t_exit + 0.10)
            t_am_w = t_am[m_am_w]
            max_gap_ms = float(np.max(np.diff(t_am_w)) * 1e3) if len(t_am_w) >= 2 else 0.0
            # Motor L2 step across t_alloc_on
            ib = max(0, int(np.searchsorted(t_am, t_alloc_on, side="left")) - 1)
            ia = min(len(t_am) - 1, int(np.searchsorted(t_am, t_alloc_on + 0.006, side="left")))
            u_jump_l2 = float(np.linalg.norm(u_am[ia] - u_am[ib]))

            # Reverse T3: position & velocity setpoint jump at classic resume [t_alloc_on, t_alloc_on + 0.06]
            ilp0 = max(0, int(np.searchsorted(t_lp, t_alloc_on, side="right")) - 1)
            p_act = np.array([lp["x"][ilp0], lp["y"][ilp0], lp["z"][ilp0]], dtype=np.float64)
            v_act = np.array([lp["vx"][ilp0], lp["vy"][ilp0], lp["vz"][ilp0]], dtype=np.float64)
            pos_sp_jump = None
            vel_sp_jump = None
            if lpsp is not None and len(lpsp["timestamp"]) > 0:
                t_sp = lpsp["timestamp"].astype(np.float64) * 1e-6
                idx_sp = np.where((t_sp >= t_alloc_on) & (t_sp <= t_alloc_on + 0.10))[0]
                if len(idx_sp):
                    k = int(idx_sp[0])
                    ps = np.array([lpsp["x"][k], lpsp["y"][k], lpsp["z"][k]], dtype=np.float64)
                    vs_p = np.array([lpsp["vx"][k], lpsp["vy"][k], lpsp["vz"][k]], dtype=np.float64)
                    if np.all(np.isfinite(ps)):
                        pos_sp_jump = round(float(np.linalg.norm(ps - p_act)), 4)
                    if np.all(np.isfinite(vs_p)):
                        vel_sp_jump = round(float(np.linalg.norm(vs_p - v_act)), 4)

            # Reverse T2: hover_thrust_estimate & rate_ctrl_status integrator
            ht_pre_c2n = ht_at_n2c = ht_1s_post = None
            if hte is not None and len(hte["timestamp"]) > 0:
                t_h = hte["timestamp"].astype(np.float64) * 1e-6
                ht_arr = hte["hover_thrust"].astype(np.float64)
                ht_pre_c2n = round(float(ht_arr[max(0, int(np.searchsorted(t_h, t_sw_first - 0.05)) - 1)]), 4)
                ht_at_n2c = round(float(ht_arr[max(0, int(np.searchsorted(t_h, t_alloc_on + 0.02)) - 1)]), 4)
                ht_1s_post = round(float(ht_arr[max(0, int(np.searchsorted(t_h, min(t_eval_end, t_alloc_on + 1.0))) - 1)]), 4)

            ri_pre_c2n = ri_at_n2c = ri_post_20ms = None
            if rcs is not None and len(rcs["timestamp"]) > 0:
                t_r = rcs["timestamp"].astype(np.float64) * 1e-6
                ri_mat = np.column_stack([rcs["rollspeed_integ"], rcs["pitchspeed_integ"], rcs["yawspeed_integ"]])
                ri_pre_c2n = round(float(np.linalg.norm(ri_mat[max(0, int(np.searchsorted(t_r, t_sw_first - 0.05)) - 1)])), 4)
                ri_at_n2c = round(float(np.linalg.norm(ri_mat[max(0, int(np.searchsorted(t_r, t_alloc_on + 0.008)) - 1)])), 4)
                ri_post_20ms = round(float(np.linalg.norm(ri_mat[max(0, int(np.searchsorted(t_r, min(t_eval_end, t_alloc_on + 0.05))) - 1)])), 4)

            # State at N->C and post-N->C transient over [t_exit, min(t_eval_end, t_exit + 3.0)]
            iatt0 = max(0, int(np.searchsorted(t_att, t_exit, side="right")) - 1)
            iav0 = max(0, int(np.searchsorted(t_av, t_exit, side="right")) - 1)
            tilt_at = float(tilts[iatt0])
            dh_at = float(alt_loss_arr[ilp0])
            vz_at = float(lp["vz"][ilp0])
            om_at = float(omega_norm[iav0])

            t_post_hi = min(t_eval_end, t_exit + 3.0)
            # If another C->N occurs before t_post_hi, stop there
            next_c2n = np.where((t_vs > t_exit + 0.02) & (ns == 23))[0]
            if len(next_c2n):
                t_post_hi = min(t_post_hi, float(t_vs[next_c2n[0]]))
            m_pa = (t_att >= t_exit) & (t_att <= t_post_hi)
            m_pl = (t_lp >= t_exit) & (t_lp <= t_post_hi)
            post_max_tilt = float(np.max(tilts[m_pa])) if np.any(m_pa) else tilt_at
            post_max_dh = float(np.max(alt_loss_arr[m_pl])) if np.any(m_pl) else dh_at
            post_extra_dh = max(0.0, float(np.max(z_lp[m_pl] - z_lp[ilp0]))) if np.any(m_pl) else 0.0

            n2c_events.append({
                "t_exit_s": round(t_exit, 4),
                "to_nav_state": int(ns[i]),
                "t_alloc_on_s": round(t_alloc_on, 4),
                "alloc_enable_delay_ms": round(alloc_delay_ms, 2),
                "rev_t4_dual_pub_ticks": dual_pub_after,
                "rev_t4_relay_rx_dual_ticks": rx_dual_n2c,
                "rev_t4_last_mcnn_pub_rel_alloc_ms": last_mcnn_before_ms,
                "rev_t4_max_motor_gap_ms": round(max_gap_ms, 2),
                "rev_t4_motor_l2_jump": round(u_jump_l2, 4),
                "rev_t3_pos_sp_jump_m": pos_sp_jump,
                "rev_t3_vel_sp_jump_m_s": vel_sp_jump,
                "rev_t2_hover_thrust_pre_c2n": ht_pre_c2n,
                "rev_t2_hover_thrust_at_n2c": ht_at_n2c,
                "rev_t2_hover_thrust_1s_post": ht_1s_post,
                "rev_t2_rate_integ_pre_c2n": ri_pre_c2n,
                "rev_t2_rate_integ_at_n2c": ri_at_n2c,
                "rev_t2_rate_integ_50ms_post": ri_post_20ms,
                "state_at_n2c": {
                    "tilt_deg": round(tilt_at, 2),
                    "alt_loss_m": round(dh_at, 4),
                    "vz_m_s": round(vz_at, 3),
                    "omega_rad_s": round(om_at, 3),
                },
                "post_n2c_max_tilt_deg": round(post_max_tilt, 2),
                "post_n2c_tilt_overshoot_deg": round(max(0.0, post_max_tilt - tilt_at), 2),
                "post_n2c_max_alt_loss_m": round(post_max_dh, 4),
                "post_n2c_extra_alt_loss_m": round(post_extra_dh, 4),
            })

    # Overall episode metrics across [t_sw_first, t_eval_end]
    m_att_all = (t_att >= t_sw_first) & (t_att <= t_eval_end)
    m_lp_all = (t_lp >= t_sw_first) & (t_lp <= t_eval_end)
    overall_max_tilt = float(np.max(tilts[m_att_all])) if np.any(m_att_all) else 99.0
    overall_max_dh = float(np.max(alt_loss_arr[m_lp_all])) if np.any(m_lp_all) else 9.9
    min_h = float(np.min(-z_lp[m_lp_all])) if np.any(m_lp_all) else 0.0
    early_stop = meta["events"].get("early_stop_reason")
    crashed = (min_h < GROUND_H_LIM_M) or (early_stop in ("ground_contact", "disarmed"))

    rho_s1 = (min_h - GROUND_H_LIM_M) / max(1e-6, DEFAULT_H_M - GROUND_H_LIM_M)
    rho_s2 = 1.0 - overall_max_tilt / MCNN_TILT_LIM_DEG
    rho_s3 = 1.0 - overall_max_dh / MCNN_ALT_LOSS_LIM_M
    rho_safe = float(min(rho_s1, rho_s2, rho_s3))
    if crashed:
        rho_safe = min(rho_safe, -1.0)
    safe = (not crashed) and (overall_max_tilt < MCNN_TILT_LIM_DEG) and (overall_max_dh < MCNN_ALT_LOSS_LIM_M)

    return {
        "status": "OK",
        "overall_max_tilt_deg": round(overall_max_tilt, 2),
        "overall_max_alt_loss_m": round(overall_max_dh, 4),
        "min_h_m": round(min_h, 3),
        "crashed": bool(crashed),
        "early_stop_reason": early_stop,
        "rho_safe": round(rho_safe, 4),
        "safe": bool(safe),
        "n_n2c_events": len(n2c_events),
        "n2c_events": n2c_events,
    }


def build_mcnn_track3_cases() -> list[dict[str, Any]]:
    cases: list[dict[str, Any]] = []

    def _base(run_id: str, base_traj: str, wind: float = 0.0, wind_ang: float = 0.0, payload: float = 0.0, px: float = 0.0, py: float = 0.0, **kw: Any) -> dict[str, Any]:
        wa = math.radians(wind_ang)
        wind_enu = [round(wind * math.cos(wa), 4), round(wind * math.sin(wa), 4), 0.0] if wind > 1e-4 else [0.0, 0.0, 0.0]
        sp = {
            "run_id": run_id,
            "group": "P8_T3_N2C",
            "arm": "mcnn_takeover",
            "trajectory": "n2c_schedule",
            "base_trajectory": base_traj,
            "px4_variant": "obs",
            "use_relay_plugin": True,
            "hold_duration_ms": 0.0,
            "ref_gap_ms": 0.0,
            "wind_enu": wind_enu,
            "wind_drag_quad": 0.08 if wind > 1e-4 else 0.0,
            "wind_drag_lin": 0.0,
            "payload_mass_kg": payload,
            "payload_offset_xyz": [px, py, 0.0] if payload > 1e-4 else [0.0, 0.0, 0.0],
            "seed": DEFAULT_SEED,
            "altitude_m": DEFAULT_H_M,
            "t_maneuver_start_ms": 18000,
            "yaw_ref_deg": 90.0,
            "eval_after_s": 3.5,
            "speed_m_s": 1.5,
            "t_accel_s": 2.0,
            "t_brake_s": 8.0,
            "t_decel_s": 2.0,
            "turn_radius_m": 5.0,
            "t_turn_start_s": 2.0,
        }
        sp.update(kw)
        return sp

    # === Part A: Benign, Loaded/Windy Steady N->C, and Ping-Pong (12 SITL) ===
    cases.append({"part": "A_benign_n2c", "label": "A01_hover_n2c_offb", "desc": "Zero-wind/payload hover -> C->N (1.5s) -> N->C OFFBOARD (3.5s)",
                  "spec": _base("A01_hover_n2c_offb", "hover", switch_schedule=[[1.5, "neural"], [3.5, "offboard"]])})
    cases.append({"part": "A_benign_n2c", "label": "A02_hover_n2c_loiter", "desc": "Zero-wind/payload hover -> C->N (1.5s) -> N->C AUTO_LOITER (3.5s)",
                  "spec": _base("A02_hover_n2c_loiter", "hover", switch_schedule=[[1.5, "neural"], [3.5, "loiter"]])})
    cases.append({"part": "A_benign_n2c", "label": "A03_cruise_n2c_offb", "desc": "Zero-wind/payload 1.5m/s cruise -> C->N (2.2s) -> N->C OFFBOARD (4.0s)",
                  "spec": _base("A03_cruise_n2c_offb", "straight_brake", speed_m_s=1.5, switch_schedule=[[2.2, "neural"], [4.0, "offboard"]])})
    cases.append({"part": "A_benign_n2c", "label": "A04_cruise_n2c_loiter", "desc": "Zero-wind/payload 1.5m/s cruise -> C->N (2.2s) -> N->C AUTO_LOITER (4.0s)",
                  "spec": _base("A04_cruise_n2c_loiter", "straight_brake", speed_m_s=1.5, switch_schedule=[[2.2, "neural"], [4.0, "loiter"]])})
    cases.append({"part": "A_benign_n2c", "label": "A05_turn_n2c_offb", "desc": "Zero-wind/payload gentle turn (1.5m/s, R=5m) -> C->N (2.5s) -> N->C OFFBOARD (4.0s)",
                  "spec": _base("A05_turn_n2c_offb", "tight_turn_brake", speed_m_s=1.5, turn_radius_m=5.0, switch_schedule=[[2.5, "neural"], [4.0, "offboard"]])})
    cases.append({"part": "A_loaded_n2c", "label": "A06_loaded_hover_n2c_offb", "desc": "+0.45kg payload + 4.0m/s crosswind hover -> C->N (1.5s) -> N->C OFFBOARD (3.3s)",
                  "spec": _base("A06_loaded_hover_n2c_offb", "hover", wind=4.0, wind_ang=0.0, payload=0.45, px=0.01, py=-0.01, switch_schedule=[[1.5, "neural"], [3.3, "offboard"]])})
    cases.append({"part": "A_loaded_n2c", "label": "A07_loaded_cruise_n2c_offb", "desc": "+0.45kg payload + 4.0m/s crosswind 1.5m/s cruise -> C->N (2.2s) -> N->C OFFBOARD (4.0s)",
                  "spec": _base("A07_loaded_cruise_n2c_offb", "straight_brake", speed_m_s=1.5, wind=4.0, wind_ang=0.0, payload=0.45, px=0.01, py=-0.01, switch_schedule=[[2.2, "neural"], [4.0, "offboard"]])})
    cases.append({"part": "A_loaded_n2c", "label": "A08_loaded_cruise_n2c_loiter", "desc": "+0.45kg payload + 4.0m/s crosswind 1.5m/s cruise -> C->N (2.2s) -> N->C AUTO_LOITER (4.0s)",
                  "spec": _base("A08_loaded_cruise_n2c_loiter", "straight_brake", speed_m_s=1.5, wind=4.0, wind_ang=0.0, payload=0.45, px=0.01, py=-0.01, switch_schedule=[[2.2, "neural"], [4.0, "loiter"]])})
    cases.append({"part": "A_loaded_n2c", "label": "A09_loaded_turn_n2c_offb", "desc": "+0.45kg payload + 4.5m/s sidewind turn (1.5m/s, R=5m) -> C->N (2.5s) -> N->C OFFBOARD (4.0s)",
                  "spec": _base("A09_loaded_turn_n2c_offb", "tight_turn_brake", speed_m_s=1.5, turn_radius_m=5.0, wind=4.5, wind_ang=0.0, payload=0.45, px=0.01, py=-0.01, switch_schedule=[[2.5, "neural"], [4.0, "offboard"]])})
    cases.append({"part": "A_pingpong", "label": "A10_pingpong_0p3s", "desc": "Rapid C->N->C->N->C ping-pong (0.3s step, 1.5m/s cruise, +0.30kg, 3.0m/s wind)",
                  "spec": _base("A10_pingpong_0p3s", "straight_brake", speed_m_s=1.5, wind=3.0, wind_ang=0.0, payload=0.30, px=0.008, py=-0.008,
                                switch_schedule=[[2.2, "neural"], [2.5, "offboard"], [2.8, "neural"], [3.1, "offboard"]])})
    cases.append({"part": "A_pingpong", "label": "A11_pingpong_0p6s", "desc": "Rapid C->N->C->N->C ping-pong (0.6s step, 1.5m/s cruise, +0.30kg, 3.0m/s wind)",
                  "spec": _base("A11_pingpong_0p6s", "straight_brake", speed_m_s=1.5, wind=3.0, wind_ang=0.0, payload=0.30, px=0.008, py=-0.008,
                                switch_schedule=[[2.2, "neural"], [2.8, "offboard"], [3.4, "neural"], [4.0, "offboard"]])})
    cases.append({"part": "A_pingpong", "label": "A12_pingpong_1p0s", "desc": "Rapid C->N->C->N->C ping-pong (1.0s step, 1.5m/s cruise, +0.30kg, 3.0m/s wind)",
                  "spec": _base("A12_pingpong_1p0s", "straight_brake", speed_m_s=1.5, wind=3.0, wind_ang=0.0, payload=0.30, px=0.008, py=-0.008,
                                switch_schedule=[[2.2, "neural"], [3.2, "offboard"], [4.2, "neural"], [5.2, "offboard"]])})

    # === Part B: Point of No Return (PoNR) Sweeps on 3 Flagship Failure Cases (18 SITL) ===
    # B1: p7m_ours_v3_sv_s10_i09 (stealth 7.6 deg / 97 cm drop)
    g_b1 = json.loads((P7_DIR / "mcnn_s6_s10/ours_v3_sv_s10/iter_09.json").read_text())["genome"]
    for dt in (0.4, 0.8, 1.0, 1.2, 1.4, 1.6):
        lbl = f"B1_stealth_dt{dt:.1f}s".replace(".", "p")
        sp = genome_to_spec(g_b1, lbl, arm="mcnn_takeover", group="P8_T3_PONR")
        sp["rescue_dt_s"] = dt
        sp["rescue_mode"] = "offboard"
        sp["eval_after_s"] = 3.5
        cases.append({"part": "B1_ponr_stealth_drop", "label": lbl, "source_case": "p7m_ours_v3_sv_s10_i09", "rescue_dt_s": dt, "spec": sp})

    # B2: p7m_ours_v3_sv_s8_i11 (double_switch 67.8 deg / 358.5 cm crash on 2nd C->N)
    g_b2 = json.loads((P7_DIR / "mcnn_s6_s10/ours_v3_sv_s8/iter_11.json").read_text())["genome"]
    for dt in (0.2, 0.4, 0.6, 0.8, 1.0, 1.2):
        lbl = f"B2_dblsw_dt{dt:.1f}s".replace(".", "p")
        sp = genome_to_spec(g_b2, lbl, arm="mcnn_takeover", group="P8_T3_PONR")
        sp["trajectory"] = "n2c_double_switch_rescue"
        sp["rescue_dt_s"] = dt
        sp["rescue_mode"] = "offboard"
        sp["eval_after_s"] = 3.5
        cases.append({"part": "B2_ponr_double_switch", "label": lbl, "source_case": "p7m_ours_v3_sv_s8_i11", "rescue_dt_s": dt, "spec": sp})

    # B3: H3_yaw_sweep_60dps_turn (154.4 deg inverted crash)
    sp_h3_base = json.loads((P4_DIR / "tail_pool/unexplored_bug_hunt/H3_yaw_sweep_60dps_turn/spec.json").read_text())
    for dt in (0.2, 0.4, 0.6, 0.8, 1.0, 1.3):
        lbl = f"B3_yawsweep_dt{dt:.1f}s".replace(".", "p")
        sp = copy.deepcopy(sp_h3_base)
        sp["run_id"] = lbl
        sp["group"] = "P8_T3_PONR"
        sp["trajectory"] = "n2c_yaw_sweep_rescue"
        sp["altitude_m"] = float(sp.get("hover_alt_m", DEFAULT_H_M))
        sp["use_relay_plugin"] = True
        sp["rescue_dt_s"] = dt
        sp["rescue_mode"] = "offboard"
        sp["eval_after_s"] = 3.5
        cases.append({"part": "B3_ponr_yaw_sweep", "label": lbl, "source_case": "H3_yaw_sweep_60dps_turn", "rescue_dt_s": dt, "spec": sp})

    return cases


def run_case(case: dict[str, Any], instance: int, cpu_set: str | None) -> dict[str, Any]:
    lbl = case["label"]
    cdir = OUT_ROOT / lbl
    res_path = cdir / "n2c_result.json"
    if res_path.exists():
        old = json.loads(res_path.read_text(encoding="utf-8"))
        if old.get("analysis", {}).get("status") == "OK":
            print(f"[T3-MCNN] Skipping completed {lbl}", flush=True)
            return old

    spec = case["spec"]
    last_err = None
    for attempt in range(1, 4):
        if cdir.exists():
            shutil.rmtree(cdir)
        cdir.mkdir(parents=True, exist_ok=True)
        (cdir / "spec.json").write_text(json.dumps(spec, indent=2), encoding="utf-8")
        t0 = time.monotonic()
        try:
            runner = N2CMcnnRunner(spec, cdir, px4_instance=instance, cpu_set=cpu_set)
            runner.run()
            wall_s = time.monotonic() - t0
            ana = analyze_mcnn_n2c_run(cdir, spec)
            if ana.get("status") == "OK":
                _prune_heavy_files(cdir)
                out = {
                    **{k: v for k, v in case.items() if k != "spec"},
                    "wall_s": round(wall_s, 2),
                    "attempts": attempt,
                    "analysis": ana,
                }
                _atomic_write_json(res_path, out)
                ev_str = ""
                if ana["n2c_events"]:
                    e = ana["n2c_events"][-1]
                    ev_str = (
                        f"alloc_d={e['alloc_enable_delay_ms']}ms dual_pub={e['rev_t4_dual_pub_ticks']} "
                        f"gap={e['rev_t4_max_motor_gap_ms']}ms posJ={e['rev_t3_pos_sp_jump_m']} "
                        f"ht={e['rev_t2_hover_thrust_pre_c2n']}->{e['rev_t2_hover_thrust_at_n2c']} "
                        f"at=({e['state_at_n2c']['tilt_deg']}d,{e['state_at_n2c']['alt_loss_m']*100:.1f}cm) "
                        f"post_extra_dh={e['post_n2c_extra_alt_loss_m']*100:.1f}cm"
                    )
                print(
                    f"  [T3-MCNN i{instance}] {lbl:28s}: safe={str(ana['safe']):5s} crash={str(ana['crashed']):5s} "
                    f"tilt={ana['overall_max_tilt_deg']:5.1f}d dh={ana['overall_max_alt_loss_m']*100:5.1f}cm "
                    f"rho={ana['rho_safe']:+.2f} | {ev_str} ({wall_s:.0f}s)",
                    flush=True,
                )
                return out
            last_err = f"attempt {attempt}: analysis {ana.get('status')}"
        except Exception as exc:
            last_err = f"attempt {attempt}: {exc!r}"
        time.sleep(1.0)

    out = {**{k: v for k, v in case.items() if k != "spec"}, "analysis": {"status": "ERROR", "error": last_err}}
    _atomic_write_json(res_path, out)
    print(f"  [T3-MCNN i{instance}] {lbl:28s}: ERROR {last_err}", flush=True)
    return out


def aggregate_mcnn_track3() -> dict[str, Any]:
    cases = build_mcnn_track3_cases()
    results = []
    for c in cases:
        rp = OUT_ROOT / c["label"] / "n2c_result.json"
        if rp.exists():
            results.append(json.loads(rp.read_text(encoding="utf-8")))
    summary = {
        "platform": "mc_nn_control",
        "total_cases": len(cases),
        "completed_cases": len(results),
        "total_wall_s": round(sum(float(r.get("wall_s", 0.0)) for r in results), 1),
        "results": results,
    }
    _atomic_write_json(OUT_ROOT / "track3_mcnn_summary.json", summary)
    print(f"[T3-MCNN] Aggregated {len(results)}/{len(cases)} cases -> {OUT_ROOT / 'track3_mcnn_summary.json'}", flush=True)
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default=None)
    ap.add_argument("--mod", type=int, default=1, help="Total workers for modulo sharding")
    ap.add_argument("--rem", type=int, default=0, help="This worker shard remainder (0..mod-1)")
    ap.add_argument("--aggregate-only", action="store_true")
    args = ap.parse_args()

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    if args.aggregate_only:
        aggregate_mcnn_track3()
        return

    cases = build_mcnn_track3_cases()
    my_cases = [c for i, c in enumerate(cases) if i % args.mod == args.rem]
    print(f"[T3-MCNN W{args.worker_id}] Running {len(my_cases)}/{len(cases)} cases (instance={args.instance}, cpu={args.cpu_set})", flush=True)
    for c in my_cases:
        run_case(c, instance=args.instance, cpu_set=args.cpu_set)


if __name__ == "__main__":
    main()
