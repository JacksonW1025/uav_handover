#!/usr/bin/env python3
"""
Phase 8 (Track 3 - RAPTOR): PX4 `RAPTOR` Reverse `N -> C` Handover & `C -> N -> C` Ping-Pong
+ Emergency Rescue Point of No Return (PoNR) Sweep (18 SITL).

Strictly uses frozen read-only RAPTOR binary (zero firmware edits).
Outputs strictly inside `phase8_px4_polish/track3_n2c_fallback/raptor/`.
Must be invoked inside `source /home/car/uav_handover/tools/lab-env.sh raptor`.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import re
import shutil
import signal
import sys
import time
import uuid
from pathlib import Path
from typing import Any

import numpy as np
from pyulog import ULog

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P7_DIR = PILOT_DIR / "phase7_px4_strengthen"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
OUT_ROOT = P8_DIR / "track3_n2c_fallback" / "raptor"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P5_DIR))

from oracle_metrics import GROUND_H_LIM_M, RAPTOR_ALT_LOSS_LIM_M, RAPTOR_TILT_LIM_DEG
from phase2_raptor_fuzz import (
    LAB_ROOT,
    RAPTOR_BIN,
    RAPTOR_BUILD,
    RAPTOR_CHECKOUT,
    RAPTOR_POLICY_TAR,
    RESEARCH_GZ_PLUGINS,
    RESEARCH_MODELS,
    _prune_raptor_heavy,
    build_raptor_knots,
    eval_raptor_knots,
)
from run_raptor_v3 import IsolatedRaptorRunner


def _atomic_write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2), encoding="utf-8")
    os.replace(tmp, path)


class N2CRaptorRunner(IsolatedRaptorRunner):
    """
    IsolatedRaptorRunner subclass supporting custom N->C schedules, ping-pong C->N->C->N->C,
    and emergency rescue sweeps (resuming classic OFFBOARD or AUTO_LOITER at exact dt_rescue_s).
    """

    def __init__(self, genome: dict[str, Any], out_dir: Path, schedule_cfg: dict[str, Any], **kw: Any) -> None:
        super().__init__(genome=genome, out_dir=out_dir, arm="raptor_takeover", **kw)
        self.schedule_cfg = schedule_cfg

    def run(self) -> dict[str, Any]:
        # Disable global killer during parallel worker execution
        import phase2_raptor_fuzz as p2mod

        orig_clean = p2mod.ensure_no_stray_raptor
        p2mod.ensure_no_stray_raptor = lambda: None
        try:
            return self._run_n2c_core()
        finally:
            p2mod.ensure_no_stray_raptor = orig_clean
            rf = self.out / "rootfs"
            if rf.is_dir():
                shutil.rmtree(rf, ignore_errors=True)

    def _run_n2c_core(self) -> dict[str, Any]:
        if self.out.exists():
            shutil.rmtree(self.out)
        self.out.mkdir(parents=True, exist_ok=True)
        (self.out / "logs").mkdir()
        (self.out / "rootfs").mkdir()
        (self.out / "cli").mkdir()
        (self.out / "gz-motor").mkdir()
        self.rootfs = self.out / "rootfs"
        self.events_fp = (self.out / "events.jsonl").open("w", encoding="utf-8")
        self.files.append(self.events_fp)
        self.sp_fp = (self.out / "explore-setpoints.jsonl").open("w", encoding="utf-8")
        self.files.append(self.sp_fp)

        knots = build_raptor_knots(self.genome)
        cfg_dump = {
            "genome": self.genome,
            "schedule_cfg": self.schedule_cfg,
            "explore": {"knots": knots, "yaw_sweep_deg": 0.0},
        }
        (self.out / "config.json").write_text(json.dumps(cfg_dump, indent=2), encoding="utf-8")

        plugins_build = RAPTOR_BUILD / "src/modules/simulation/gz_plugins"
        plugin_paths = ":".join(
            p for p in [str(RESEARCH_GZ_PLUGINS), str(plugins_build), str(plugins_build / "optical_flow")] if Path(p).is_dir()
        )
        self.env = dict(
            os.environ,
            GZ_IP="127.0.0.1",
            GZ_PARTITION="rn2c-" + uuid.uuid4().hex[:12],
            HEADLESS="1",
            PX4_GZ_STANDALONE="1",
            PX4_SYS_AUTOSTART="4001",
            PX4_SIM_MODEL="gz_x500",
            PX4_GZ_WORLD="default",
            PX4_GZ_MODELS=str(RESEARCH_MODELS),
            PX4_GZ_WORLDS=str(RAPTOR_CHECKOUT / "Tools/simulation/gz/worlds"),
            GZ_SIM_SERVER_CONFIG_PATH=str(RAPTOR_CHECKOUT / "Tools/simulation/gz/server.config"),
            PX4_GZ_MODEL_POSE="0,0,0,0,0,0",
            PX4_UXRCE_DDS_NS="",
            ROS_DOMAIN_ID=str(self.ros_domain_id),
            PX4_UXRCE_DDS_PORT=str(self.agent_port),
            PX4_PARAM_NAV_DLL_ACT="0",
            PX4_PARAM_COM_RC_IN_MODE="4",
            PX4_PARAM_MIS_TAKEOFF_ALT=str(self.altitude_m),
            PX4_PARAM_IMU_GYRO_RATEMAX="250",
            PX4_PARAM_SDLOG_MODE="1",
            PX4_PARAM_MC_RAPTOR_ENABLE="1",
            PX4_PARAM_MC_RAPTOR_OFFB="0",
            HANDOVER_GZ_MOTOR_TRACE=str(self.out / "gz-motor"),
        )
        self.env["GZ_SIM_RESOURCE_PATH"] = (
            f"{RESEARCH_MODELS}:{RAPTOR_CHECKOUT / 'Tools/simulation/gz/models'}:"
            f"{RAPTOR_CHECKOUT / 'Tools/simulation/gz/worlds'}:/opt/ros/jazzy/share"
        )
        self.env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = plugin_paths
        self.env["LD_LIBRARY_PATH"] = plugin_paths + ":" + self.env.get("LD_LIBRARY_PATH", "")
        os.environ["ROS_DOMAIN_ID"] = str(self.ros_domain_id)

        status = "FAIL"
        reason: str | None = None
        t0 = time.monotonic()

        try:
            (self.rootfs / "raptor").mkdir(exist_ok=True)
            shutil.copy2(RAPTOR_POLICY_TAR, self.rootfs / "raptor/policy.tar")
            shutil.copytree(RAPTOR_BUILD / "etc", self.rootfs / "etc")
            log_dir = self.rootfs / "etc/logging"
            log_dir.mkdir(exist_ok=True)
            topics = [
                "vehicle_local_position", "vehicle_local_position_setpoint", "vehicle_attitude",
                "vehicle_angular_velocity", "vehicle_status", "vehicle_control_mode",
                "trajectory_setpoint", "rate_ctrl_status", "hover_thrust_estimate",
                "actuator_motors", "vehicle_land_detected", "failsafe_flags",
                "raptor_status", "raptor_input",
                "research_memory", "research_p11", "research_timing",
                "research_actuator", "research_target", "research_recovery", "research_output",
            ]
            (log_dir / "logger_topics.txt").write_text("".join(f"{t} 0 0\n" for t in topics), encoding="utf-8")

            self._spawn("agent", [str(LAB_ROOT / "scripts/MicroXRCEAgent"), "udp4", "-p", str(self.agent_port), "-v", "2"], cpus=self.cpu_agent)
            self._spawn("gazebo", ["gz", "sim", "-r", "-s", "--seed", str(self.sim_seed), str(RAPTOR_CHECKOUT / "Tools/simulation/gz/worlds/default.sdf")], cpus=self.cpu_gz)
            self._init_ros()
            self._spawn("px4", [str(RAPTOR_BIN), "-d", "-i", str(self.instance), "-w", str(self.rootfs), str(self.rootfs / "etc")], cpus=self.cpu_px4)

            self._wait(
                lambda: all(n in self.latest for n in ("vehicle_status", "vehicle_odometry", "vehicle_local_position", "vehicle_attitude")),
                50.0,
                "PX4 DDS telemetry",
            )
            self._command("param", "set", "NAV_DLL_ACT", "0")
            self._command("param", "set", "COM_DISARM_LAND", "2")
            self._command("param", "set", "MIS_TAKEOFF_ALT", str(self.altitude_m))
            self._command("param", "set", "MC_RAPTOR_RSH", "1")
            self._command("param", "set", "MC_RAPTOR_P11", "1")
            self._command("param", "set", "MC_RAPTOR_RINI", "0")
            self._command("param", "set", "MC_RAPTOR_RTGT", "0")
            self._command("param", "set", "MC_RAPTOR_RTDEC", "2.00")
            self._command("param", "set", "MC_RAPTOR_RREC", "0.00")

            raptor_mode = None
            t_reg = time.monotonic() + 15.0
            while time.monotonic() < t_reg:
                txt = (self.out / "logs/px4.log").read_text(errors="replace")
                matches = re.findall(r"Raptor mode registration successful.*mode_id: (\d+)", txt)
                if matches:
                    raptor_mode = int(matches[-1])
                    break
                self._pump(0.1)
            if raptor_mode is None:
                raise RuntimeError("RAPTOR mode registration not confirmed")

            self._wait(lambda: self.latest["vehicle_local_position"].xy_valid and self.latest["vehicle_local_position"].z_valid, 35.0, "valid local position")
            self._pump(2.0)

            self._ros_cmd(400, param1=1)
            # In PoNR sweeps, disable premature tilt safety abort at 45 deg so we can measure actual classic rescue even past 45 deg!
            self.safe = False
            self._ros_cmd(22, param4=None, param5=None, param6=None, param7=None)
            self._wait(lambda: -self.latest["vehicle_local_position"].z > self.altitude_m - 0.5, 35.0, "takeoff altitude")
            self.airborne = True
            self._mode(4)  # AUTO_LOITER
            t_hov = self._native_us()
            self._wait(lambda: self._native_us() - t_hov >= 2_500_000, 15.0, "loiter settle")

            lp0 = self.latest["vehicle_local_position"]
            origin = [float(lp0.x), float(lp0.y), float(lp0.z)]
            yaw0 = float(lp0.heading)
            sp_rate_hz = float(self.genome.get("sp_rate_hz", 50.0))
            sp_period_s = 1.0 / max(2.0, min(200.0, sp_rate_hz))

            stream_state = {"hold": True, "paused": False, "t0_px4_us": None, "last_pub_wall": -1.0, "count": 0}

            def _publish_sp() -> None:
                if stream_state["paused"]:
                    return
                now = time.monotonic()
                if now - stream_state["last_pub_wall"] < sp_period_s:
                    return
                cur_us = self._native_us()
                prof_s = 0.0 if (stream_state["hold"] or stream_state["t0_px4_us"] is None) else max(0.0, (cur_us - stream_state["t0_px4_us"]) * 1e-6)
                p, v, a, y, yr = eval_raptor_knots(knots, prof_s, origin, yaw0)
                stamp = int(time.time() * 1e6)
                off = self.msgs.OffboardControlMode()
                off.timestamp = stamp
                off.position = True
                off.velocity = True
                off.acceleration = True
                self.offpub.publish(off)
                msg = self.msgs.TrajectorySetpoint()
                msg.timestamp = stamp
                msg.position = [float(c) for c in p]
                msg.velocity = [float(c) for c in v]
                msg.acceleration = [float(c) for c in a]
                msg.yaw = float(y)
                msg.yawspeed = float(yr)
                self.trajpub.publish(msg)
                stream_state["last_pub_wall"] = now
                stream_state["count"] += 1

            self.stream_cb = _publish_sp
            self._pump(0.8)
            self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
            self._pump(0.8)

            t0_px4_us = self._native_us()
            t0_boot_us = self._px4_boot_us()
            stream_state["t0_px4_us"] = t0_px4_us
            stream_state["hold"] = False
            self._event("explore_profile_started", origin=origin, yaw=yaw0, native_start_lower_us=t0_boot_us, raptor_mode=raptor_mode)

            def wait_prof(target_s: float) -> None:
                self._wait(lambda: (self._native_us() - t0_px4_us) * 1e-6 >= target_s, target_s + 20.0, f"prof {target_s:.2f}s")

            def cur_boot_us() -> int:
                return t0_boot_us + (self._native_us() - t0_px4_us)

            mode_kind = self.schedule_cfg["kind"]
            eval_after_s = float(self.schedule_cfg.get("eval_after_s", 3.5))

            if mode_kind == "schedule":
                # List of (tau_s, "raptor"|"offboard"|"loiter")
                for idx_s, (tau_s, target) in enumerate(self.schedule_cfg["switches"]):
                    wait_prof(float(tau_s))
                    self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target=target, step_idx=idx_s)
                    if target == "raptor":
                        self._mode(raptor_mode)
                        self._wait(lambda: self.latest.get("raptor_status") and self.latest["raptor_status"].active, 5.0, "RAPTOR active")
                    elif target == "offboard":
                        self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                    elif target == "loiter":
                        self._mode(4)
                last_tau = float(self.schedule_cfg["switches"][-1][0])
                wait_prof(last_tau + eval_after_s)

            elif mode_kind == "native_capture_rescue":
                tau_sw = float(self.genome["tau_sw_s"])
                resume_after = float(self.genome.get("resume_after_s", 0.2469))
                dt_rescue = float(self.schedule_cfg["rescue_dt_s"])
                wait_prof(tau_sw)
                self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="raptor", tag="c2n")
                stream_state["paused"] = True
                self._mode(raptor_mode)
                self._wait(lambda: self.latest.get("raptor_status") and self.latest["raptor_status"].active, 5.0, "RAPTOR active")
                t_act_us = self._native_us()
                if dt_rescue <= resume_after:
                    self._wait(lambda: (self._native_us() - t_act_us) * 1e-6 >= dt_rescue, dt_rescue + 10.0, "rescue early")
                    stream_state["paused"] = False
                    self._pump(0.06)
                    self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="offboard", tag="n2c_rescue")
                    self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                else:
                    self._wait(lambda: (self._native_us() - t_act_us) * 1e-6 >= resume_after, resume_after + 10.0, "resume sp")
                    stream_state["paused"] = False
                    self._wait(lambda: (self._native_us() - t_act_us) * 1e-6 >= dt_rescue, dt_rescue + 10.0, "rescue late")
                    self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="offboard", tag="n2c_rescue")
                    self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                t_post = (self._native_us() - t0_px4_us) * 1e-6
                wait_prof(t_post + eval_after_s)

            elif mode_kind == "double_switch_rescue":
                tau_sw1 = float(self.genome["tau_sw_s"])
                n1_dur = float(self.genome["neural1_dur_s"])
                c_gap = float(self.genome["classic_gap_s"])
                dt_rescue = float(self.schedule_cfg["rescue_dt_s"])
                tau_ex1 = tau_sw1 + n1_dur
                tau_sw2 = tau_ex1 + c_gap
                tau_rescue = tau_sw2 + dt_rescue

                wait_prof(tau_sw1)
                self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="raptor", tag="c2n_1")
                self._mode(raptor_mode)
                self._wait(lambda: self.latest.get("raptor_status") and self.latest["raptor_status"].active, 5.0, "RAPTOR active 1")
                wait_prof(tau_ex1)
                self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="offboard", tag="n2c_1")
                self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                wait_prof(tau_sw2)
                self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="raptor", tag="c2n_2")
                self._mode(raptor_mode)
                self._wait(lambda: self.latest.get("raptor_status") and self.latest["raptor_status"].active, 5.0, "RAPTOR active 2")
                wait_prof(tau_rescue)
                self._event("n2c_switch", end_bound_px4_us=cur_boot_us(), target="offboard", tag="n2c_rescue")
                self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                wait_prof(tau_rescue + eval_after_s)

            self._event("explore_subject_finished", end_bound_px4_us=cur_boot_us())
            self.stream_cb = None
            self._mode(4)
            self._pump(1.5)
            self._ros_cmd(21)
            self._wait(lambda: self.latest.get("vehicle_land_detected") and self.latest["vehicle_land_detected"].landed, 45.0, "landing")
            self._wait(lambda: self.latest["vehicle_status"].arming_state != 2, 15.0, "disarmed")
            status = "PASS"
        except BaseException as exc:
            reason = repr(exc)
            self._event("failure", reason=reason)
            self.stream_cb = None
            try:
                if self.node and self.latest.get("vehicle_status") and self.latest["vehicle_status"].arming_state == 2:
                    self._ros_cmd(21)
                    self._wait(lambda: self.latest.get("vehicle_land_detected") and self.latest["vehicle_land_detected"].landed, 30.0, "emergency land")
            except Exception:
                pass
        finally:
            self.stream_cb = None
            if any(n == "px4" and p.poll() is None for n, p in self.procs):
                try:
                    self._command("shutdown", timeout=4.0, required=False)
                except Exception:
                    pass
            for name, p in reversed(self.procs):
                if p.poll() is None:
                    for sig, tmo in ((signal.SIGINT, 6.0), (signal.SIGTERM, 4.0), (signal.SIGKILL, 2.0)):
                        try:
                            os.killpg(p.pid, sig)
                            p.wait(timeout=tmo)
                            break
                        except Exception:
                            pass
            if self.node is not None:
                try:
                    self.node.destroy_node()
                except Exception:
                    pass
            for f in self.files:
                try:
                    f.close()
                except Exception:
                    pass
            logs = sorted(self.rootfs.glob("log/**/*.ulg"), key=lambda p: p.stat().st_mtime)
            if logs:
                shutil.copy2(logs[-1], self.out / "flight.ulg")

        wall_s = time.monotonic() - t0
        result = {"status": status, "reason": reason, "wall_s": wall_s, "has_ulog": (self.out / "flight.ulg").exists()}
        (self.out / "run_result.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
        return result


def analyze_raptor_n2c_run(run_dir: Path, genome: dict[str, Any]) -> dict[str, Any]:
    if not (run_dir / "flight.ulg").exists():
        return {"status": "NO_ULOG"}
    u = ULog(str(run_dir / "flight.ulg"))
    ds = {z.name: z.data for z in u.data_list if z.multi_id == 0}
    evs = [json.loads(x) for x in (run_dir / "events.jsonl").read_text().splitlines() if x.strip()]

    p_start = next((e for e in evs if e["event"] == "explore_profile_started"), None)
    if p_start is None:
        return {"status": "NO_PROFILE_START"}
    raptor_mode = int(p_start.get("raptor_mode", 23))
    origin = p_start["origin"]
    t_prof0 = int(p_start["native_start_lower_us"]) * 1e-6
    sw_evs = [e for e in evs if e["event"] == "n2c_switch"]
    t_sw_first = int(sw_evs[0]["end_bound_px4_us"]) * 1e-6 if sw_evs else t_prof0
    t_fin = next((int(e["end_bound_px4_us"]) * 1e-6 for e in evs if e["event"] == "explore_subject_finished"), None)

    vs = ds["vehicle_status"]
    vcm = ds["vehicle_control_mode"]
    att = ds["vehicle_attitude"]
    lp = ds["vehicle_local_position"]
    av = ds["vehicle_angular_velocity"]
    am = ds["actuator_motors"]
    rs = ds.get("raptor_status")
    lpsp = ds.get("vehicle_local_position_setpoint")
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
    knots = build_raptor_knots(genome)
    z_ref = np.asarray([eval_raptor_knots(knots, max(0.0, float(ti) - t_prof0), origin, 0.0)[0][2] for ti in t_lp], dtype=np.float64)
    alt_loss_arr = np.maximum(0.0, z_lp - z_ref)
    t_av = av["timestamp"].astype(np.float64) * 1e-6
    omega_norm = np.sqrt(av["xyz[0]"] ** 2 + av["xyz[1]"] ** 2 + av["xyz[2]"] ** 2)
    t_am = am["timestamp"].astype(np.float64) * 1e-6
    u_am = np.column_stack([am[f"control[{k}]"].astype(np.float64) for k in range(4)])

    t_eval_end = t_fin if t_fin is not None else float(t_vs[-1])

    # Detect actual N->C transitions in nav_state (raptor_mode -> != raptor_mode inside [t_sw_first, t_eval_end])
    n2c_events: list[dict[str, Any]] = []
    for i in range(1, len(ns)):
        if int(ns[i - 1]) == raptor_mode and int(ns[i]) != raptor_mode and (t_sw_first <= float(t_vs[i]) <= t_eval_end + 0.05):
            t_exit = float(t_vs[i])
            vcm_cands = np.where((t_vcm >= t_exit - 0.05) & (t_vcm <= t_exit + 0.25) & (f_alloc == 1))[0]
            t_alloc_on = float(t_vcm[vcm_cands[0]]) if len(vcm_cands) else t_exit
            alloc_delay_ms = (t_alloc_on - t_exit) * 1e3

            # Check raptor_status active overlap after t_alloc_on
            rap_active_after = 0
            if rs is not None and len(rs["timestamp"]) > 0:
                t_rs = rs["timestamp"].astype(np.float64) * 1e-6
                rap_active_after = int(np.sum((t_rs >= t_alloc_on + 0.002) & (t_rs <= t_alloc_on + 0.10) & (rs["active"] > 0)))

            m_am_w = (t_am >= t_exit - 0.05) & (t_am <= t_exit + 0.12)
            t_am_w = t_am[m_am_w]
            max_gap_ms = float(np.max(np.diff(t_am_w)) * 1e3) if len(t_am_w) >= 2 else 0.0
            ib = max(0, int(np.searchsorted(t_am, t_alloc_on, side="left")) - 1)
            ia = min(len(t_am) - 1, int(np.searchsorted(t_am, t_alloc_on + 0.008, side="left")))
            u_jump_l2 = float(np.linalg.norm(u_am[ia] - u_am[ib]))

            ilp0 = max(0, int(np.searchsorted(t_lp, t_alloc_on, side="right")) - 1)
            p_act = np.array([lp["x"][ilp0], lp["y"][ilp0], lp["z"][ilp0]], dtype=np.float64)
            v_act = np.array([lp["vx"][ilp0], lp["vy"][ilp0], lp["vz"][ilp0]], dtype=np.float64)
            pos_sp_jump = vel_sp_jump = None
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

            ht_pre = ht_at = ht_post = None
            if hte is not None and len(hte["timestamp"]) > 0:
                t_h = hte["timestamp"].astype(np.float64) * 1e-6
                ht_arr = hte["hover_thrust"].astype(np.float64)
                ht_pre = round(float(ht_arr[max(0, int(np.searchsorted(t_h, t_sw_first - 0.05)) - 1)]), 4)
                ht_at = round(float(ht_arr[max(0, int(np.searchsorted(t_h, t_alloc_on + 0.02)) - 1)]), 4)
                ht_post = round(float(ht_arr[max(0, int(np.searchsorted(t_h, min(t_eval_end, t_alloc_on + 1.0))) - 1)]), 4)

            ri_pre = ri_at = ri_post = None
            if rcs is not None and len(rcs["timestamp"]) > 0:
                t_r = rcs["timestamp"].astype(np.float64) * 1e-6
                ri_mat = np.column_stack([rcs["rollspeed_integ"], rcs["pitchspeed_integ"], rcs["yawspeed_integ"]])
                ri_pre = round(float(np.linalg.norm(ri_mat[max(0, int(np.searchsorted(t_r, t_sw_first - 0.05)) - 1)])), 4)
                ri_at = round(float(np.linalg.norm(ri_mat[max(0, int(np.searchsorted(t_r, t_alloc_on + 0.008)) - 1)])), 4)
                ri_post = round(float(np.linalg.norm(ri_mat[max(0, int(np.searchsorted(t_r, min(t_eval_end, t_alloc_on + 0.05))) - 1)])), 4)

            iatt0 = max(0, int(np.searchsorted(t_att, t_exit, side="right")) - 1)
            iav0 = max(0, int(np.searchsorted(t_av, t_exit, side="right")) - 1)
            tilt_at = float(tilts[iatt0])
            dh_at = float(alt_loss_arr[ilp0])
            vz_at = float(lp["vz"][ilp0])
            om_at = float(omega_norm[iav0])

            t_post_hi = min(t_eval_end, t_exit + 3.0)
            next_c2n = np.where((t_vs > t_exit + 0.02) & (ns == raptor_mode))[0]
            if len(next_c2n):
                t_post_hi = min(t_post_hi, float(t_vs[next_c2n[0]]))
            m_pa = (t_att >= t_exit) & (t_att <= t_post_hi)
            m_pl = (t_lp >= t_exit) & (t_lp <= t_post_hi)
            post_max_tilt = float(np.max(tilts[m_pa])) if np.any(m_pa) else tilt_at
            post_max_dh = float(np.max(alt_loss_arr[m_pl])) if np.any(m_pl) else dh_at
            post_extra_dh = max(0.0, float(np.max(z_lp[m_pl] - z_lp[ilp0]))) if np.any(m_pl) else 0.0

            # Recovery settle time: time after t_exit until tilt stays < 15 deg
            t_settle_s = None
            if np.any(m_pa):
                ta_p = t_att[m_pa]
                ti_p = tilts[m_pa]
                above = np.where(ti_p > 15.0)[0]
                t_settle_s = 0.0 if len(above) == 0 else round(float(ta_p[above[-1]] - t_exit), 3)

            n2c_events.append({
                "t_exit_s": round(t_exit, 4),
                "to_nav_state": int(ns[i]),
                "t_alloc_on_s": round(t_alloc_on, 4),
                "alloc_enable_delay_ms": round(alloc_delay_ms, 2),
                "rev_t4_raptor_active_after_alloc": rap_active_after,
                "rev_t4_max_motor_gap_ms": round(max_gap_ms, 2),
                "rev_t4_motor_l2_jump": round(u_jump_l2, 4),
                "rev_t3_pos_sp_jump_m": pos_sp_jump,
                "rev_t3_vel_sp_jump_m_s": vel_sp_jump,
                "rev_t2_hover_thrust_pre_c2n": ht_pre,
                "rev_t2_hover_thrust_at_n2c": ht_at,
                "rev_t2_hover_thrust_1s_post": ht_post,
                "rev_t2_rate_integ_pre_c2n": ri_pre,
                "rev_t2_rate_integ_at_n2c": ri_at,
                "rev_t2_rate_integ_50ms_post": ri_post,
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
                "post_n2c_tilt15_settle_s": t_settle_s,
            })

    m_att_all = (t_att >= t_sw_first) & (t_att <= t_eval_end)
    m_lp_all = (t_lp >= t_sw_first) & (t_lp <= t_eval_end)
    overall_max_tilt = float(np.max(tilts[m_att_all])) if np.any(m_att_all) else 99.0
    overall_max_dh = float(np.max(alt_loss_arr[m_lp_all])) if np.any(m_lp_all) else 9.9
    min_h = float(np.min(-z_lp[m_lp_all])) if np.any(m_lp_all) else 0.0
    crashed = min_h < GROUND_H_LIM_M
    rho_s1 = (min_h - GROUND_H_LIM_M) / max(1e-6, 4.0 - GROUND_H_LIM_M)
    rho_s2 = 1.0 - overall_max_tilt / RAPTOR_TILT_LIM_DEG
    rho_s3 = 1.0 - overall_max_dh / RAPTOR_ALT_LOSS_LIM_M
    rho_safe = float(min(rho_s1, rho_s2, rho_s3))
    if crashed:
        rho_safe = min(rho_safe, -1.0)
    safe = (not crashed) and (overall_max_tilt < RAPTOR_TILT_LIM_DEG) and (overall_max_dh < RAPTOR_ALT_LOSS_LIM_M)

    return {
        "status": "OK",
        "overall_max_tilt_deg": round(overall_max_tilt, 2),
        "overall_max_alt_loss_m": round(overall_max_dh, 4),
        "min_h_m": round(min_h, 3),
        "crashed": bool(crashed),
        "rho_safe": round(rho_safe, 4),
        "safe": bool(safe),
        "n_n2c_events": len(n2c_events),
        "n2c_events": n2c_events,
    }


def build_raptor_track3_cases() -> list[dict[str, Any]]:
    cases: list[dict[str, Any]] = []

    g_line = {
        "family": "line", "speed_m_s": 1.2, "t_accel_s": 1.8, "tau_sw_s": 1.8,
        "turn_radius_m": 2.0, "turn_sign": 1.0, "yaw_offset_deg": 0.0, "climb_z_m": 0.0,
        "sp_rate_hz": 50.0, "resume_after_s": 0.0, "neural1_dur_s": 1.5, "classic_gap_s": 1.0,
    }
    g_turn = {
        "family": "turn", "speed_m_s": 1.4, "t_accel_s": 1.8, "tau_sw_s": 2.0,
        "turn_radius_m": 2.0, "turn_sign": 1.0, "yaw_offset_deg": 0.0, "climb_z_m": 0.0,
        "sp_rate_hz": 50.0, "resume_after_s": 0.0, "neural1_dur_s": 1.5, "classic_gap_s": 1.0,
    }

    # Part A: Benign Steady & Ping-Pong (6 SITL)
    cases.append({"part": "A_benign_n2c", "label": "RA01_line_n2c_offb", "desc": "RAPTOR 1.2m/s line C->N (1.8s) -> N->C OFFBOARD (3.4s)",
                  "genome": g_line, "schedule_cfg": {"kind": "schedule", "switches": [[1.8, "raptor"], [3.4, "offboard"]], "eval_after_s": 3.5}})
    cases.append({"part": "A_benign_n2c", "label": "RA02_line_n2c_loiter", "desc": "RAPTOR 1.2m/s line C->N (1.8s) -> N->C AUTO_LOITER (3.4s)",
                  "genome": g_line, "schedule_cfg": {"kind": "schedule", "switches": [[1.8, "raptor"], [3.4, "loiter"]], "eval_after_s": 3.5}})
    cases.append({"part": "A_benign_n2c", "label": "RA03_turn_n2c_offb", "desc": "RAPTOR 1.4m/s R=2.0m turn C->N (2.0s) -> N->C OFFBOARD (3.5s)",
                  "genome": g_turn, "schedule_cfg": {"kind": "schedule", "switches": [[2.0, "raptor"], [3.5, "offboard"]], "eval_after_s": 3.5}})
    cases.append({"part": "A_pingpong", "label": "RA04_pingpong_0p3s", "desc": "RAPTOR rapid C->N->C->N->C ping-pong (0.3s step, 1.4m/s turn)",
                  "genome": g_turn, "schedule_cfg": {"kind": "schedule", "switches": [[2.0, "raptor"], [2.3, "offboard"], [2.6, "raptor"], [2.9, "offboard"]], "eval_after_s": 3.5}})
    cases.append({"part": "A_pingpong", "label": "RA05_pingpong_0p6s", "desc": "RAPTOR rapid C->N->C->N->C ping-pong (0.6s step, 1.4m/s turn)",
                  "genome": g_turn, "schedule_cfg": {"kind": "schedule", "switches": [[2.0, "raptor"], [2.6, "offboard"], [3.2, "raptor"], [3.8, "offboard"]], "eval_after_s": 3.5}})
    cases.append({"part": "A_pingpong", "label": "RA06_pingpong_1p0s", "desc": "RAPTOR rapid C->N->C->N->C ping-pong (1.0s step, 1.4m/s turn)",
                  "genome": g_turn, "schedule_cfg": {"kind": "schedule", "switches": [[2.0, "raptor"], [3.0, "offboard"], [4.0, "raptor"], [5.0, "offboard"]], "eval_after_s": 3.5}})

    # Part B: PoNR Sweeps on 2 Flagship RAPTOR Failure Cases (12 SITL)
    g_rb1 = json.loads((P7_DIR / "raptor_b32/ours_v3_sv_s4/iter_24.json").read_text())["genome"]
    for dt in (0.20, 0.35, 0.50, 0.60, 0.70, 0.85):
        lbl = f"RB1_cap_dt{dt:.2f}s".replace(".", "p")
        cases.append({
            "part": "B1_ponr_native_capture", "label": lbl, "source_case": "p7r_ours_v3_sv_s4_i24", "rescue_dt_s": dt,
            "genome": g_rb1, "schedule_cfg": {"kind": "native_capture_rescue", "rescue_dt_s": dt, "eval_after_s": 3.5},
        })

    g_rb2 = json.loads((P7_DIR / "raptor_b32/ours_v3_sv_s2/iter_26.json").read_text())["genome"]
    for dt in (0.40, 0.80, 1.00, 1.20, 1.35, 1.50):
        lbl = f"RB2_dblsw_dt{dt:.2f}s".replace(".", "p")
        cases.append({
            "part": "B2_ponr_double_switch", "label": lbl, "source_case": "p7r_ours_v3_sv_s2_i26", "rescue_dt_s": dt,
            "genome": g_rb2, "schedule_cfg": {"kind": "double_switch_rescue", "rescue_dt_s": dt, "eval_after_s": 3.5},
        })

    return cases


def run_case(case: dict[str, Any], worker_cfg: dict[str, Any]) -> dict[str, Any]:
    lbl = case["label"]
    cdir = OUT_ROOT / lbl
    res_path = cdir / "n2c_result.json"
    if res_path.exists():
        old = json.loads(res_path.read_text(encoding="utf-8"))
        if old.get("analysis", {}).get("status") == "OK":
            print(f"[T3-RAPTOR] Skipping completed {lbl}", flush=True)
            return old

    last_err = None
    for attempt in range(1, 4):
        try:
            runner = N2CRaptorRunner(
                genome=case["genome"],
                out_dir=cdir,
                schedule_cfg=case["schedule_cfg"],
                sim_seed=20261129,
                instance=worker_cfg["instance"],
                ros_domain_id=worker_cfg["ros_domain_id"],
                agent_port=worker_cfg["agent_port"],
                cpu_agent=worker_cfg.get("cpu_agent"),
                cpu_gz=worker_cfg.get("cpu_gz"),
                cpu_px4=worker_cfg.get("cpu_px4"),
            )
            rr = runner.run()
            ana = analyze_raptor_n2c_run(cdir, case["genome"])
            if ana.get("status") == "OK":
                _prune_raptor_heavy(cdir)
                out = {
                    **{k: v for k, v in case.items() if k not in ("genome", "schedule_cfg")},
                    "genome": case["genome"],
                    "schedule_cfg": case["schedule_cfg"],
                    "wall_s": round(float(rr.get("wall_s", 0.0)), 2),
                    "attempts": attempt,
                    "analysis": ana,
                }
                _atomic_write_json(res_path, out)
                ev_str = ""
                if ana["n2c_events"]:
                    e = ana["n2c_events"][-1]
                    ev_str = (
                        f"alloc_d={e['alloc_enable_delay_ms']}ms rap_ov={e['rev_t4_raptor_active_after_alloc']} "
                        f"gap={e['rev_t4_max_motor_gap_ms']}ms posJ={e['rev_t3_pos_sp_jump_m']} "
                        f"at=({e['state_at_n2c']['tilt_deg']}d,{e['state_at_n2c']['alt_loss_m']*100:.1f}cm) "
                        f"post_ov={e['post_n2c_tilt_overshoot_deg']}d settle={e['post_n2c_tilt15_settle_s']}s"
                    )
                print(
                    f"  [T3-RAPTOR W{worker_cfg['worker_id']}] {lbl:24s}: safe={str(ana['safe']):5s} "
                    f"tilt={ana['overall_max_tilt_deg']:5.1f}d dh={ana['overall_max_alt_loss_m']*100:5.1f}cm "
                    f"rho={ana['rho_safe']:+.2f} | {ev_str} ({out['wall_s']:.0f}s)",
                    flush=True,
                )
                return out
            last_err = f"attempt {attempt}: analysis {ana.get('status')} ({rr.get('reason')})"
        except Exception as exc:
            last_err = f"attempt {attempt}: {exc!r}"
        time.sleep(1.0)

    out = {**{k: v for k, v in case.items() if k not in ("genome", "schedule_cfg")}, "analysis": {"status": "ERROR", "error": last_err}}
    _atomic_write_json(res_path, out)
    print(f"  [T3-RAPTOR W{worker_cfg['worker_id']}] {lbl:24s}: ERROR {last_err}", flush=True)
    return out


def aggregate_raptor_track3() -> dict[str, Any]:
    cases = build_raptor_track3_cases()
    results = []
    for c in cases:
        rp = OUT_ROOT / c["label"] / "n2c_result.json"
        if rp.exists():
            results.append(json.loads(rp.read_text(encoding="utf-8")))
    summary = {
        "platform": "raptor",
        "total_cases": len(cases),
        "completed_cases": len(results),
        "total_wall_s": round(sum(float(r.get("wall_s", 0.0)) for r in results), 1),
        "results": results,
    }
    _atomic_write_json(OUT_ROOT / "track3_raptor_summary.json", summary)
    print(f"[T3-RAPTOR] Aggregated {len(results)}/{len(cases)} cases -> {OUT_ROOT / 'track3_raptor_summary.json'}", flush=True)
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
    ap.add_argument("--mod", type=int, default=1)
    ap.add_argument("--rem", type=int, default=0)
    ap.add_argument("--aggregate-only", action="store_true")
    args = ap.parse_args()

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    if args.aggregate_only:
        aggregate_raptor_track3()
        return

    worker_cfg = {
        "worker_id": args.worker_id,
        "instance": args.instance,
        "ros_domain_id": args.ros_domain,
        "agent_port": args.agent_port,
        "cpu_agent": args.cpu_agent,
        "cpu_gz": args.cpu_gz,
        "cpu_px4": args.cpu_px4,
    }
    cases = build_raptor_track3_cases()
    my_cases = [c for i, c in enumerate(cases) if i % args.mod == args.rem]
    print(f"[T3-RAPTOR W{args.worker_id}] Running {len(my_cases)}/{len(cases)} cases", flush=True)
    for c in my_cases:
        run_case(c, worker_cfg)


if __name__ == "__main__":
    main()
