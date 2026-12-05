#!/usr/bin/env python3
"""
Clean-room black-box twin-pair SITL runner for PX4 official `mc_nn_control` (`vanilla/px4`).

- Uses 100% unmodified upstream PX4 binary (`bins/vanilla/px4`, commit f364b94f0881).
- Uses standard Gazebo `x500` motor model (`gz-sim-multicopter-motor-model-system`, ZERO motor relay).
- Applies external IN-3 steady wind + transient raised-cosine gust (`libPx4EnvWindPlugin.so`)
  and IN-4 payload mass / CoG offset / thrust sag (`motorConstant * (1 - sag)`).
- Runs matched-prefix twin pair (`classic_keep` + `mcnn_takeover`) with exact 18.0 s sim-clock maneuver start,
  extracts compressed `.npz` + `pair_summary.json`, and IMMEDIATELY deletes `rootfs` / raw `.ulg` / temp dirs.

Invoke with MCNN venv python:
  /home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/venv/bin/python
"""

from __future__ import annotations

import json
import math
import os
import shutil
import signal
import struct
import subprocess
import time
import uuid
from pathlib import Path
from typing import Any

from pymavlink import mavutil
import zenoh

from common_env import (
    DEFAULT_WIND_DRAG_QUAD,
    MANEUVER_START_SIM_S,
    MCNN_ETC_DIR,
    MCNN_PX4_DIR,
    MCNN_VANILLA_BIN,
    NOMINAL_ALT_M,
    PLUGIN_BUILD_DIR,
    WIND_RAMP_DUR_S,
    WIND_RAMP_START_S,
    eval_3d_trajectory,
    generate_env_world_sdf,
    generate_env_x500_model_dir,
    scenario_schedule,
    scenario_wind_vectors,
    sha256_file,
)
from oracle_and_extract import extract_and_evaluate_pair

# Exact RIHS01 Zenoh key expressions for official PX4 f364b94f0881
KEY_OFFBOARD_CTRL = (
    "0/fmu/in/offboard_control_mode/"
    "px4_msgs::msg::dds_::OffboardControlMode_/"
    "RIHS01_e87463f252f320d2f197d1feadd643b8645e5ef53a2b158dccfdf11372e00f9f"
)
KEY_TRAJ_SP = (
    "0/fmu/in/trajectory_setpoint/"
    "px4_msgs::msg::dds_::TrajectorySetpoint_/"
    "RIHS01_9a7deb0cb7db5e52b441169a284b90188c4efdf06b302d55cb1db33ca0358c1a"
)

LOGGER_TOPICS = """actuator_motors 0 0
vehicle_local_position 0 0
vehicle_attitude 0 0
vehicle_angular_velocity 0 0
vehicle_status 0 0
vehicle_control_mode 0 0
trajectory_setpoint 0 0
vehicle_land_detected 0 0
failsafe_flags 0 0
hover_thrust_estimate 0 0
"""

PX4_MAIN_AUTO = 4
PX4_MAIN_OFFBOARD = 6
PX4_SUB_EXTERNAL1 = 11

# Globally frozen calibrated parameters (OUT-2 compliant: never modified during tests)
CALIBRATED_PARAMS: dict[str, int | float] = {
    "MC_NN_EN": 1,
    "MC_NN_MANL_CTRL": 0,
    "MC_NN_MIN_RPM": 1000,
    "MC_NN_MAX_RPM": 22000,
    "MC_NN_THRST_COEF": 1.5,
    "THR_MDL_FAC": 0.8,
    "SDLOG_MODE": 1,
    "SDLOG_PROFILE": 1,
    "COM_RCL_EXCEPT": 4,
    "NAV_DLL_ACT": 0,
    "COM_OF_LOSS_T": 2.0,
    "COM_ARM_WO_GPS": 0,
}

# Out-of-the-box native default parameters (for the 1 requested smoke baseline pair)
DEFAULT_OOB_PARAMS: dict[str, int | float] = {
    "MC_NN_EN": 1,
    "MC_NN_MANL_CTRL": 0,
    "MC_NN_MIN_RPM": 1000,
    "MC_NN_MAX_RPM": 22000,
    "MC_NN_THRST_COEF": 1.2,
    "THR_MDL_FAC": 0.8,
    "SDLOG_MODE": 1,
    "SDLOG_PROFILE": 1,
    "COM_RCL_EXCEPT": 4,
    "NAV_DLL_ACT": 0,
    "COM_OF_LOSS_T": 2.0,
    "COM_ARM_WO_GPS": 0,
}


def _pack_ocm(timestamp_us: int, pos: bool = True, vel: bool = True, acc: bool = True) -> bytes:
    return b"\x00\x01\x00\x00" + struct.pack("<Q7B", timestamp_us, int(pos), int(vel), int(acc), 0, 0, 0, 0)


def _pack_sp(
    timestamp_us: int,
    pos: tuple[float, float, float],
    vel: tuple[float, float, float],
    acc: tuple[float, float, float],
    yaw: float,
    yawspeed: float = math.nan,
) -> bytes:
    return b"\x00\x01\x00\x00" + struct.pack(
        "<Q14f",
        timestamp_us,
        pos[0], pos[1], pos[2],
        vel[0], vel[1], vel[2],
        acc[0], acc[1], acc[2],
        math.nan, math.nan, math.nan,
        yaw, yawspeed,
    )


def _kill_proc_tree(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    for sig, wait_s in [(signal.SIGINT, 4.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)]:
        try:
            os.killpg(os.getpgid(proc.pid), sig)
        except Exception:
            try:
                proc.send_signal(sig)
            except Exception:
                pass
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait_s:
            if proc.poll() is not None:
                return
            time.sleep(0.05)


class SingleMcnnRun:
    def __init__(
        self,
        scenario: dict[str, Any],
        arm: str,  # "classic_keep" | "mcnn_takeover"
        work_dir: Path,
        instance: int = 1,
        params_override: dict[str, int | float] | None = None,
        cpu_set: str | None = None,
        save_wind_log: bool = False,
    ):
        self.sc = scenario
        self.arm = arm
        self.work_dir = work_dir.resolve()
        self.instance = int(instance)
        self.zenoh_port = 7447 + self.instance
        self.mav_port = 14540 + self.instance
        self.cpu_set = cpu_set
        self.save_wind_log = save_wind_log
        self.params = dict(CALIBRATED_PARAMS)
        if params_override:
            self.params.update(params_override)

        self.gz_proc: subprocess.Popen | None = None
        self.px4_proc: subprocess.Popen | None = None
        self.zenoh_session: Any = None
        self.pub_ocm: Any = None
        self.pub_sp: Any = None
        self.mav: Any = None
        self.files: list[Any] = []

    def _setup_fs_and_sdf(self) -> tuple[Path, Path]:
        if self.work_dir.exists():
            shutil.rmtree(self.work_dir)
        self.work_dir.mkdir(parents=True, exist_ok=True)
        for rel in ["fs/etc/logging", "fs/microsd/etc/logging"]:
            d = self.work_dir / rel
            d.mkdir(parents=True, exist_ok=True)
            (d / "logger_topics.txt").write_text(LOGGER_TOPICS, encoding="utf-8")

        zdir = self.work_dir / "fs/zenoh"
        zdir.mkdir(parents=True, exist_ok=True)
        (zdir / "net.txt").write_text(f"client;tcp/127.0.0.1:{self.zenoh_port}\n", encoding="utf-8")
        (zdir / "pub.csv").write_text("", encoding="utf-8")
        (zdir / "sub.csv").write_text(
            "/fmu/in/offboard_control_mode;offboard_control_mode;0\n"
            "/fmu/in/trajectory_setpoint;trajectory_setpoint;0\n",
            encoding="utf-8",
        )

        wind_enu, gust_enu, gust_start_s, gust_dur_s = scenario_wind_vectors(self.sc)
        models_dir = self.work_dir / "models"
        wlog = (self.work_dir / "wind_log.csv") if self.save_wind_log else None
        generate_env_x500_model_dir(
            px4_dir=MCNN_PX4_DIR,
            out_models_root=models_dir,
            model_dir_name="x500_env",
            thrust_sag=float(self.sc.get("thrust_sag", 0.0)),
            payload_mass_kg=float(self.sc.get("payload_mass_kg", 0.0)),
            payload_offset_xyz=(
                float(self.sc.get("cog_x_m", 0.0)),
                float(self.sc.get("cog_y_m", 0.0)),
                0.0,
            ),
            wind_enu=wind_enu,
            wind_drag_quad=float(self.sc.get("wind_drag_quad", DEFAULT_WIND_DRAG_QUAD)),
            wind_ramp_start_s=WIND_RAMP_START_S,
            wind_ramp_dur_s=WIND_RAMP_DUR_S,
            gust_enu=gust_enu,
            gust_start_s=gust_start_s,
            gust_dur_s=gust_dur_s,
            wind_log_path=wlog,
        )
        world_sdf = generate_env_world_sdf(
            px4_dir=MCNN_PX4_DIR,
            out_path=self.work_dir / "stage1_world.sdf",
            world_name="stage1_world",
            include_model_dir="x500_env",
            include_model_instance="x500_env_0",
        )
        return world_sdf, models_dir

    def _start_zenoh(self) -> None:
        cfg = zenoh.Config()
        cfg.insert_json5("mode", json.dumps("router"))
        cfg.insert_json5("listen/endpoints", json.dumps([f"tcp/127.0.0.1:{self.zenoh_port}"]))
        cfg.insert_json5("scouting/multicast/enabled", "false")
        self.zenoh_session = zenoh.open(cfg)
        self.pub_ocm = self.zenoh_session.declare_publisher(KEY_OFFBOARD_CTRL)
        self.pub_sp = self.zenoh_session.declare_publisher(KEY_TRAJ_SP)

    def _start_gz(self, world_sdf: Path, models_dir: Path) -> None:
        seed = int(self.sc.get("sim_seed", 42))
        env = os.environ.copy()
        env["GZ_IP"] = "127.0.0.1"
        env["GZ_CONFIG_PATH"] = "/usr/share/gz"
        env["GZ_SIM_SERVER_CONFIG_PATH"] = str(MCNN_PX4_DIR / "src/modules/simulation/gz_bridge/server.config")
        env["GZ_SIM_RESOURCE_PATH"] = ":".join(
            [
                str(models_dir),
                str(MCNN_PX4_DIR / "Tools/simulation/gz/models"),
                str(MCNN_PX4_DIR / "Tools/simulation/gz/worlds"),
            ]
        )
        env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = ":".join(
            [
                str(PLUGIN_BUILD_DIR),
                str(MCNN_PX4_DIR / "build/px4_sitl_mcnn_vanilla/src/modules/simulation/gz_plugins"),
            ]
        )
        env["GZ_PARTITION"] = f"s1_mcnn_i{self.instance}_{uuid.uuid4().hex[:8]}"
        self.gz_partition = env["GZ_PARTITION"]

        cmd = ["gz", "sim", "-s", "-r", "--seed", str(seed), str(world_sdf)]
        if self.cpu_set:
            cmd = ["taskset", "-c", self.cpu_set] + cmd
        gz_log = (self.work_dir / "gz.log").open("w", encoding="utf-8")
        self.files.append(gz_log)
        self.gz_proc = subprocess.Popen(
            cmd, cwd=str(self.work_dir), env=env, stdout=gz_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid
        )
        t0 = time.monotonic()
        while time.monotonic() - t0 < 30.0:
            r = subprocess.run(
                ["gz", "service", "-i", "--service", "/world/stage1_world/scene/info"],
                env=env, capture_output=True, text=True,
            )
            if "Service providers" in r.stdout:
                return
            time.sleep(0.25)
        raise RuntimeError("MCNN Gazebo world did not become ready in time")

    def _start_px4(self) -> None:
        env = os.environ.copy()
        env["PATH"] = f"{MCNN_VANILLA_BIN.parent}:{env.get('PATH', '')}"
        env["GZ_IP"] = "127.0.0.1"
        env["GZ_CONFIG_PATH"] = "/usr/share/gz"
        env["GZ_PARTITION"] = self.gz_partition
        env["PX4_SYS_AUTOSTART"] = "4001"
        env["PX4_GZ_STANDALONE"] = "1"
        env["PX4_GZ_WORLD"] = "stage1_world"
        env["PX4_GZ_MODEL_NAME"] = "x500_env_0"
        env["PX4_ROS2_MIDDLEWARE"] = "zenoh"
        env["HEADLESS"] = "1"
        # Pass frozen parameters in env at boot so initial_parameters & startup init match 100%
        for pk in ("MC_NN_EN", "MC_NN_MANL_CTRL", "MC_NN_MIN_RPM", "MC_NN_MAX_RPM", "MC_NN_THRST_COEF", "THR_MDL_FAC"):
            if pk in self.params:
                env[f"PX4_PARAM_{pk}"] = str(self.params[pk])

        cmd = [str(MCNN_VANILLA_BIN), "-d", "-i", str(self.instance), "-w", str(self.work_dir), str(MCNN_ETC_DIR)]
        if self.cpu_set:
            cmd = ["taskset", "-c", self.cpu_set] + cmd
        px4_log = (self.work_dir / "px4.log").open("w", encoding="utf-8")
        self.files.append(px4_log)
        self.px4_proc = subprocess.Popen(
            cmd, cwd=str(self.work_dir), env=env, stdin=subprocess.DEVNULL,
            stdout=px4_log, stderr=subprocess.STDOUT, preexec_fn=os.setsid,
        )

    def _connect_mav(self) -> None:
        self.mav = mavutil.mavlink_connection(f"udpin:127.0.0.1:{self.mav_port}")
        if self.mav.wait_heartbeat(timeout=35.0) is None:
            raise RuntimeError(f"No MAVLink heartbeat on port {self.mav_port}")
        for msg_id, interval_us in [(32, 4000), (30, 10000)]:
            self.mav.mav.command_long_send(
                self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, interval_us, 0, 0, 0, 0, 0,
            )

    def _set_param(self, name: str, val: int | float) -> None:
        is_int = isinstance(val, int) and not isinstance(val, bool)
        if is_int:
            ptype = mavutil.mavlink.MAV_PARAM_TYPE_INT32
            packed = struct.unpack("<f", struct.pack("<i", int(val)))[0]
        else:
            ptype = mavutil.mavlink.MAV_PARAM_TYPE_REAL32
            packed = float(val)
        for _ in range(5):
            self.mav.mav.param_set_send(
                self.mav.target_system, self.mav.target_component, name.encode("ascii"), packed, ptype
            )
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.0:
                msg = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
                if msg and msg.param_id.rstrip("\x00") == name:
                    return
        raise RuntimeError(f"Failed to set param {name}={val}")

    def _cmd_long(self, cmd: int, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component, cmd, 0,
            float(p1), float(p2), float(p3), float(p4), float(p5), float(p6), float(p7),
        )

    def _mode_offboard(self) -> None:
        self._cmd_long(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_MAIN_OFFBOARD, 0)

    def _mode_neural(self) -> None:
        self._cmd_long(mavutil.mavlink.MAV_CMD_DO_SET_MODE, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_MAIN_AUTO, PX4_SUB_EXTERNAL1)

    def _arm(self) -> None:
        self._cmd_long(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1, 0)

    def _pub_sp(self, pos, vel, acc, yaw, yawspeed=math.nan) -> None:
        self.pub_ocm.put(_pack_ocm(0, True, True, True))
        self.pub_sp.put(_pack_sp(0, pos, vel, acc, yaw, yawspeed))

    def _drain_mav(self, state: dict[str, Any]) -> None:
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                break
            mt = msg.get_type()
            if mt == "LOCAL_POSITION_NED":
                state["sim_ms"] = int(msg.time_boot_ms)
                state["pos"] = (float(msg.x), float(msg.y), float(msg.z))
                state["vel"] = (float(msg.vx), float(msg.vy), float(msg.vz))
                state["have_lpos"] = True
            elif mt == "ATTITUDE":
                state["att"] = (float(msg.roll), float(msg.pitch), float(msg.yaw))
            elif mt == "HEARTBEAT":
                state["armed"] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                state["main_mode"] = (int(msg.custom_mode) >> 16) & 0xFF
                state["sub_mode"] = (int(msg.custom_mode) >> 24) & 0xFF

    def run(self) -> tuple[Path, dict[str, Any]]:
        events: dict[str, Any] = {
            "arm": self.arm,
            "origin_ned": [0.0, 0.0, -NOMINAL_ALT_M],
            "neural_nav_state": 23,
            "early_stop_reason": None,
        }
        t_wall0 = time.monotonic()
        try:
            world_sdf, models_dir = self._setup_fs_and_sdf()
            self._start_zenoh()
            self._start_gz(world_sdf, models_dir)
            self._start_px4()
            self._connect_mav()

            for k, v in self.params.items():
                self._set_param(k, v)

            state: dict[str, Any] = {
                "sim_ms": 0, "pos": (0.0, 0.0, 0.0), "vel": (0.0, 0.0, 0.0),
                "att": (0.0, 0.0, 0.0), "have_lpos": False, "armed": False,
                "main_mode": 0, "sub_mode": 0,
            }

            t_wait = time.monotonic()
            while time.monotonic() - t_wait < 25.0:
                self._drain_mav(state)
                if state["have_lpos"] and state["sim_ms"] >= 5000:
                    break
                time.sleep(0.005)
            if not state["have_lpos"]:
                raise RuntimeError("EKF2 LOCAL_POSITION_NED timeout")

            z0 = -NOMINAL_ALT_M
            t_man_target_ms = int(round(MANEUVER_START_SIM_S * 1000.0))
            yaw_init_rad = math.radians(float(self.sc.get("yaw_init_deg", 90.0)))

            # Takeoff & smooth yaw alignment (11.0-13.0 s) & steady-wind trim settle (13.5-18.0 s)
            last_pub_ms = -1
            last_offb_ms = -1
            last_arm_ms = -1
            while True:
                self._drain_mav(state)
                sim_ms = state["sim_ms"]
                if sim_ms != last_pub_ms:
                    if sim_ms < 11000:
                        yc = 0.0
                    elif sim_ms < 13000:
                        u_y = (sim_ms - 11000) / 2000.0
                        yc = yaw_init_rad * 0.5 * (1.0 - math.cos(math.pi * u_y))
                    else:
                        yc = yaw_init_rad
                    self._pub_sp((0.0, 0.0, z0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), yc)
                    last_pub_ms = sim_ms
                if sim_ms >= 7500 and state["main_mode"] != PX4_MAIN_OFFBOARD and sim_ms - last_offb_ms >= 500:
                    self._mode_offboard()
                    last_offb_ms = sim_ms
                if sim_ms >= 8000 and not state["armed"] and sim_ms - last_arm_ms >= 500:
                    self._arm()
                    last_arm_ms = sim_ms
                if state["armed"] and state["main_mode"] == PX4_MAIN_OFFBOARD and sim_ms >= t_man_target_ms:
                    break
                if sim_ms > t_man_target_ms + 12000 or (time.monotonic() - t_wall0) > 65.0:
                    raise RuntimeError(f"MCNN takeoff settle timeout: sim_ms={sim_ms}, armed={state['armed']}, mode={state['main_mode']}")
                time.sleep(0.002)

            t_man_start_ms = state["sim_ms"]
            events["t_maneuver_start_us"] = int(t_man_start_ms * 1000)

            # Execute continuous 3D maneuver & K=1 or K=2 switching schedule
            sched = scenario_schedule(self.sc)
            k_sw = int(sched["k_switches"])
            tau_sw1 = sched["tau_sw1_s"]
            tau_exit1 = sched["tau_exit1_s"]
            tau_sw2 = sched["tau_sw2_s"]
            tau_end = sched["tau_end_s"]

            stage = 0
            last_pub_ms = -1
            while True:
                self._drain_mav(state)
                sim_ms = state["sim_ms"]
                tau = (sim_ms - t_man_start_ms) * 1e-3

                if stage == 0 and tau >= tau_sw1:
                    if self.arm == "mcnn_takeover":
                        self._mode_neural()
                    events["t_sw1_cmd_us"] = int(sim_ms * 1000)
                    stage = 1
                elif k_sw == 2 and stage == 1 and tau >= tau_exit1:
                    if self.arm == "mcnn_takeover":
                        self._mode_offboard()
                    events["t_exit1_cmd_us"] = int(sim_ms * 1000)
                    stage = 2
                elif k_sw == 2 and stage == 2 and tau >= tau_sw2:
                    if self.arm == "mcnn_takeover":
                        self._mode_neural()
                    events["t_sw2_cmd_us"] = int(sim_ms * 1000)
                    stage = 3

                if sim_ms != last_pub_ms:
                    sp = eval_3d_trajectory(self.sc, tau, origin_ned=(0.0, 0.0, z0))
                    self._pub_sp(sp["pos"], sp["vel"], sp["acc"], sp["yaw"], sp["yawspeed"])
                    last_pub_ms = sim_ms

                # Hard crash abort checks only (lets full 6-DoF envelope play out cleanly!)
                r_xy = math.hypot(state["pos"][0], state["pos"][1])
                h_cur = -state["pos"][2]
                roll, pitch, _ = state["att"]
                c_tilt = max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch)))
                tilt_deg = math.degrees(math.acos(c_tilt))
                if not state["armed"]:
                    events["early_stop_reason"] = "disarmed"
                    break
                if h_cur <= 0.30:
                    events["early_stop_reason"] = f"ground_contact(h={h_cur:.2f}m)"
                    break
                if tilt_deg > 82.0:
                    events["early_stop_reason"] = f"flip(tilt={tilt_deg:.1f}deg)"
                    break
                if r_xy > 45.0 or h_cur > 12.0:
                    events["early_stop_reason"] = f"out_of_arena(r={r_xy:.1f}m,h={h_cur:.1f}m)"
                    break
                if tau >= tau_end:
                    break
                if (time.monotonic() - t_wall0) > 120.0:
                    raise RuntimeError("MCNN maneuver wall-clock timeout")
                time.sleep(0.002)

            events["t_subject_end_us"] = int(state["sim_ms"] * 1000)
            # Brief 0.25 s buffer settle so ULog captures trailing samples before clean SIGINT flush
            time.sleep(0.25)

        finally:
            _kill_proc_tree(self.px4_proc)
            _kill_proc_tree(self.gz_proc)
            if self.zenoh_session is not None:
                try:
                    self.zenoh_session.close()
                except Exception:
                    pass
            if self.mav is not None:
                try:
                    self.mav.close()
                except Exception:
                    pass
            for f in self.files:
                try:
                    f.close()
                except Exception:
                    pass

        events["wall_s"] = round(time.monotonic() - t_wall0, 2)
        ulogs = sorted(self.work_dir.rglob("*.ulg"), key=lambda p: p.stat().st_mtime)
        if not ulogs:
            raise RuntimeError(f"No ULog produced in {self.work_dir}")
        return ulogs[-1], events


def run_mcnn_twin_pair(
    scenario: dict[str, Any],
    out_dir: Path,
    instance: int = 1,
    params_override: dict[str, int | float] | None = None,
    cpu_set: str | None = None,
    keep_temp: bool = False,
    max_attempts: int = 2,
) -> dict[str, Any]:
    """Run matched-prefix (Keep-Classic, MCNN-Takeover) pair, extract .npz + JSON, and purge temp files."""
    pair_id = scenario["pair_id"]
    npz_path = out_dir / "npz" / f"{pair_id}.npz"
    json_path = out_dir / "json" / f"{pair_id}.json"
    tmp_root = out_dir / "_tmp" / f"{pair_id}_i{instance}"

    last_err = None
    for attempt in range(1, max_attempts + 1):
        try:
            cls_dir = tmp_root / "classic"
            nn_dir = tmp_root / "handover"
            cls_ulg, cls_ev = SingleMcnnRun(
                scenario, "classic_keep", cls_dir, instance=instance,
                params_override=params_override, cpu_set=cpu_set, save_wind_log=keep_temp,
            ).run()
            nn_ulg, nn_ev = SingleMcnnRun(
                scenario, "mcnn_takeover", nn_dir, instance=instance,
                params_override=params_override, cpu_set=cpu_set, save_wind_log=keep_temp,
            ).run()

            summary = extract_and_evaluate_pair(
                stack="mc_nn_control",
                scenario=scenario,
                classic_ulog=cls_ulg,
                classic_events=cls_ev,
                handover_ulog=nn_ulg,
                handover_events=nn_ev,
                out_npz=npz_path,
                out_json=json_path,
            )
            summary["wall_s_classic"] = cls_ev["wall_s"]
            summary["wall_s_handover"] = nn_ev["wall_s"]
            summary["binary_path"] = str(MCNN_VANILLA_BIN)
            summary["binary_sha256"] = sha256_file(MCNN_VANILLA_BIN)
            summary["attempts"] = attempt
            json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

            if not keep_temp and tmp_root.exists():
                shutil.rmtree(tmp_root, ignore_errors=True)
            return summary
        except Exception as exc:
            last_err = repr(exc)
            if not keep_temp and tmp_root.exists():
                shutil.rmtree(tmp_root, ignore_errors=True)
            time.sleep(1.0)

    raise RuntimeError(f"MCNN pair {pair_id} failed after {max_attempts} attempts: {last_err}")
