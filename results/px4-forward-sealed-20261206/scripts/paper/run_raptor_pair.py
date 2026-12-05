#!/usr/bin/env python3
"""
Clean-room black-box twin-pair SITL runner for PX4 `mc_raptor` (`px4_sitl_raptor/bin/px4`).

- Reuses existing `px4_sitl_raptor/bin/px4` binary WITHOUT rebuilding.
- Strictly locks `MC_RAPTOR_RSH=0` and ALL research switches to 0 (`MC_RAPTOR_P11=0`,
  `MC_RAPTOR_RINI=0`, `MC_RAPTOR_NCO=0`, `MC_RAPTOR_RTGT=0`, `MC_RAPTOR_RREC=0`,
  `MC_RAPTOR_P12=0`, `MC_RAPTOR_P12B=0`, `MC_RAPTOR_P12R=0`, `MC_RAPTOR_OFFB=0`, `MC_RAPTOR_INTREF=0`).
- Uses standard Gazebo `x500` motor model (`gz-sim-multicopter-motor-model-system`, NOT research motor plugin).
- Applies identical external IN-3 steady wind + transient gust (`libPx4EnvWindPlugin.so`)
  and IN-4 payload mass / CoG offset / thrust sag (`motorConstant * (1 - sag)`).
- Locks maneuver start to exact `t_boot_s = MANEUVER_START_SIM_S` (18.0 s) so both Keep-Classic
  and Handover twins share bit-identical wind/gust timing and pre-switch prefix!
- Immediately deletes `rootfs/` and raw `.ulg` after extracting compressed `.npz` + JSON.

Invoke inside `source /home/car/uav_handover/tools/lab-env.sh raptor` with lab venv python.
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import signal
import subprocess
import time
import uuid
from pathlib import Path
from typing import Any

from common_env import (
    DEFAULT_WIND_DRAG_QUAD,
    NOMINAL_ALT_M,
    PLUGIN_BUILD_DIR,
    RAPTOR_BIN,
    RAPTOR_BUILD_DIR,
    RAPTOR_MANEUVER_START_SIM_S,
    RAPTOR_POLICY_TAR,
    RAPTOR_PX4_DIR,
    RAPTOR_WIND_RAMP_START_S,
    WIND_RAMP_DUR_S,
    eval_3d_trajectory,
    generate_env_world_sdf,
    generate_env_x500_model_dir,
    scenario_schedule,
    scenario_wind_vectors,
    sha256_file,
)
from oracle_and_extract import extract_and_evaluate_pair

LAB_ROOT = Path("/home/car/uav_handover/uav_lab")
AGENT_BIN = LAB_ROOT / "scripts/MicroXRCEAgent"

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
raptor_status 0 0
"""

# All research switches explicitly locked to 0 / default
RAPTOR_LOCKED_PARAMS: dict[str, str] = {
    "MC_RAPTOR_ENABLE": "1",
    "MC_RAPTOR_OFFB": "0",
    "MC_RAPTOR_INTREF": "0",
    "MC_RAPTOR_RSH": "0",
    "MC_RAPTOR_P11": "0",
    "MC_RAPTOR_RINI": "0",
    "MC_RAPTOR_NCO": "0",
    "MC_RAPTOR_RTGT": "0",
    "MC_RAPTOR_RREC": "0.0",
    "MC_RAPTOR_P12": "0",
    "MC_RAPTOR_P12B": "0",
    "MC_RAPTOR_P12R": "0",
}


class SingleRaptorRun:
    def __init__(
        self,
        scenario: dict[str, Any],
        arm: str,  # "classic_keep" | "raptor_takeover"
        work_dir: Path,
        instance: int = 21,
        ros_domain_id: int = 71,
        agent_port: int = 18888,
        cpu_agent: str | None = None,
        cpu_gz: str | None = None,
        cpu_px4: str | None = None,
        save_wind_log: bool = False,
        dump_param_audit: bool = False,
    ):
        self.sc = scenario
        self.arm = arm
        self.work_dir = work_dir.resolve()
        self.instance = int(instance)
        self.ros_domain_id = int(ros_domain_id)
        self.agent_port = int(agent_port)
        self.cpu_agent = cpu_agent
        self.cpu_gz = cpu_gz
        self.cpu_px4 = cpu_px4
        self.save_wind_log = save_wind_log
        self.dump_param_audit = dump_param_audit

        self.procs: list[tuple[str, subprocess.Popen]] = []
        self.files: list[Any] = []
        self.latest: dict[str, Any] = {}
        self.received: dict[str, float] = {}
        self.acks: list[Any] = []
        self.node = None
        self.rclpy = None
        self.msgs = None
        self.stream_cb = None

    def _spawn(self, name: str, argv: list[str], cwd: Path | None = None, cpus: str | None = None) -> subprocess.Popen:
        cmd = (["taskset", "-c", cpus] + argv) if cpus else argv
        log = (self.work_dir / "logs" / f"{name}.log").open("w", encoding="utf-8")
        self.files.append(log)
        p = subprocess.Popen(
            cmd, cwd=str(cwd) if cwd else None, env=self.env,
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
        self.procs.append((name, p))
        return p

    def _command(self, module: str, *args: Any, timeout: float = 10.0, required: bool = True) -> str:
        link = self.work_dir / "cli" / f"px4-{module}"
        if not link.exists():
            link.symlink_to(RAPTOR_BIN)
        argv = [str(link), "--instance", str(self.instance), *[str(a) for a in args]]
        p = subprocess.run(argv, env=self.env, capture_output=True, text=True, timeout=timeout, cwd=str(self.rootfs))
        if required and p.returncode != 0:
            raise RuntimeError(f"px4 {module} {args} failed ({p.returncode}): {p.stdout + p.stderr}")
        return p.stdout + p.stderr

    def _topic(self, direction: str, name: str, typ: Any) -> str:
        ver = getattr(typ, "MESSAGE_VERSION", 0)
        return f"/fmu/{direction}/{name}" + (f"_v{ver}" if ver else "")

    def _init_ros(self) -> None:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        import px4_msgs.msg as msgs

        self.rclpy = rclpy
        self.msgs = msgs
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node("s1_raptor_" + uuid.uuid4().hex[:8])
        for name, tname in [
            ("vehicle_status", "VehicleStatus"),
            ("vehicle_attitude", "VehicleAttitude"),
            ("vehicle_local_position", "VehicleLocalPosition"),
            ("vehicle_command_ack", "VehicleCommandAck"),
            ("raptor_status", "RaptorStatus"),
        ]:
            typ = getattr(msgs, tname)
            self.node.create_subscription(
                typ, self._topic("out", name, typ),
                lambda msg, n=name: self._receive(n, msg), qos_profile_sensor_data,
            )
        self.cmdpub = self.node.create_publisher(
            msgs.VehicleCommand, self._topic("in", "vehicle_command", msgs.VehicleCommand), 10
        )
        self.offpub = self.node.create_publisher(
            msgs.OffboardControlMode, self._topic("in", "offboard_control_mode", msgs.OffboardControlMode), 10
        )
        self.trajpub = self.node.create_publisher(
            msgs.TrajectorySetpoint, self._topic("in", "trajectory_setpoint", msgs.TrajectorySetpoint), 10
        )

    def _receive(self, name: str, msg: Any) -> None:
        self.latest[name] = msg
        self.received[name] = time.monotonic()
        if name == "vehicle_command_ack":
            self.acks.append(msg)

    def _ros_us(self) -> int:
        lp = self.latest.get("vehicle_local_position")
        return int(lp.timestamp) if lp is not None else 0

    def _px4_boot_us(self) -> int:
        txt = self._command("listener", "vehicle_local_position", "-n", "1", timeout=3.0, required=False)
        m = re.search(r"timestamp:\s*(\d+)", txt)
        if m:
            return int(m.group(1))
        return 0

    def _pump(self, seconds: float = 0.015) -> None:
        end = time.monotonic() + seconds
        while True:
            rem = max(0.0, end - time.monotonic())
            self.rclpy.spin_once(self.node, timeout_sec=min(0.004, rem))
            if self.stream_cb is not None:
                self.stream_cb()
            for name, p in self.procs:
                if p.poll() is not None:
                    raise RuntimeError(f"process {name} exited unexpectedly: {p.returncode}")
            if time.monotonic() >= end:
                break

    def _wait(self, pred: Any, timeout: float, desc: str) -> None:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._pump(0.015)
            if pred():
                return
        raise TimeoutError(f"RAPTOR timeout waiting for: {desc}")

    def _ros_cmd(self, cmd: int, **params: Any) -> None:
        msg = self.msgs.VehicleCommand()
        msg.timestamp = 0
        msg.command = int(cmd)
        msg.target_system = self.instance + 1
        msg.target_component = 1
        msg.source_system = 245
        msg.source_component = 191
        msg.from_external = True
        for k, v in params.items():
            setattr(msg, k, float(v) if v is not None else float("nan"))
        start = len(self.acks)
        self.cmdpub.publish(msg)
        self._wait(lambda: any(a.command == cmd for a in self.acks[start:]), 6.0, f"ack cmd {cmd}")
        ack = next(a for a in self.acks[start:] if a.command == cmd)
        if ack.result != 0:
            raise RuntimeError(f"cmd {cmd} rejected: {ack.result}")

    def _mode(self, nav_mode: int) -> None:
        self._ros_cmd(100001, param1=nav_mode)
        self._wait(lambda: self.latest["vehicle_status"].nav_state == nav_mode, 6.0, f"nav_state={nav_mode}")

    def run(self) -> tuple[Path, dict[str, Any]]:
        if self.work_dir.exists():
            shutil.rmtree(self.work_dir)
        self.work_dir.mkdir(parents=True, exist_ok=True)
        (self.work_dir / "logs").mkdir()
        (self.work_dir / "cli").mkdir()
        self.rootfs = self.work_dir / "rootfs"
        self.rootfs.mkdir()

        events: dict[str, Any] = {
            "arm": self.arm,
            "origin_ned": [0.0, 0.0, -NOMINAL_ALT_M],
            "early_stop_reason": None,
        }
        t_wall0 = time.monotonic()

        # Generate standard x500 SDF (NO ResearchMulticopterMotorModel) + external IN-3/IN-4 physics
        wind_enu, gust_enu, gust_start_s, gust_dur_s = scenario_wind_vectors(
            self.sc, maneuver_start_sim_s=RAPTOR_MANEUVER_START_SIM_S
        )
        models_dir = self.work_dir / "models"
        wlog = (self.work_dir / "wind_log.csv") if self.save_wind_log else None
        generate_env_x500_model_dir(
            px4_dir=RAPTOR_PX4_DIR,
            out_models_root=models_dir,
            model_dir_name="x500",
            thrust_sag=float(self.sc.get("thrust_sag", 0.0)),
            payload_mass_kg=float(self.sc.get("payload_mass_kg", 0.0)),
            payload_offset_xyz=(
                float(self.sc.get("cog_x_m", 0.0)),
                float(self.sc.get("cog_y_m", 0.0)),
                0.0,
            ),
            wind_enu=wind_enu,
            wind_drag_quad=float(self.sc.get("wind_drag_quad", DEFAULT_WIND_DRAG_QUAD)),
            wind_ramp_start_s=RAPTOR_WIND_RAMP_START_S,
            wind_ramp_dur_s=WIND_RAMP_DUR_S,
            gust_enu=gust_enu,
            gust_start_s=gust_start_s,
            gust_dur_s=gust_dur_s,
            wind_log_path=wlog,
        )
        world_sdf = generate_env_world_sdf(
            px4_dir=RAPTOR_PX4_DIR,
            out_path=self.work_dir / "default.sdf",
            world_name="default",
        )

        plugins_build = RAPTOR_BUILD_DIR / "src/modules/simulation/gz_plugins"
        plugin_paths = ":".join(
            p for p in [str(PLUGIN_BUILD_DIR), str(plugins_build), str(plugins_build / "optical_flow")] if Path(p).is_dir()
        )
        self.env = dict(
            os.environ,
            GZ_IP="127.0.0.1",
            GZ_PARTITION=f"s1_raptor_i{self.instance}_{uuid.uuid4().hex[:8]}",
            HEADLESS="1",
            PX4_GZ_STANDALONE="1",
            PX4_SYS_AUTOSTART="4001",
            PX4_SIM_MODEL="gz_x500",
            PX4_GZ_WORLD="default",
            PX4_GZ_MODELS=str(models_dir),
            PX4_GZ_WORLDS=str(self.work_dir),
            GZ_SIM_SERVER_CONFIG_PATH=str(RAPTOR_PX4_DIR / "Tools/simulation/gz/server.config"),
            PX4_GZ_MODEL_POSE="0,0,0,0,0,0",
            PX4_UXRCE_DDS_NS="",
            ROS_DOMAIN_ID=str(self.ros_domain_id),
            PX4_UXRCE_DDS_PORT=str(self.agent_port),
            PX4_PARAM_NAV_DLL_ACT="0",
            PX4_PARAM_COM_RC_IN_MODE="4",
            PX4_PARAM_MIS_TAKEOFF_ALT=str(NOMINAL_ALT_M),
            PX4_PARAM_SDLOG_MODE="1",
            PX4_PARAM_UXRCE_DDS_SYNCT="0",
            PX4_PARAM_MC_RAPTOR_ENABLE="1",
            PX4_PARAM_MC_RAPTOR_OFFB="0",
            PX4_PARAM_MC_RAPTOR_RSH="0",
        )
        self.env["GZ_SIM_RESOURCE_PATH"] = (
            f"{models_dir}:{RAPTOR_PX4_DIR / 'Tools/simulation/gz/models'}:"
            f"{RAPTOR_PX4_DIR / 'Tools/simulation/gz/worlds'}:/opt/ros/jazzy/share"
        )
        self.env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = plugin_paths
        self.env["LD_LIBRARY_PATH"] = plugin_paths + ":" + self.env.get("LD_LIBRARY_PATH", "")
        os.environ["ROS_DOMAIN_ID"] = str(self.ros_domain_id)

        try:
            (self.rootfs / "raptor").mkdir(exist_ok=True)
            shutil.copy2(RAPTOR_POLICY_TAR, self.rootfs / "raptor/policy.tar")
            shutil.copytree(RAPTOR_BUILD_DIR / "etc", self.rootfs / "etc")
            log_dir = self.rootfs / "etc/logging"
            log_dir.mkdir(exist_ok=True)
            (log_dir / "logger_topics.txt").write_text(LOGGER_TOPICS, encoding="utf-8")

            self._spawn("agent", [str(AGENT_BIN), "udp4", "-p", str(self.agent_port), "-v", "2"], cpus=self.cpu_agent)
            self._spawn(
                "gazebo",
                ["gz", "sim", "-r", "-s", "--seed", str(int(self.sc.get("sim_seed", 42))), str(world_sdf)],
                cpus=self.cpu_gz,
            )
            self._init_ros()
            self._spawn(
                "px4",
                [str(RAPTOR_BIN), "-d", "-i", str(self.instance), "-w", str(self.rootfs), str(self.rootfs / "etc")],
                cpus=self.cpu_px4,
            )

            self._wait(
                lambda: all(n in self.latest for n in ("vehicle_status", "vehicle_local_position", "vehicle_attitude")),
                50.0, "PX4 DDS telemetry",
            )

            # Enforce zero research switches (strict black-box default calibration)
            for k, v in RAPTOR_LOCKED_PARAMS.items():
                self._command("param", "set", k, v)
            self._command("param", "set", "NAV_DLL_ACT", "0")
            self._command("param", "set", "COM_DISARM_LAND", "2")
            self._command("param", "set", "MIS_TAKEOFF_ALT", str(NOMINAL_ALT_M))

            if self.dump_param_audit:
                events["param_audit_raptor"] = self._command("param", "show", "MC_RAPTOR_*", required=False).strip()
                events["param_audit_limits"] = "\n".join([
                    self._command("param", "show", "MPC_TILTMAX_AIR", required=False).strip(),
                    self._command("param", "show", "MC_YAWRATE_MAX", required=False).strip(),
                    self._command("param", "show", "THR_MDL_FAC", required=False).strip(),
                ])

            # Confirm RAPTOR mode registration
            raptor_mode = None
            t_reg = time.monotonic() + 15.0
            while time.monotonic() < t_reg:
                txt = (self.work_dir / "logs/px4.log").read_text(errors="replace")
                matches = re.findall(r"Raptor mode registration successful.*mode_id: (\d+)", txt)
                if matches:
                    raptor_mode = int(matches[-1])
                    break
                self._pump(0.08)
            if raptor_mode is None:
                raise RuntimeError("RAPTOR mode registration not confirmed")
            events["neural_nav_state"] = raptor_mode

            self._wait(
                lambda: (
                    self.latest["vehicle_local_position"].xy_valid
                    and self.latest["vehicle_local_position"].z_valid
                    and self.latest["vehicle_status"].pre_flight_checks_pass
                ),
                40.0, "valid local position & pre_flight_checks_pass",
            )
            self._pump(0.8)

            # Arm (retry briefly on TEMPORARILY_REJECTED=1) and takeoff to 4.0 m
            for arm_try in range(8):
                try:
                    self._ros_cmd(400, param1=1)
                    break
                except RuntimeError as e:
                    if "rejected: 1" in str(e) and arm_try < 7:
                        self._pump(0.5)
                        continue
                    raise
            self._ros_cmd(22, param4=None, param5=None, param6=None, param7=None)
            self._wait(lambda: -self.latest["vehicle_local_position"].z > NOMINAL_ALT_M - 0.5, 30.0, "takeoff altitude")
            self._mode(4)  # AUTO_LOITER

            # Enter OFFBOARD holding fixed (0, 0, -4.0) at yaw_init_rad until exact sim-clock MANEUVER_START_SIM_S!
            origin_ned = (0.0, 0.0, -NOMINAL_ALT_M)
            yaw_init_rad = math.radians(float(self.sc.get("yaw_init_deg", 96.0)))
            sp_period_s = 0.02  # 50 Hz continuous external setpoint stream

            # With UXRCE_DDS_SYNCT=0, vehicle_local_position.timestamp IS exact raw PX4 lockstep
            # hrt_absolute_time() in microseconds (ZERO timesync offset jumps, ZERO boot-offset drift!).
            def cur_boot_us() -> int:
                return self._ros_us()

            stream_state: dict[str, Any] = {
                "hold": True,
                "t0_boot_us": None,
                "last_pub_wall": -1.0,
            }

            def _publish_sp() -> None:
                now = time.monotonic()
                if now - stream_state["last_pub_wall"] < sp_period_s:
                    return
                if stream_state["hold"] or stream_state["t0_boot_us"] is None:
                    p = origin_ned
                    v = (0.0, 0.0, 0.0)
                    a = (0.0, 0.0, 0.0)
                    y = yaw_init_rad
                    yr = 0.0
                else:
                    tau = max(0.0, (cur_boot_us() - stream_state["t0_boot_us"]) * 1e-6)
                    sp = eval_3d_trajectory(self.sc, tau, origin_ned=origin_ned)
                    p, v, a, y, yr = sp["pos"], sp["vel"], sp["acc"], sp["yaw"], sp["yawspeed"]

                off = self.msgs.OffboardControlMode()
                off.timestamp = 0
                off.position = True
                off.velocity = True
                off.acceleration = True
                self.offpub.publish(off)
                msg = self.msgs.TrajectorySetpoint()
                msg.timestamp = 0
                msg.position = [float(c) for c in p]
                msg.velocity = [float(c) for c in v]
                msg.acceleration = [float(c) for c in a]
                msg.yaw = float(y)
                msg.yawspeed = float(yr)
                self.trajpub.publish(msg)
                stream_state["last_pub_wall"] = now

            self.stream_cb = _publish_sp
            self._pump(0.6)
            self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)

            # Unconditional fixed sim-clock anchor RAPTOR_MANEUVER_START_SIM_S (26.5 s):
            # guarantees bit-identical maneuver start & wind/gust alignment across Keep-Classic and Takeover!
            target_start_us = int(round(RAPTOR_MANEUVER_START_SIM_S * 1e6))
            pre_hold_rem_s = (target_start_us - cur_boot_us()) * 1e-6
            if pre_hold_rem_s < 0.5:
                raise RuntimeError(
                    f"RAPTOR entered OFFBOARD too late for fixed {RAPTOR_MANEUVER_START_SIM_S}s anchor "
                    f"(boot_s={cur_boot_us()*1e-6:.2f}s, rem={pre_hold_rem_s:.2f}s)"
                )
            self._wait(lambda: cur_boot_us() >= target_start_us, 28.0, f"boot_s>={RAPTOR_MANEUVER_START_SIM_S:.1f}")

            t0_boot_us = cur_boot_us()
            stream_state["t0_boot_us"] = t0_boot_us
            stream_state["hold"] = False
            events["t_maneuver_start_us"] = int(t0_boot_us)

            sched = scenario_schedule(self.sc)
            k_sw = int(sched["k_switches"])
            tau_sw1 = sched["tau_sw1_s"]
            tau_exit1 = sched["tau_exit1_s"]
            tau_sw2 = sched["tau_sw2_s"]
            tau_end = sched["tau_end_s"]

            stage = 0
            while True:
                self._pump(0.01)
                c_us = cur_boot_us()
                tau = (c_us - t0_boot_us) * 1e-6

                if stage == 0 and tau >= tau_sw1:
                    events["t_sw1_cmd_us"] = int(c_us)
                    if self.arm == "raptor_takeover":
                        self._mode(raptor_mode)
                    stage = 1
                elif k_sw == 2 and stage == 1 and tau >= tau_exit1:
                    events["t_exit1_cmd_us"] = int(c_us)
                    if self.arm == "raptor_takeover":
                        self._mode(self.msgs.VehicleStatus.NAVIGATION_STATE_OFFBOARD)
                    stage = 2
                elif k_sw == 2 and stage == 2 and tau >= tau_sw2:
                    events["t_sw2_cmd_us"] = int(c_us)
                    if self.arm == "raptor_takeover":
                        self._mode(raptor_mode)
                    stage = 3

                # Hard crash abort checks only (same thresholds as MCNN!)
                lp = self.latest["vehicle_local_position"]
                att = self.latest["vehicle_attitude"]
                st = self.latest["vehicle_status"]
                q = [float(x) for x in att.q]
                tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2)))))
                h_cur = -float(lp.z)
                r_xy = math.hypot(float(lp.x), float(lp.y))
                if st.arming_state != 2:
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
                if (time.monotonic() - t_wall0) > 130.0:
                    raise RuntimeError("RAPTOR maneuver wall-clock timeout")

            events["t_subject_end_us"] = int(cur_boot_us())
            self.stream_cb = None
            time.sleep(0.25)

        finally:
            self.stream_cb = None
            if any(n == "px4" and p.poll() is None for n, p in self.procs):
                try:
                    self._command("shutdown", timeout=4.0, required=False)
                except Exception:
                    pass
            for _, p in reversed(self.procs):
                if p.poll() is None:
                    for sig, ws in [(signal.SIGINT, 4.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)]:
                        try:
                            os.killpg(p.pid, sig)
                            p.wait(timeout=ws)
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

        events["wall_s"] = round(time.monotonic() - t_wall0, 2)
        logs = sorted(self.rootfs.glob("log/**/*.ulg"), key=lambda p: p.stat().st_mtime)
        if not logs:
            raise RuntimeError(f"No ULog produced in {self.rootfs}")
        dst_ulg = self.work_dir / "flight.ulg"
        shutil.copy2(logs[-1], dst_ulg)
        # Immediately remove rootfs (~40 MB) before even returning
        shutil.rmtree(self.rootfs, ignore_errors=True)
        return dst_ulg, events


def run_raptor_twin_pair(
    scenario: dict[str, Any],
    out_dir: Path,
    instance: int = 21,
    ros_domain_id: int = 71,
    agent_port: int = 18888,
    cpu_agent: str | None = None,
    cpu_gz: str | None = None,
    cpu_px4: str | None = None,
    keep_temp: bool = False,
    dump_param_audit: bool = False,
    max_attempts: int = 2,
) -> dict[str, Any]:
    """Run matched-prefix (Keep-Classic, RAPTOR-Takeover) pair, extract .npz + JSON, and purge temp files."""
    pair_id = scenario["pair_id"]
    npz_path = out_dir / "npz" / f"{pair_id}.npz"
    json_path = out_dir / "json" / f"{pair_id}.json"
    tmp_root = out_dir / "_tmp" / f"{pair_id}_i{instance}"

    last_err = None
    for attempt in range(1, max_attempts + 1):
        try:
            cls_dir = tmp_root / "classic"
            nn_dir = tmp_root / "handover"
            cls_ulg, cls_ev = SingleRaptorRun(
                scenario, "classic_keep", cls_dir,
                instance=instance, ros_domain_id=ros_domain_id, agent_port=agent_port,
                cpu_agent=cpu_agent, cpu_gz=cpu_gz, cpu_px4=cpu_px4,
                save_wind_log=keep_temp, dump_param_audit=False,
            ).run()
            nn_ulg, nn_ev = SingleRaptorRun(
                scenario, "raptor_takeover", nn_dir,
                instance=instance, ros_domain_id=ros_domain_id, agent_port=agent_port,
                cpu_agent=cpu_agent, cpu_gz=cpu_gz, cpu_px4=cpu_px4,
                save_wind_log=keep_temp, dump_param_audit=dump_param_audit,
            ).run()

            summary = extract_and_evaluate_pair(
                stack="mc_raptor",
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
            summary["binary_path"] = str(RAPTOR_BIN)
            summary["binary_sha256"] = sha256_file(RAPTOR_BIN)
            summary["policy_sha256"] = sha256_file(RAPTOR_POLICY_TAR)
            summary["attempts"] = attempt
            if dump_param_audit:
                summary["param_audit_raptor"] = nn_ev.get("param_audit_raptor", "")
                summary["param_audit_limits"] = nn_ev.get("param_audit_limits", "")
            json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

            if not keep_temp and tmp_root.exists():
                shutil.rmtree(tmp_root, ignore_errors=True)
            return summary
        except Exception as exc:
            last_err = repr(exc)
            if not keep_temp and tmp_root.exists():
                shutil.rmtree(tmp_root, ignore_errors=True)
            time.sleep(1.0)

    raise RuntimeError(f"RAPTOR pair {pair_id} failed after {max_attempts} attempts: {last_err}")
