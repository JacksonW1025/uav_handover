#!/usr/bin/env python3
"""
Phase 8 (Track 4C): Isolated Source-Level Upstream P0 C++ Patch Verification for PX4 `mc_nn_control`.

NEVER modifies the original cleanroom PX4-Autopilot or existing binaries!
Creates an isolated copy under `phase8_px4_polish/track4_mcnn_envelope_and_patch/upstream_patch_worktree/`,
applies the 3 minimal surgical C++ fixes:
  1. PX4-SHARED-ISS-1 (T4-A): Gate `PublishOutput()` on `!_vehicle_control_mode.flag_control_allocation_enabled`
  2. PX4-MCNN-ISS-1   (T3-A): Reset cached `_trajectory_setpoint` to NAN on `!_use_neural` exit + call
                              `check_setpoint_validity(_position)` in `MC_NN_MANL_CTRL=0` branch
  3. PX4-MCNN-ISS-2   (T3-C): Rotate ENU inputs into target-yaw frame in `PopulateInputTensor()`
Exports clean upstream-PR unified diff `upstream_mcnn_p0_fix.patch`, compiles isolated binary
`px4_upstream_fix`, and executes end-to-end SITL regression tests (T4-A race, T3-A crashes,
T3-C yaw-sweep & heading-invariance crashes, and benign zero-regression flights).
"""

from __future__ import annotations

import argparse
import copy
import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np
from pyulog import ULog

PILOT_DIR = Path("/home/car/uav_handover/uav_lab/.local/handover-fuzz-pilot-20261129")
P1_DIR = PILOT_DIR / "phase1_mcnn"
P4_DIR = PILOT_DIR / "phase4_followup"
P5_DIR = PILOT_DIR / "phase5_v3_paper"
P8_DIR = PILOT_DIR / "phase8_px4_polish"
T4C_ROOT = P8_DIR / "track4_mcnn_envelope_and_patch"
WORKTREE_ROOT = T4C_ROOT / "upstream_patch_worktree"
SRC_CLEANROOM_PX4 = Path(
    "/home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/PX4-Autopilot"
)
CLEANROOM_VENV = Path(
    "/home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom/venv"
)
FIXED_BIN_PATH = T4C_ROOT / "bin_upstream_fix" / "px4"
FIXED_ETC_PATH = T4C_ROOT / "etc_upstream_fix"
PATCH_OUT_PATH = T4C_ROOT / "upstream_mcnn_p0_fix.patch"
RUNS_OUT = T4C_ROOT / "upstream_patch_runs"

sys.path.insert(0, str(PILOT_DIR))
sys.path.insert(0, str(P4_DIR))
sys.path.insert(0, str(P5_DIR))
sys.path.insert(0, "/home/car/uav_handover/evidence/px4-mcnn-handover/scripts")

from oracle_metrics import evaluate_mcnn_physical_safety
from phase1_mcnn_fuzz import _prune_heavy_files, genome_to_spec
from run_mcnn_v3 import IsolatedMcnnRunner
from run_sitl import BINS_DIR, DEFAULT_H_M, DEFAULT_SEED, sha256_file
from tail_bug_hunt_and_overhead import _extract_ulog_metrics, eval_custom_probe_traj


def _atomic_write_json(path: Path, obj: Any) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def apply_surgical_patch(px4_dir: Path) -> None:
    """Apply the 3 minimal surgical upstream C++ fixes to src/modules/mc_nn_control/mc_nn_control.{hpp,cpp}."""
    hpp_path = px4_dir / "src/modules/mc_nn_control/mc_nn_control.hpp"
    cpp_path = px4_dir / "src/modules/mc_nn_control/mc_nn_control.cpp"

    hpp = hpp_path.read_text(encoding="utf-8")
    cpp = cpp_path.read_text(encoding="utf-8")

    # --- 1. HPP edits ---
    # 1a. Include vehicle_control_mode.h
    t_inc = "#include <uORB/topics/vehicle_status.h>\n"
    r_inc = "#include <uORB/topics/vehicle_status.h>\n#include <uORB/topics/vehicle_control_mode.h>\n"
    assert t_inc in hpp, "Anchor not found in hpp (include)"
    if "#include <uORB/topics/vehicle_control_mode.h>" not in hpp:
        hpp = hpp.replace(t_inc, r_inc, 1)

    # 1b. Subscription for vehicle_control_mode
    t_sub = "\tuORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};\n"
    r_sub = (
        "\tuORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};\n"
        "\tuORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};\n"
    )
    assert t_sub in hpp, "Anchor not found in hpp (sub)"
    if "_vehicle_control_mode_sub" not in hpp:
        hpp = hpp.replace(t_sub, r_sub, 1)

    # 1c. Member variables: _vehicle_control_mode and _yaw_sp_latched
    t_mem = "\tmanual_control_setpoint_s _manual_control_setpoint{};\n"
    r_mem = (
        "\tmanual_control_setpoint_s _manual_control_setpoint{};\n"
        "\tvehicle_control_mode_s _vehicle_control_mode{};\n"
        "\tfloat _yaw_sp_latched{NAN};\n"
    )
    assert t_mem in hpp, "Anchor not found in hpp (members)"
    if "_vehicle_control_mode{}" not in hpp:
        hpp = hpp.replace(t_mem, r_mem, 1)

    hpp_path.write_text(hpp, encoding="utf-8")

    # --- 2. CPP edits ---
    # 2a. check_setpoint_validity: also reset when cached position is non-finite (e.g. fresh re-entry)
    t_chk = """void MulticopterNeuralNetworkControl::check_setpoint_validity(vehicle_local_position_s &_position)
{
\tconst float _setpoint_age = (hrt_absolute_time() - _trajectory_setpoint.timestamp) * 1e-6f;

\tif (_setpoint_age < 0.0f || _setpoint_age > 1.0f) {
\t\treset_trajectory_setpoint(_position);
\t\tPX4_INFO("Age: %.2f s, resetting trajectory setpoint to current position", (double)_setpoint_age);
\t}
}"""
    r_chk = """void MulticopterNeuralNetworkControl::check_setpoint_validity(vehicle_local_position_s &_position)
{
\tconst bool pos_finite = PX4_ISFINITE(_trajectory_setpoint.position[0])
\t\t\t\t&& PX4_ISFINITE(_trajectory_setpoint.position[1])
\t\t\t\t&& PX4_ISFINITE(_trajectory_setpoint.position[2]);
\tconst float _setpoint_age = (_trajectory_setpoint.timestamp > 0)
\t\t\t\t    ? ((hrt_absolute_time() - _trajectory_setpoint.timestamp) * 1e-6f)
\t\t\t\t    : 2.0f;

\tif (!pos_finite || _setpoint_age < 0.0f || _setpoint_age > 1.0f) {
\t\treset_trajectory_setpoint(_position);
\t\tPX4_INFO("Age: %.2f s, resetting trajectory setpoint to current position", (double)_setpoint_age);
\t}
}"""
    assert t_chk in cpp, "Anchor not found in cpp (check_setpoint_validity)"
    cpp = cpp.replace(t_chk, r_chk, 1)

    # 2b. PopulateInputTensor: target-yaw frame rotation (PX4-MCNN-ISS-2 / T3-C)
    t_pop = """\tmatrix::Vector3f angular_vel_local = matrix::Vector3f(_angular_velocity.xyz[0], _angular_velocity.xyz[1],
\t\t\t\t\t     _angular_velocity.xyz[2]);
\tangular_vel_local = frame_transf * angular_vel_local;

\t_input_tensor->data.f[0] = trajectory_setpoint_local(0) - position_local(0);
\t_input_tensor->data.f[1] = trajectory_setpoint_local(1) - position_local(1);
\t_input_tensor->data.f[2] = trajectory_setpoint_local(2) - position_local(2);
\t_input_tensor->data.f[3] = _attitude_local_mat(0, 0);
\t_input_tensor->data.f[4] = _attitude_local_mat(0, 1);
\t_input_tensor->data.f[5] = _attitude_local_mat(0, 2);
\t_input_tensor->data.f[6] = _attitude_local_mat(1, 0);
\t_input_tensor->data.f[7] = _attitude_local_mat(1, 1);
\t_input_tensor->data.f[8] = _attitude_local_mat(1, 2);
\t_input_tensor->data.f[9] = linear_velocity_local(0);
\t_input_tensor->data.f[10] = linear_velocity_local(1);
\t_input_tensor->data.f[11] = linear_velocity_local(2);
\t_input_tensor->data.f[12] = angular_vel_local(0);
\t_input_tensor->data.f[13] = angular_vel_local(1);
\t_input_tensor->data.f[14] = angular_vel_local(2);"""

    r_pop = """\tmatrix::Vector3f angular_vel_local = matrix::Vector3f(_angular_velocity.xyz[0], _angular_velocity.xyz[1],
\t\t\t\t\t     _angular_velocity.xyz[2]);
\tangular_vel_local = frame_transf * angular_vel_local;

\t// Rotate world-frame ENU observations into target-heading frame so the policy is yaw-invariant.
\t// Policy equilibrium is ENU yaw = 0 (NED yaw = +pi/2), hence yaw_enu = pi/2 - yaw_target_ned.
\tfloat yaw_target_ned = _yaw_sp_latched;

\tif (PX4_ISFINITE(_trajectory_setpoint.yaw)) {
\t\tyaw_target_ned = _trajectory_setpoint.yaw;
\t\t_yaw_sp_latched = yaw_target_ned;

\t} else if (!PX4_ISFINITE(yaw_target_ned)) {
\t\tyaw_target_ned = matrix::Eulerf(attitude).psi();
\t\t_yaw_sp_latched = yaw_target_ned;
\t}

\tconst float yaw_enu = M_PI_2_F - yaw_target_ned;
\tconst matrix::Dcmf rot_yaw_inv = matrix::Dcmf(matrix::Eulerf(0.0f, 0.0f, -yaw_enu));

\tconst matrix::Vector3f pos_err_yaw = rot_yaw_inv * (trajectory_setpoint_local - position_local);
\tconst matrix::Vector3f vel_yaw = rot_yaw_inv * linear_velocity_local;
\tconst matrix::Dcmf att_yaw = rot_yaw_inv * _attitude_local_mat;

\t_input_tensor->data.f[0] = pos_err_yaw(0);
\t_input_tensor->data.f[1] = pos_err_yaw(1);
\t_input_tensor->data.f[2] = pos_err_yaw(2);
\t_input_tensor->data.f[3] = att_yaw(0, 0);
\t_input_tensor->data.f[4] = att_yaw(0, 1);
\t_input_tensor->data.f[5] = att_yaw(0, 2);
\t_input_tensor->data.f[6] = att_yaw(1, 0);
\t_input_tensor->data.f[7] = att_yaw(1, 1);
\t_input_tensor->data.f[8] = att_yaw(1, 2);
\t_input_tensor->data.f[9] = vel_yaw(0);
\t_input_tensor->data.f[10] = vel_yaw(1);
\t_input_tensor->data.f[11] = vel_yaw(2);
\t_input_tensor->data.f[12] = angular_vel_local(0);
\t_input_tensor->data.f[13] = angular_vel_local(1);
\t_input_tensor->data.f[14] = angular_vel_local(2);"""
    assert t_pop in cpp, "Anchor not found in cpp (PopulateInputTensor)"
    cpp = cpp.replace(t_pop, r_pop, 1)

    # 2c. PublishOutput: atomic gate on !_vehicle_control_mode.flag_control_allocation_enabled (PX4-SHARED-ISS-1 / T4-A)
    t_pub = """void MulticopterNeuralNetworkControl::PublishOutput(float *command_actions)
{

\tactuator_motors_s actuator_motors;"""
    r_pub = """void MulticopterNeuralNetworkControl::PublishOutput(float *command_actions)
{
\t_vehicle_control_mode_sub.update(&_vehicle_control_mode);

\tif (_vehicle_control_mode.flag_control_allocation_enabled) {
\t\treturn;
\t}

\tactuator_motors_s actuator_motors;"""
    assert t_pub in cpp, "Anchor not found in cpp (PublishOutput)"
    cpp = cpp.replace(t_pub, r_pub, 1)

    # 2d. Run(): update _vehicle_control_mode_sub and latch entry yaw on !prev_use_neural && _use_neural
    t_ent = """\tif (_vehicle_status_sub.updated()) {
\t\t_vehicle_status_sub.copy(&vehicle_status);
\t\tconst bool prev_use_neural = _use_neural;
\t\t_use_neural = vehicle_status.nav_state == _mode_id;

\t\tif (!prev_use_neural && _use_neural) {
\t\t\tConfigureNeuralFlightMode(_mode_id);
\t\t\tReportActionRange();

\t\t\t// Without a setpoint of its own the mode holds the position it was entered at
\t\t\tif (!PX4_ISFINITE(_trajectory_setpoint.position[0])
\t\t\t    || !PX4_ISFINITE(_trajectory_setpoint.position[1])
\t\t\t    || !PX4_ISFINITE(_trajectory_setpoint.position[2])) {
\t\t\t\treset_trajectory_setpoint(_position);
\t\t\t}
\t\t}
\t}"""
    r_ent = """\t_vehicle_control_mode_sub.update(&_vehicle_control_mode);

\tif (_vehicle_status_sub.updated()) {
\t\t_vehicle_status_sub.copy(&vehicle_status);
\t\tconst bool prev_use_neural = _use_neural;
\t\t_use_neural = vehicle_status.nav_state == _mode_id;

\t\tif (!prev_use_neural && _use_neural) {
\t\t\tConfigureNeuralFlightMode(_mode_id);
\t\t\tReportActionRange();
\t\t\t_yaw_sp_latched = matrix::Eulerf(matrix::Quatf(_attitude.q)).psi();

\t\t\t// Without a setpoint of its own the mode holds the position it was entered at
\t\t\tif (!PX4_ISFINITE(_trajectory_setpoint.position[0])
\t\t\t    || !PX4_ISFINITE(_trajectory_setpoint.position[1])
\t\t\t    || !PX4_ISFINITE(_trajectory_setpoint.position[2])) {
\t\t\t\treset_trajectory_setpoint(_position);
\t\t\t}
\t\t}
\t}"""
    assert t_ent in cpp, "Anchor not found in cpp (mode entry)"
    cpp = cpp.replace(t_ent, r_ent, 1)

    # 2e. Run(): reset cached _trajectory_setpoint on !_use_neural exit (PX4-MCNN-ISS-1 / T3-A)
    t_ext = """\tif (!_use_neural || !_mapping_valid) {
\t\t// If the neural network flight mode is not enabled, do nothing. A network that
\t\t// misbehaved is trusted again once the mode has been left.
\t\t_output_fault = false;
\t\t_reported_observation_fault = nn_control::ObservationFault::None;
\t\t_have_last_command = false;
\t\tperf_end(_loop_perf);
\t\treturn;
\t}"""
    r_ext = """\tif (!_use_neural || !_mapping_valid) {
\t\t// If the neural network flight mode is not enabled, do nothing. A network that
\t\t// misbehaved is trusted again once the mode has been left. Clear cached setpoint
\t\t// so re-entry never chases a stale target from an earlier session.
\t\t_output_fault = false;
\t\t_reported_observation_fault = nn_control::ObservationFault::None;
\t\t_have_last_command = false;
\t\t_trajectory_setpoint.timestamp = 0;
\t\t_trajectory_setpoint.position[0] = NAN;
\t\t_trajectory_setpoint.position[1] = NAN;
\t\t_trajectory_setpoint.position[2] = NAN;
\t\t_trajectory_setpoint.yaw = NAN;
\t\t_yaw_sp_latched = NAN;
\t\tperf_end(_loop_perf);
\t\treturn;
\t}"""
    assert t_ext in cpp, "Anchor not found in cpp (exit reset)"
    cpp = cpp.replace(t_ext, r_ext, 1)

    # 2f. Run(): call check_setpoint_validity(_position) in MC_NN_MANL_CTRL=0 branch (PX4-MCNN-ISS-1 / T3-A)
    t_off = """\t\t} else {
\t\t\t// Parse offboard trajectory setpoint
\t\t\tif (_trajectory_setpoint_sub.updated()) {
\t\t\t\ttrajectory_setpoint_s _trajectory_setpoint_temp;
\t\t\t\t_trajectory_setpoint_sub.copy(&_trajectory_setpoint_temp);

\t\t\t\t// Make sure the trajectory setpoint is defined before using it
\t\t\t\tif (PX4_ISFINITE(_trajectory_setpoint_temp.position[0]) && PX4_ISFINITE(_trajectory_setpoint_temp.position[1]) &&
\t\t\t\t    PX4_ISFINITE(_trajectory_setpoint_temp.position[2])) {
\t\t\t\t\t_trajectory_setpoint = _trajectory_setpoint_temp;
\t\t\t\t}
\t\t\t}
\t\t}"""
    r_off = """\t\t} else {
\t\t\t// Parse offboard trajectory setpoint
\t\t\tif (_trajectory_setpoint_sub.updated()) {
\t\t\t\ttrajectory_setpoint_s _trajectory_setpoint_temp;
\t\t\t\t_trajectory_setpoint_sub.copy(&_trajectory_setpoint_temp);

\t\t\t\t// Make sure the trajectory setpoint is defined before using it
\t\t\t\tif (PX4_ISFINITE(_trajectory_setpoint_temp.position[0]) && PX4_ISFINITE(_trajectory_setpoint_temp.position[1]) &&
\t\t\t\t    PX4_ISFINITE(_trajectory_setpoint_temp.position[2])) {
\t\t\t\t\t_trajectory_setpoint = _trajectory_setpoint_temp;
\t\t\t\t}
\t\t\t}

\t\t\t// Ensure no NaN or stale setpoint persists across re-entry or setpoint dropout
\t\t\tcheck_setpoint_validity(_position);
\t\t}"""
    assert t_off in cpp, "Anchor not found in cpp (offboard branch)"
    cpp = cpp.replace(t_off, r_off, 1)

    cpp_path.write_text(cpp, encoding="utf-8")
    print("[T4C PATCH] Applied 3 surgical C++ fixes cleanly to mc_nn_control.{hpp,cpp}", flush=True)


def prepare_and_build() -> dict[str, Any]:
    if not SRC_CLEANROOM_PX4.is_dir():
        raise FileNotFoundError(f"Cleanroom PX4 source not found: {SRC_CLEANROOM_PX4}")

    WORKTREE_ROOT.mkdir(parents=True, exist_ok=True)
    iso_px4 = WORKTREE_ROOT / "PX4-Autopilot"

    if FIXED_BIN_PATH.exists() and FIXED_ETC_PATH.is_dir() and PATCH_OUT_PATH.exists():
        print(f"[T4C BUILD] Reusing already-built {FIXED_BIN_PATH} (sha256={sha256_file(FIXED_BIN_PATH)})", flush=True)
        return {
            "status": "OK",
            "px4_upstream_fix_bin": str(FIXED_BIN_PATH),
            "px4_upstream_fix_sha256": sha256_file(FIXED_BIN_PATH),
            "patch_path": str(PATCH_OUT_PATH),
            "patch_sha256": sha256_file(PATCH_OUT_PATH),
        }

    if not (iso_px4 / "src/modules/mc_nn_control/mc_nn_control.cpp").exists():
        if iso_px4.exists():
            shutil.rmtree(iso_px4)
        print(f"[T4C BUILD] Copying cleanroom PX4 source (excluding build/) -> {iso_px4} ...", flush=True)
        subprocess.run(
            ["rsync", "-a", "--exclude", "build/", str(SRC_CLEANROOM_PX4) + "/", str(iso_px4) + "/"],
            check=True,
        )
        apply_surgical_patch(iso_px4)
    else:
        print(f"[T4C BUILD] Reusing patched isolated worktree {iso_px4}", flush=True)

    # Export clean upstream PR unified diff (only src/modules/mc_nn_control/)
    diff_out = subprocess.run(
        ["git", "-C", str(iso_px4), "diff", "--", "src/modules/mc_nn_control/"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    assert len(diff_out.strip()) > 100, "Empty git diff!"
    PATCH_OUT_PATH.write_text(diff_out, encoding="utf-8")
    print(f"[T4C BUILD] Exported clean unified diff ({len(diff_out)} bytes) -> {PATCH_OUT_PATH}", flush=True)

    # Build isolated px4_sitl_mcnn_vanilla inside isolated copy using cleanroom venv (scrubbing ROS LD_LIBRARY_PATH!)
    env = os.environ.copy()
    for bad_var in ("LD_LIBRARY_PATH", "AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "PYTHONPATH", "ROS_DISTRO"):
        env.pop(bad_var, None)
    env["PATH"] = f"{CLEANROOM_VENV / 'bin'}:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
    env["VIRTUAL_ENV"] = str(CLEANROOM_VENV)
    build_log = T4C_ROOT / "build_upstream_fix.log"
    print("[T4C BUILD] Compiling isolated px4_sitl_mcnn_vanilla (-j12, clean env)...", flush=True)
    t0 = time.monotonic()
    with build_log.open("w", encoding="utf-8") as bf:
        p = subprocess.run(
            ["make", "px4_sitl_mcnn_vanilla", "-j12"],
            cwd=str(iso_px4),
            env=env,
            stdout=bf,
            stderr=subprocess.STDOUT,
        )
    build_s = time.monotonic() - t0
    if p.returncode != 0:
        tail = "\n".join(build_log.read_text(errors="replace").splitlines()[-40:])
        raise RuntimeError(f"PX4 build failed (rc={p.returncode}):\n{tail}")

    built_bin = iso_px4 / "build/px4_sitl_mcnn_vanilla/bin/px4"
    built_etc = iso_px4 / "build/px4_sitl_mcnn_vanilla/etc"
    assert built_bin.exists(), f"Missing built binary: {built_bin}"
    shutil.copy2(built_bin, FIXED_BIN_PATH)
    if FIXED_ETC_PATH.exists():
        shutil.rmtree(FIXED_ETC_PATH)
    shutil.copytree(built_etc, FIXED_ETC_PATH)

    # Clean up heavy intermediate build dir & copied worktree source? Keep patched files & remove build/ to save ~680 MB!
    shutil.rmtree(iso_px4 / "build", ignore_errors=True)

    info = {
        "status": "OK",
        "build_wall_s": round(build_s, 1),
        "px4_upstream_fix_bin": str(FIXED_BIN_PATH),
        "px4_upstream_fix_sha256": sha256_file(FIXED_BIN_PATH),
        "vanilla_bin_sha256": sha256_file(BINS_DIR / "vanilla" / "px4"),
        "patch_path": str(PATCH_OUT_PATH),
        "patch_sha256": sha256_file(PATCH_OUT_PATH),
        "patch_lines": len(diff_out.splitlines()),
    }
    _atomic_write_json(T4C_ROOT / "build_upstream_fix_info.json", info)
    print(f"[T4C BUILD] SUCCESS in {build_s:.1f}s -> {FIXED_BIN_PATH} (sha256={info['px4_upstream_fix_sha256']})", flush=True)
    return info


class CustomBinaryMcnnRunner(IsolatedMcnnRunner):
    """IsolatedMcnnRunner allowing custom isolated binary path (px4_upstream_fix) + yaw_rate_turn support."""

    def __init__(self, spec: dict[str, Any], out_dir: Path, px4_instance: int = 1, cpu_set: str | None = None) -> None:
        super().__init__(spec, out_dir, px4_instance=px4_instance, cpu_set=cpu_set)

    def _start_px4(self) -> Path:
        if self.spec.get("px4_variant") != "upstream_fix":
            return super()._start_px4()
        px4_bin = FIXED_BIN_PATH
        if not px4_bin.exists():
            raise FileNotFoundError(f"Missing built upstream_fix binary: {px4_bin}")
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
        cmd = [str(px4_bin), "-d", "-i", str(self.px4_instance), "-w", str(self.out_dir), str(FIXED_ETC_PATH)]
        if self.cpu_set:
            cmd = ["taskset", "-c", self.cpu_set] + cmd
        px4_log = (self.out_dir / "px4.log").open("w", encoding="utf-8")
        import subprocess as sp_mod
        self.px4_proc = sp_mod.Popen(
            cmd, cwd=str(self.out_dir), env=env, stdin=sp_mod.DEVNULL, stdout=px4_log, stderr=sp_mod.STDOUT, preexec_fn=os.setsid
        )
        return self.out_dir / "mcnn_obs.csv"

    def _run_standard_maneuver(self, state: dict[str, Any], meta: dict[str, Any], t_start_ms: int) -> None:
        if self.spec["trajectory"] == "yaw_rate_turn":
            tau_sw = float(self.spec.get("tau_sw_s", 3.0))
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
                    self._publish_sp(sp["pos"], sp["vel"], sp["acc"], sp["yaw"], sp["use_pos"], sp["use_vel"], sp["use_acc"], send_sp=True)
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


def inspect_t4a_dual_pub_from_relay_and_ulog(run_dir: Path) -> dict[str, Any]:
    """
    Zero-instrumentation ground-truth T4-A dual-publisher check using Gazebo relay_rx.csv + ULog.
    Counts duplicate rx_sim_us actuator packets arriving at Gazebo during EVERY C->N handover window
    [t_enter - 12ms, t_alloc_off + 12ms].
    """
    ulgs = sorted(run_dir.rglob("*.ulg"))
    rx_csv = run_dir / "relay_rx.csv"
    if not ulgs or not rx_csv.exists():
        return {"ok": False}
    u = ULog(str(ulgs[-1]))
    ds = {d.name: d.data for d in u.data_list}
    vs = ds["vehicle_status"]
    vcm = ds["vehicle_control_mode"]
    ns = vs["nav_state"]
    t_vs = vs["timestamp"].astype(np.int64)
    t_vcm = vcm["timestamp"].astype(np.int64)
    f_alloc = vcm["flag_control_allocation_enabled"]

    # Build Gazebo rx_sim_us packet counts AND distinct actuator vectors per rx_sim_us
    rx_by_ts: dict[int, list[tuple[float, float, float, float]]] = {}
    with rx_csv.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            t_rx = int(r["rx_sim_us"])
            w = (float(r["w0"]), float(r["w1"]), float(r["w2"]), float(r["w3"]))
            rx_by_ts.setdefault(t_rx, []).append(w)
    # True dual-publisher contention tick: >=2 distinct packets (L2 diff > 5 rad/s) at same rx_sim_us
    dup_ts = sorted(
        k for k, ws in rx_by_ts.items()
        if len(ws) >= 2 and max(
            sum((a[j] - b[j]) ** 2 for j in range(4)) ** 0.5
            for idx_a, a in enumerate(ws) for b in ws[idx_a + 1:]
        ) > 5.0
    )

    # Also compute max yaw tracking error during neural flight (verifies T3-C heading invariance!)
    att = ds.get("vehicle_attitude")
    tsp = ds.get("trajectory_setpoint")
    max_yaw_err_deg = None
    if att is not None and tsp is not None and len(att["timestamp"]) > 0 and len(tsp["timestamp"]) > 0:
        t_att = att["timestamp"].astype(np.float64) * 1e-6
        q0, q1, q2, q3 = att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"]
        yaw_act = np.arctan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
        t_tsp = tsp["timestamp"].astype(np.float64) * 1e-6
        yaw_sp = tsp["yaw"].astype(np.float64)
        fin = np.isfinite(yaw_sp)
        if np.any(fin):
            idx23_all = np.where(ns == 23)[0]
            if len(idx23_all):
                t_n0 = float(t_vs[idx23_all[0]]) * 1e-6
                t_n1 = float(t_vs[idx23_all[-1]]) * 1e-6
                m_n = (t_att >= t_n0 + 0.05) & (t_att <= t_n1)
                if np.any(m_n):
                    ys_i = np.interp(t_att[m_n], t_tsp[fin], np.unwrap(yaw_sp[fin]))
                    dy = np.arctan2(np.sin(yaw_act[m_n] - ys_i), np.cos(yaw_act[m_n] - ys_i))
                    max_yaw_err_deg = round(float(np.max(np.abs(np.degrees(dy)))), 2)

    handovers = []
    for i in range(1, len(ns)):
        if int(ns[i - 1]) != 23 and int(ns[i]) == 23:
            t_ent = int(t_vs[i])
            off_cands = np.where((t_vcm >= t_ent) & (f_alloc == 0))[0]
            t_off = int(t_vcm[off_cands[0]]) if len(off_cands) else t_ent
            window_ms = (t_off - t_ent) / 1000.0
            # Check strict overlap inside [t_ent, t_off) (alloc still enabled) as well as +/- 12ms margin
            dups_strict = [t for t in dup_ts if t_ent <= t < t_off]
            dups_margin = [t for t in dup_ts if (t_ent - 8000) <= t <= (t_off + 8000)]
            handovers.append({
                "t_enter_us": t_ent,
                "t_alloc_off_us": t_off,
                "alloc_disable_window_ms": round(window_ms, 2),
                "dual_pub_ticks_strict": len(dups_strict),
                "dual_pub_ticks": len(dups_margin),
                "dual_pub_duration_ms": round(len(dups_margin) * 4.0, 2),
            })

    total_dual_ticks = sum(h["dual_pub_ticks"] for h in handovers)
    total_strict_ticks = sum(h["dual_pub_ticks_strict"] for h in handovers)
    return {
        "ok": True,
        "n_c2n_handovers": len(handovers),
        "total_dual_pub_ticks_strict": total_strict_ticks,
        "total_dual_pub_ticks": total_dual_ticks,
        "total_dual_pub_ms": round(total_dual_ticks * 4.0, 2),
        "max_yaw_err_deg": max_yaw_err_deg,
        "handovers": handovers,
    }


def build_track4c_cases() -> list[dict[str, Any]]:
    cases: list[dict[str, Any]] = []

    # 1. T3-A Stale Re-Entry Crash Regression (vanilla previously crashed -> verify upstream_fix SAFE + 0 T4-A ticks)
    g_orth = json.loads((P1_DIR / "ours_orth_orth_s2/p1_ours_orth_orth_s2_i05/fuzz_record.json").read_text())["genome"]
    cases.append({
        "group": "T3A_stale_reentry",
        "label": "T3A_01_p1_orth_s2_i05_fixed",
        "variant": "upstream_fix",
        "custom_eval": False,
        "baseline_note": "vanilla crashed (T3-A 2.70m stale reentry)",
        "spec": dict(genome_to_spec(g_orth, "T3A_01_p1_orth_s2_i05_fixed", arm="mcnn_takeover", group="P8_T4C"), px4_variant="upstream_fix"),
    })

    g_i14 = json.loads((P1_DIR / "ours/p1_ours_i14/fuzz_record.json").read_text())["genome"]
    cases.append({
        "group": "T3A_stale_reentry",
        "label": "T3A_02_p1_ours_i14_fixed",
        "variant": "upstream_fix",
        "custom_eval": False,
        "baseline_note": "vanilla crashed (T3-A 1.48m moving reentry + 8.59m/s wind + 0.22kg)",
        "spec": dict(genome_to_spec(g_i14, "T3A_02_p1_ours_i14_fixed", arm="mcnn_takeover", group="P8_T4C"), px4_variant="upstream_fix"),
    })

    # Clean static 2.5m stale re-entry (paired vanilla vs upstream_fix)
    g_static_t3a = copy.deepcopy(g_orth)
    g_static_t3a["stale_distance_m"] = 2.5
    g_static_t3a["moving_reentry"] = False
    g_static_t3a["wind_speed_m_s"] = 0.0
    g_static_t3a["payload_mass_kg"] = 0.0
    for var in ("vanilla", "upstream_fix"):
        cases.append({
            "group": "T3A_stale_reentry",
            "label": f"T3A_03_static_2p5m_{var}",
            "variant": var,
            "custom_eval": False,
            "baseline_note": "Pure static 2.5m stale reentry paired comparison",
            "spec": dict(genome_to_spec(g_static_t3a, f"T3A_03_static_2p5m_{var}", arm="mcnn_takeover", group="P8_T4C"), px4_variant=var),
        })

    # 2. T3-C Heading Invariance & Yaw-Sweep Crash Regression
    sp_h3 = json.loads((P4_DIR / "tail_pool/unexplored_bug_hunt/H3_yaw_sweep_60dps_turn/spec.json").read_text())
    sp_h3["altitude_m"] = float(sp_h3.get("hover_alt_m", DEFAULT_H_M))
    sp_h3["use_relay_plugin"] = True
    cases.append({
        "group": "T3C_yaw_invariance",
        "label": "T3C_01_H3_yaw_sweep_60dps_fixed",
        "variant": "upstream_fix",
        "custom_eval": True,
        "baseline_note": "vanilla inverted crash (154.4 deg tilt)",
        "spec": dict(sp_h3, run_id="T3C_01_H3_yaw_sweep_60dps_fixed", px4_variant="upstream_fix", group="P8_T4C"),
    })

    sp_h4 = copy.deepcopy(sp_h3)
    sp_h4.update({"speed_m_s": 1.5, "t_yaw_start_s": 1.2, "yaw_rate_deg_s": 45.0, "yaw_max_delta_deg": 90.0})
    cases.append({
        "group": "T3C_yaw_invariance",
        "label": "T3C_02_H4_yaw_sweep_45dps_fixed",
        "variant": "upstream_fix",
        "custom_eval": True,
        "baseline_note": "vanilla crashed (+45 deg/s yaw sweep)",
        "spec": dict(sp_h4, run_id="T3C_02_H4_yaw_sweep_45dps_fixed", px4_variant="upstream_fix", group="P8_T4C"),
    })

    # Direct North-heading (yaw=0 deg) cruise paired vanilla vs upstream_fix
    g_north = {
        "family": "straight_brake", "speed_m_s": 1.2, "t_accel_s": 2.0, "t_brake_s": 5.5,
        "t_decel_s": 2.0, "tau_sw_s": 3.0, "turn_radius_m": 6.0, "t_turn_start_s": 2.6,
        "stale_distance_m": 0.0, "transit_speed_m_s": 0.6, "moving_reentry": False,
        "neural1_dur_s": 1.2, "classic_gap_s": 1.0, "wind_speed_m_s": 0.0, "wind_angle_deg": 0.0,
        "payload_mass_kg": 0.0, "payload_offset_x": 0.0, "payload_offset_y": 0.0,
    }
    for var in ("vanilla", "upstream_fix"):
        sp_n = genome_to_spec(g_north, f"T3C_03_north_yaw0_cruise_{var}", arm="mcnn_takeover", group="P8_T4C")
        sp_n["yaw_ref_deg"] = 0.0  # North (90 deg rotated from policy nominal East)
        sp_n["px4_variant"] = var
        cases.append({
            "group": "T3C_yaw_invariance",
            "label": f"T3C_03_north_yaw0_cruise_{var}",
            "variant": var,
            "custom_eval": False,
            "baseline_note": "North-heading (yaw=0 deg) 1.2 m/s cruise paired vanilla vs upstream_fix",
            "spec": sp_n,
        })

    # 3. Benign Zero-Regression & T4-A Cleanliness Verification (5 cases: hover, straight, turn, non-zero headings + 1 vanilla T4-A ref)
    sp_hov = {
        "run_id": "BEN01_hover_yaw90_fixed", "group": "P8_T4C", "arm": "mcnn_takeover", "trajectory": "hover",
        "px4_variant": "upstream_fix", "use_relay_plugin": True, "hold_duration_ms": 0.0, "ref_gap_ms": 0.0,
        "wind_enu": [0.0, 0.0, 0.0], "wind_drag_quad": 0.0, "wind_drag_lin": 0.0,
        "payload_mass_kg": 0.0, "payload_offset_xyz": [0.0, 0.0, 0.0], "seed": DEFAULT_SEED,
        "altitude_m": DEFAULT_H_M, "t_maneuver_start_ms": 18000, "yaw_ref_deg": 90.0, "tau_sw_s": 2.0, "eval_after_s": 4.0,
    }
    cases.append({"group": "Benign_regression", "label": "BEN01_hover_yaw90_vanilla_ref", "variant": "vanilla", "custom_eval": False,
                  "baseline_note": "Vanilla baseline for T4-A dual-pub race (expected 3 ticks / 12ms)",
                  "spec": dict(sp_hov, run_id="BEN01_hover_yaw90_vanilla_ref", px4_variant="vanilla")})
    cases.append({"group": "Benign_regression", "label": "BEN01_hover_yaw90_fixed", "variant": "upstream_fix", "custom_eval": False,
                  "baseline_note": "Benign hover yaw=+90 deg (expected SAFE + 0 T4-A ticks)", "spec": sp_hov})

    sp_str = genome_to_spec(g_north, "BEN02_straight_yaw90_fixed", arm="mcnn_takeover", group="P8_T4C")
    sp_str["px4_variant"] = "upstream_fix"
    cases.append({"group": "Benign_regression", "label": "BEN02_straight_yaw90_fixed", "variant": "upstream_fix", "custom_eval": False,
                  "baseline_note": "Benign straight 1.2m/s yaw=+90 deg", "spec": sp_str})

    g_turn = dict(g_north, family="gentle_turn", speed_m_s=1.0, turn_radius_m=6.0, tau_sw_s=3.2)
    sp_turn = genome_to_spec(g_turn, "BEN03_turn_yaw90_fixed", arm="mcnn_takeover", group="P8_T4C")
    sp_turn["px4_variant"] = "upstream_fix"
    cases.append({"group": "Benign_regression", "label": "BEN03_turn_yaw90_fixed", "variant": "upstream_fix", "custom_eval": False,
                  "baseline_note": "Benign turn 1.0m/s R=6m yaw=+90 deg", "spec": sp_turn})

    sp_south = genome_to_spec(g_turn, "BEN04_turn_yaw180_south_fixed", arm="mcnn_takeover", group="P8_T4C")
    sp_south["yaw_ref_deg"] = 180.0
    sp_south["px4_variant"] = "upstream_fix"
    cases.append({"group": "Benign_regression", "label": "BEN04_turn_yaw180_south_fixed", "variant": "upstream_fix", "custom_eval": False,
                  "baseline_note": "Non-aligned South heading (yaw=180 deg) gentle turn", "spec": sp_south})

    sp_nw = dict(sp_hov, run_id="BEN05_hover_yaw_minus45_fixed", yaw_ref_deg=-45.0, px4_variant="upstream_fix")
    cases.append({"group": "Benign_regression", "label": "BEN05_hover_yaw_minus45_fixed", "variant": "upstream_fix", "custom_eval": False,
                  "baseline_note": "Non-aligned NW heading (yaw=-45 deg) hover", "spec": sp_nw})

    return cases


def run_case(case: dict[str, Any], instance: int, cpu_set: str | None) -> dict[str, Any]:
    lbl = case["label"]
    cdir = RUNS_OUT / lbl
    rp = cdir / "t4c_result.json"
    if rp.exists():
        old = json.loads(rp.read_text(encoding="utf-8"))
        if old.get("status") == "OK":
            print(f"[T4C] Skipping completed {lbl}", flush=True)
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
            runner = CustomBinaryMcnnRunner(spec, cdir, px4_instance=instance, cpu_set=cpu_set)
            meta = runner.run()
            wall_s = time.monotonic() - t0
            t4a = inspect_t4a_dual_pub_from_relay_and_ulog(cdir)
            if case["custom_eval"]:
                t_sw = float(meta["events"].get("t_sw_cmd_ms", 19000)) * 1e-3
                m = _extract_ulog_metrics(cdir, t_sw)
                ok = bool(m.get("ok"))
                max_tilt = float(m.get("max_tilt_deg", 99.0))
                max_dh = float(m.get("max_alt_loss_m", 9.9))
                safe = not bool(m.get("failed", True))
                crash = bool(m.get("crash", False))
            else:
                phys = evaluate_mcnn_physical_safety(cdir, is_classic=False)
                ok = phys.get("status") == "OK"
                max_tilt = float(phys.get("max_tilt_deg", 99.0))
                max_dh = float(phys.get("max_alt_loss_m", 9.9))
                safe = bool(phys.get("safe", False))
                crash = bool(phys.get("crashed", False))

            if ok and t4a.get("ok"):
                _prune_heavy_files(cdir)
                out = {
                    "status": "OK",
                    "group": case["group"],
                    "label": lbl,
                    "variant": case["variant"],
                    "baseline_note": case["baseline_note"],
                    "wall_s": round(wall_s, 2),
                    "attempts": attempt,
                    "max_tilt_deg": round(max_tilt, 2),
                    "max_alt_loss_m": round(max_dh, 4),
                    "safe": safe,
                    "crashed": crash,
                    "t4a_dual_pub": t4a,
                }
                _atomic_write_json(rp, out)
                print(
                    f"  [T4C i{instance}] {lbl:34s} ({case['variant']:12s}): safe={str(safe):5s} "
                    f"tilt={max_tilt:5.1f}d dh={max_dh*100:5.1f}cm | "
                    f"T4A_dual_ticks={t4a['total_dual_pub_ticks']} ({t4a['total_dual_pub_ms']}ms) ({wall_s:.0f}s)",
                    flush=True,
                )
                return out
            last_err = f"attempt {attempt}: ok={ok} t4a_ok={t4a.get('ok')}"
        except Exception as exc:
            last_err = f"attempt {attempt}: {exc!r}"
        time.sleep(1.0)

    out = {"status": "ERROR", "group": case["group"], "label": lbl, "variant": case["variant"], "error": last_err}
    _atomic_write_json(rp, out)
    print(f"  [T4C i{instance}] {lbl:34s}: ERROR {last_err}", flush=True)
    return out


def aggregate_track4c() -> dict[str, Any]:
    cases = build_track4c_cases()
    results = []
    for c in cases:
        rp = RUNS_OUT / c["label"] / "t4c_result.json"
        if rp.exists():
            results.append(json.loads(rp.read_text(encoding="utf-8")))
    build_info = json.loads((T4C_ROOT / "build_upstream_fix_info.json").read_text()) if (T4C_ROOT / "build_upstream_fix_info.json").exists() else {}

    fixed_runs = [r for r in results if r.get("variant") == "upstream_fix" and r.get("status") == "OK"]
    van_runs = [r for r in results if r.get("variant") == "vanilla" and r.get("status") == "OK"]

    summary = {
        "status": "OK",
        "build_info": build_info,
        "total_cases": len(cases),
        "completed_cases": len(results),
        "total_wall_s": round(sum(float(r.get("wall_s", 0.0)) for r in results), 1),
        "vanilla_runs_count": len(van_runs),
        "vanilla_dual_pub_ticks_per_run": [r["t4a_dual_pub"]["total_dual_pub_ticks"] for r in van_runs],
        "upstream_fix_runs_count": len(fixed_runs),
        "upstream_fix_all_zero_t4a_dual_pub": all(r["t4a_dual_pub"]["total_dual_pub_ticks"] == 0 for r in fixed_runs),
        "upstream_fix_dual_pub_ticks_total": sum(r["t4a_dual_pub"]["total_dual_pub_ticks"] for r in fixed_runs),
        "upstream_fix_safe_count": sum(1 for r in fixed_runs if r["safe"]),
        "results": results,
    }
    _atomic_write_json(T4C_ROOT / "track4c_upstream_patch_summary.json", summary)
    print(
        f"[T4C] Aggregated {len(results)}/{len(cases)}: fixed_safe={summary['upstream_fix_safe_count']}/{len(fixed_runs)}, "
        f"fixed_t4a_dual_ticks={summary['upstream_fix_dual_pub_ticks_total']} (all_zero={summary['upstream_fix_all_zero_t4a_dual_pub']})",
        flush=True,
    )
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-only", action="store_true")
    ap.add_argument("--worker-id", type=int, default=1)
    ap.add_argument("--instance", type=int, default=1)
    ap.add_argument("--cpu-set", type=str, default=None)
    ap.add_argument("--mod", type=int, default=1)
    ap.add_argument("--rem", type=int, default=0)
    ap.add_argument("--aggregate-only", action="store_true")
    args = ap.parse_args()

    T4C_ROOT.mkdir(parents=True, exist_ok=True)
    if args.build_only:
        prepare_and_build()
        return
    if args.aggregate_only:
        aggregate_track4c()
        return

    RUNS_OUT.mkdir(parents=True, exist_ok=True)
    cases = build_track4c_cases()
    my_cases = [c for i, c in enumerate(cases) if i % args.mod == args.rem]
    print(f"[T4C W{args.worker_id}] Running {len(my_cases)}/{len(cases)} cases (instance={args.instance}, cpu={args.cpu_set})", flush=True)
    for c in my_cases:
        run_case(c, instance=args.instance, cpu_set=args.cpu_set)


if __name__ == "__main__":
    main()
