#!/usr/bin/env python3
"""
Unified environment SDF generator (x500 + IN-3 steady wind/gust + IN-4 payload/CoG/thrust sag)
and 4D continuous 3D trajectory generator (IN-1 + IN-2) for PX4 Stage 1 exploration.

Strictly zero motor interception and zero PX4 source edits:
  - Uses standard Gazebo `gz-sim-multicopter-motor-model-system` for both mc_nn_control and mc_raptor.
  - Scales `<motorConstant>` by `(1 - thrust_sag)` for normal battery/propulsion sag tolerance (IN-4).
  - Attaches fixed payload link at `payload_offset_xyz` for mass & CoG offset tolerance (IN-4).
  - Attaches `libPx4EnvWindPlugin.so` (pure world aerodynamic force on `base_link`) for IN-3 wind & gusts.
"""

from __future__ import annotations

import hashlib
import math
import re
from pathlib import Path
from typing import Any

import numpy as np

STAGE1_ROOT = Path("/home/car/uav_handover/uav_lab/.local/forward-method-explore-20261204/px4_stage1")
STAGE2_ROOT = Path("/home/car/uav_handover/uav_lab/.local/forward-method-explore-20261204/px4_stage2")
PAPER_ROOT = Path("/home/car/uav_handover/uav_lab/.local/forward-method-explore-20261204/px4_paper")
PHASE2_QD_ROOT = Path("/home/car/uav_handover/uav_lab/.local/forward-method-explore-20261204/px4_phase2_qd")
PLUGIN_BUILD_DIR = STAGE1_ROOT / "plugin" / "build"

# Single source of truth for stack-calibrated legal 4D search space bounds
STACK_BOUNDS: dict[str, dict[str, Any]] = {
    "mc_nn_control": {
        "yaw_init_deg": 90.0,
        "speed_min": 0.4,
        "speed_max": 4.2,
        "radius_max": 6.5,
        "radius_min": 2.6,
        "max_centripetal_m_s2": 4.8,
        "climb_abs_max": 0.80,
        "yaw_off_abs_max": 60.0,
        "yaw_sweep_abs_max": 35.0,
        "tau_sw1_min": 1.20,
        "tau_sw1_max": 3.40,
        "dwell_min": 0.50,
        "dwell_max": 1.30,
        "gap_min": 0.40,
        "gap_max": 1.10,
        "wind_spd_max": 7.5,
        "wind_vz_abs_max": 0.80,
        "gust_spd_max": 6.5,
        "gust_off_min": -0.35,
        "gust_off_max": 0.45,
        "payload_max": 0.45,
        "cog_abs_max": 0.025,
        "sag_max": 0.16,
    },
    "mc_raptor": {
        "yaw_init_deg": 96.0,
        "speed_min": 0.4,
        "speed_max": 3.2,
        "radius_max": 5.0,
        "radius_min": 2.2,
        "max_centripetal_m_s2": 4.5,
        "climb_abs_max": 0.65,
        "yaw_off_abs_max": 60.0,
        "yaw_sweep_abs_max": 30.0,
        "tau_sw1_min": 1.20,
        "tau_sw1_max": 3.40,
        "dwell_min": 0.50,
        "dwell_max": 1.30,
        "gap_min": 0.40,
        "gap_max": 1.10,
        "wind_spd_max": 6.5,
        "wind_vz_abs_max": 0.60,
        "gust_spd_max": 6.0,
        "gust_off_min": -0.35,
        "gust_off_max": 0.45,
        "payload_max": 0.36,
        "cog_abs_max": 0.020,
        "sag_max": 0.14,
    },
}

MCNN_CLEANROOM = Path(
    "/home/car/.gemini/antigravity/brain/f3411c4c-de3d-4f87-af9b-8c4e4c7218d2/scratch/px4_mcnn_cleanroom"
)
MCNN_PX4_DIR = MCNN_CLEANROOM / "PX4-Autopilot"
MCNN_VANILLA_BIN = MCNN_CLEANROOM / "bins/vanilla/px4"
MCNN_ETC_DIR = MCNN_CLEANROOM / "bins/etc"

RAPTOR_PX4_DIR = Path("/home/car/uav_handover/uav_lab/.local/checkouts/px4-raptor")
RAPTOR_BUILD_DIR = RAPTOR_PX4_DIR / "build/px4_sitl_raptor"
RAPTOR_BIN = RAPTOR_BUILD_DIR / "bin/px4"
RAPTOR_POLICY_TAR = RAPTOR_PX4_DIR / "src/modules/mc_raptor/blob/policy.tar"

BASE_MOTOR_CONSTANT = 8.54858e-06
NOMINAL_ALT_M = 4.0
MANEUVER_START_SIM_S = 18.0
WIND_RAMP_START_S = 13.5
WIND_RAMP_DUR_S = 2.0
RAPTOR_MANEUVER_START_SIM_S = 26.5
RAPTOR_WIND_RAMP_START_S = 19.5
DEFAULT_WIND_DRAG_QUAD = 0.08


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def generate_env_x500_model_dir(
    px4_dir: Path,
    out_models_root: Path,
    model_dir_name: str = "x500",
    thrust_sag: float = 0.0,
    payload_mass_kg: float = 0.0,
    payload_offset_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
    wind_enu: tuple[float, float, float] = (0.0, 0.0, 0.0),
    wind_drag_quad: float = DEFAULT_WIND_DRAG_QUAD,
    wind_ramp_start_s: float = WIND_RAMP_START_S,
    wind_ramp_dur_s: float = WIND_RAMP_DUR_S,
    gust_enu: tuple[float, float, float] = (0.0, 0.0, 0.0),
    gust_start_s: float = -1.0,
    gust_dur_s: float = 0.0,
    wind_log_path: Path | None = None,
) -> Path:
    """
    Generate standard `x500` SDF model directory (using official `gz-sim-multicopter-motor-model-system`)
    with IN-3 aerodynamic wind/gust plugin and IN-4 payload mass, CoG offset, and thrust sag.
    """
    src_x500 = px4_dir / "Tools/simulation/gz/models/x500/model.sdf"
    sdf_text = src_x500.read_text(encoding="utf-8")
    sdf_text = sdf_text.replace("<model name='x500'>", f"<model name='{model_dir_name}'>", 1)

    # IN-4: battery voltage / propulsion thrust sag -> scale motorConstant uniformly across all 4 rotors
    sag = max(0.0, min(0.35, float(thrust_sag)))
    if sag > 1e-6:
        new_km = BASE_MOTOR_CONSTANT * (1.0 - sag)
        sdf_text, n_rep = re.subn(
            r"<motorConstant>[^<]+</motorConstant>",
            f"<motorConstant>{new_km:.8e}</motorConstant>",
            sdf_text,
        )
        assert n_rep == 4, f"Expected 4 <motorConstant> tags in x500/model.sdf, replaced {n_rep}"

    extra_blocks: list[str] = []

    # IN-4: payload mass & CoG offset (fixed rigid payload attached to base_link)
    pmass = float(payload_mass_kg)
    if pmass > 1e-6:
        px, py, pz = (float(v) for v in payload_offset_xyz)
        ixx = pmass * (0.06**2 + 0.06**2) / 12.0
        extra_blocks.append(
            f"""    <link name="payload_offset_link">
      <pose>{px:.5f} {py:.5f} {pz:.5f} 0 0 0</pose>
      <inertial>
        <mass>{pmass:.5f}</mass>
        <inertia>
          <ixx>{ixx:.8f}</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>{ixx:.8f}</iyy><iyz>0</iyz>
          <izz>{ixx:.8f}</izz>
        </inertia>
      </inertial>
    </link>
    <joint name="payload_offset_joint" type="fixed">
      <parent>base_link</parent>
      <child>payload_offset_link</child>
    </joint>"""
        )

    # IN-3: pure aerodynamic steady wind + transient raised-cosine gust (zero motor interception!)
    has_wind = any(abs(float(v)) > 1e-6 for v in wind_enu)
    has_gust = float(gust_dur_s) > 1e-6 and float(gust_start_s) >= 0.0 and any(abs(float(v)) > 1e-6 for v in gust_enu)
    if has_wind or has_gust or wind_log_path is not None:
        wx, wy, wz = (float(v) for v in wind_enu)
        gx, gy, gz = (float(v) for v in gust_enu)
        log_tag = f"      <log_path>{wind_log_path}</log_path>\n" if wind_log_path else ""
        extra_blocks.append(
            f"""    <plugin filename="libPx4EnvWindPlugin.so"
      name="px4_env_wind::Px4EnvWindPlugin">
      <wind_vx>{wx:.6f}</wind_vx>
      <wind_vy>{wy:.6f}</wind_vy>
      <wind_vz>{wz:.6f}</wind_vz>
      <wind_drag_quad>{float(wind_drag_quad):.6f}</wind_drag_quad>
      <wind_drag_lin>0.0</wind_drag_lin>
      <wind_ramp_start_s>{float(wind_ramp_start_s):.4f}</wind_ramp_start_s>
      <wind_ramp_dur_s>{float(wind_ramp_dur_s):.4f}</wind_ramp_dur_s>
      <gust_vx>{gx:.6f}</gust_vx>
      <gust_vy>{gy:.6f}</gust_vy>
      <gust_vz>{gz:.6f}</gust_vz>
      <gust_start_s>{float(gust_start_s):.4f}</gust_start_s>
      <gust_dur_s>{float(gust_dur_s):.4f}</gust_dur_s>
{log_tag}    </plugin>"""
        )

    if extra_blocks:
        sdf_text = sdf_text.replace("  </model>", "\n".join(extra_blocks) + "\n  </model>", 1)

    model_dir = out_models_root / model_dir_name
    model_dir.mkdir(parents=True, exist_ok=True)
    (model_dir / "model.sdf").write_text(sdf_text, encoding="utf-8")
    (model_dir / "model.config").write_text(
        f"""<?xml version="1.0"?>
<model>
  <name>{model_dir_name}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Standard x500 with external IN-3/IN-4 physical environment</description>
</model>
""",
        encoding="utf-8",
    )
    return model_dir


def generate_env_world_sdf(
    px4_dir: Path,
    out_path: Path,
    world_name: str = "stage1_world",
    include_model_dir: str | None = None,
    include_model_instance: str | None = None,
    spawn_pose: tuple[float, float, float, float, float, float] = (0.0, 0.0, 0.24, 0.0, 0.0, 0.0),
) -> Path:
    src_world = px4_dir / "Tools/simulation/gz/worlds/default.sdf"
    text = src_world.read_text(encoding="utf-8")
    text = text.replace('<world name="default">', f'<world name="{world_name}">', 1)
    if include_model_dir and include_model_instance:
        x, y, z, r, p, yw = spawn_pose
        inc = (
            f"    <include>\n"
            f"      <uri>model://{include_model_dir}</uri>\n"
            f"      <name>{include_model_instance}</name>\n"
            f"      <pose>{x:.4f} {y:.4f} {z:.4f} {r:.6f} {p:.6f} {yw:.6f}</pose>\n"
            f"    </include>\n"
        )
        text = text.replace("  </world>", inc + "  </world>", 1)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(text, encoding="utf-8")
    return out_path


# =============================================================================
# Unified 4D Continuous 3D Trajectory Evaluator (IN-1 + IN-2)
# =============================================================================


def _smooth_ramp_1d(t: float, t_accel: float, v_max: float) -> tuple[float, float, float]:
    """C1 cosine velocity ramp from 0 to v_max over t_accel."""
    if t <= 0.0:
        return 0.0, 0.0, 0.0
    if t < t_accel:
        w = math.pi / t_accel
        v = 0.5 * v_max * (1.0 - math.cos(w * t))
        a = 0.5 * v_max * w * math.sin(w * t)
        x = 0.5 * v_max * (t - math.sin(w * t) / w)
        return x, v, a
    x_end = 0.5 * v_max * t_accel
    return x_end + v_max * (t - t_accel), v_max, 0.0


def _smooth_step(t: float, t0: float, dur: float, delta: float) -> tuple[float, float, float]:
    """C1 cosine position transition of amplitude `delta` over [t0, t0 + dur]."""
    if dur <= 1e-6 or abs(delta) <= 1e-9:
        return (delta if t >= t0 else 0.0), 0.0, 0.0
    if t <= t0:
        return 0.0, 0.0, 0.0
    if t >= t0 + dur:
        return delta, 0.0, 0.0
    u = (t - t0) / dur
    w = math.pi / dur
    pos = 0.5 * delta * (1.0 - math.cos(math.pi * u))
    vel = 0.5 * delta * w * math.sin(math.pi * u)
    acc = 0.5 * delta * (w * w) * math.cos(math.pi * u)
    return pos, vel, acc


def _rot2d(fwd: float, right: float, angle_rad: float) -> tuple[float, float]:
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return c * fwd - s * right, s * fwd + c * right


def scenario_schedule(sc: dict[str, Any]) -> dict[str, float]:
    """Return key profile times (in maneuver time tau >= 0) for K=1 or K=2."""
    k = int(sc.get("k_switches", 1))
    tau_sw1 = float(sc["tau_sw1_s"])
    eval_after = float(sc.get("eval_after_s", 4.0))
    if k == 2:
        dwell = float(sc.get("dwell_s", 1.0))
        gap = float(sc.get("gap_s", 0.8))
        tau_exit1 = tau_sw1 + dwell
        tau_sw2 = tau_exit1 + gap
        tau_end = tau_sw2 + eval_after
        return {
            "k_switches": 2,
            "tau_sw1_s": tau_sw1,
            "tau_exit1_s": tau_exit1,
            "tau_sw2_s": tau_sw2,
            "tau_end_s": tau_end,
        }
    return {
        "k_switches": 1,
        "tau_sw1_s": tau_sw1,
        "tau_exit1_s": -1.0,
        "tau_sw2_s": -1.0,
        "tau_end_s": tau_sw1 + eval_after,
    }


def eval_3d_trajectory(
    sc: dict[str, Any],
    tau: float,
    origin_ned: tuple[float, float, float] = (0.0, 0.0, -NOMINAL_ALT_M),
) -> dict[str, Any]:
    """
    Deterministic smooth 3D trajectory reference in PX4 NED frame at maneuver time tau >= 0.
    Supports:
      - `straight_3d`: smooth accel -> cruise -> smooth brake (+ optional climb/descent & yaw sweep)
      - `turn_3d`: smooth accel -> circular turn (radius R, sign +-1) -> smooth tangent brake (+ 3D z & yaw)
      - `s_curve_3d`: smooth accel -> right/left arc -> reverse arc -> smooth brake (+ 3D z & yaw)

    `path_az_deg`: horizontal direction of initial forward leg in NED degrees (0=North, 90=East).
    `yaw_init_deg`: initial vehicle yaw in NED degrees.
    `yaw_sweep_deg`: smooth yaw change over maneuver (natural heading variation along 3D path).
    `climb_z_m`: +up altitude change in meters (positive climbs higher -> NED z becomes more negative).
    """
    tau = max(0.0, float(tau))
    maneuver = str(sc.get("maneuver", "straight_3d"))
    v = float(sc.get("speed_m_s", 1.0))
    t_acc = float(sc.get("t_accel_s", 2.0))
    t_brake = float(sc.get("t_brake_s", 5.5))
    t_dec = float(sc.get("t_decel_s", 1.6))
    path_az_rad = math.radians(float(sc.get("path_az_deg", sc.get("yaw_init_deg", 90.0))))
    yaw_init_rad = math.radians(float(sc.get("yaw_init_deg", 90.0)))
    yaw_sweep_rad = math.radians(float(sc.get("yaw_sweep_deg", 0.0)))
    climb_z = float(sc.get("climb_z_m", 0.0))  # +up in meters

    if maneuver == "straight_3d":
        if tau <= t_brake:
            xf, vf, af = _smooth_ramp_1d(tau, t_acc, v)
        else:
            xb, _, _ = _smooth_ramp_1d(t_brake, t_acc, v)
            dt = tau - t_brake
            if dt < t_dec:
                w = math.pi / t_dec
                vf = 0.5 * v * (1.0 + math.cos(w * dt))
                af = -0.5 * v * w * math.sin(w * dt)
                xf = xb + 0.5 * v * (dt + math.sin(w * dt) / w)
            else:
                xf = xb + 0.5 * v * t_dec
                vf, af = 0.0, 0.0
        xr, vr, ar = 0.0, 0.0, 0.0

    elif maneuver == "turn_3d":
        t_turn = float(sc.get("t_turn_start_s", max(t_acc, 2.0)))
        radius = max(1.0, float(sc.get("turn_radius_m", 3.5)))
        sgn = 1.0 if float(sc.get("turn_sign", 1.0)) >= 0 else -1.0
        if tau <= t_turn:
            xf, vf, af = _smooth_ramp_1d(tau, t_acc, v)
            xr, vr, ar = 0.0, 0.0, 0.0
        else:
            x0, _, _ = _smooth_ramp_1d(t_turn, t_acc, v)
            omega = v / radius
            if tau <= t_brake:
                dt = tau - t_turn
                th = omega * dt
                xf = x0 + radius * math.sin(th)
                xr = sgn * radius * (1.0 - math.cos(th))
                vf = v * math.cos(th)
                vr = sgn * v * math.sin(th)
                af = -v * omega * math.sin(th)
                ar = sgn * v * omega * math.cos(th)
            else:
                th_b = omega * (t_brake - t_turn)
                xb = x0 + radius * math.sin(th_b)
                yb = sgn * radius * (1.0 - math.cos(th_b))
                tx = math.cos(th_b)
                ty = sgn * math.sin(th_b)
                dt = tau - t_brake
                if dt < t_dec:
                    w = math.pi / t_dec
                    spd = 0.5 * v * (1.0 + math.cos(w * dt))
                    acc_t = -0.5 * v * w * math.sin(w * dt)
                    s = 0.5 * v * (dt + math.sin(w * dt) / w)
                else:
                    spd, acc_t, s = 0.0, 0.0, 0.5 * v * t_dec
                xf = xb + s * tx
                xr = yb + s * ty
                vf = spd * tx
                vr = spd * ty
                af = acc_t * tx
                ar = acc_t * ty

    elif maneuver == "s_curve_3d":
        t_turn = float(sc.get("t_turn_start_s", max(t_acc, 1.8)))
        radius = max(1.2, float(sc.get("turn_radius_m", 3.0)))
        sgn = 1.0 if float(sc.get("turn_sign", 1.0)) >= 0 else -1.0
        t_mid = float(sc.get("t_scurve_mid_s", t_turn + 1.6))
        if tau <= t_turn:
            xf, vf, af = _smooth_ramp_1d(tau, t_acc, v)
            xr, vr, ar = 0.0, 0.0, 0.0
        else:
            x0, _, _ = _smooth_ramp_1d(t_turn, t_acc, v)
            omega = v / radius
            if tau <= t_mid:
                dt = tau - t_turn
                th = omega * dt
                xf = x0 + radius * math.sin(th)
                xr = sgn * radius * (1.0 - math.cos(th))
                vf = v * math.cos(th)
                vr = sgn * v * math.sin(th)
                af = -v * omega * math.sin(th)
                ar = sgn * v * omega * math.cos(th)
            else:
                th1 = omega * (t_mid - t_turn)
                xm = x0 + radius * math.sin(th1)
                ym = sgn * radius * (1.0 - math.cos(th1))
                tx1 = math.cos(th1)
                ty1 = sgn * math.sin(th1)
                # Reverse turn normal (opposite side of tangent)
                nx1 = sgn * math.sin(th1)
                ny1 = -sgn * math.cos(th1)
                if tau <= t_brake:
                    dt = tau - t_mid
                    psi = omega * dt
                    xf = xm + radius * (math.sin(psi) * tx1 + (1.0 - math.cos(psi)) * nx1)
                    xr = ym + radius * (math.sin(psi) * ty1 + (1.0 - math.cos(psi)) * ny1)
                    vf = v * (math.cos(psi) * tx1 + math.sin(psi) * nx1)
                    vr = v * (math.cos(psi) * ty1 + math.sin(psi) * ny1)
                    af = v * omega * (-math.sin(psi) * tx1 + math.cos(psi) * nx1)
                    ar = v * omega * (-math.sin(psi) * ty1 + math.cos(psi) * ny1)
                else:
                    psi_b = omega * (t_brake - t_mid)
                    xb = xm + radius * (math.sin(psi_b) * tx1 + (1.0 - math.cos(psi_b)) * nx1)
                    yb = ym + radius * (math.sin(psi_b) * ty1 + (1.0 - math.cos(psi_b)) * ny1)
                    tx2 = math.cos(psi_b) * tx1 + math.sin(psi_b) * nx1
                    ty2 = math.cos(psi_b) * ty1 + math.sin(psi_b) * ny1
                    dt = tau - t_brake
                    if dt < t_dec:
                        w = math.pi / t_dec
                        spd = 0.5 * v * (1.0 + math.cos(w * dt))
                        acc_t = -0.5 * v * w * math.sin(w * dt)
                        s = 0.5 * v * (dt + math.sin(w * dt) / w)
                    else:
                        spd, acc_t, s = 0.0, 0.0, 0.5 * v * t_dec
                    xf = xb + s * tx2
                    xr = yb + s * ty2
                    vf = spd * tx2
                    vr = spd * ty2
                    af = acc_t * tx2
                    ar = acc_t * ty2
    else:
        raise ValueError(f"Unknown maneuver: {maneuver}")

    # Vertical 3D profile: smooth cosine transition over [0.5, t_brake]
    z_dur = max(1.5, t_brake - 0.5)
    dz_up, vz_up, az_up = _smooth_step(tau, 0.5, z_dur, climb_z)
    z_ned = origin_ned[2] - dz_up
    vz_ned = -vz_up
    az_ned = -az_up

    # Smooth yaw profile over [0.5, t_brake]
    dyaw, yawspeed, _ = _smooth_step(tau, 0.5, z_dur, yaw_sweep_rad)
    yaw_cmd = yaw_init_rad + dyaw

    px, py = _rot2d(xf, xr, path_az_rad)
    vx, vy = _rot2d(vf, vr, path_az_rad)
    ax, ay = _rot2d(af, ar, path_az_rad)

    return {
        "pos": (origin_ned[0] + px, origin_ned[1] + py, z_ned),
        "vel": (vx, vy, vz_ned),
        "acc": (ax, ay, az_ned),
        "yaw": yaw_cmd,
        "yawspeed": yawspeed,
    }


def sample_planned_path(
    sc: dict[str, Any],
    origin_ned: tuple[float, float, float] = (0.0, 0.0, -NOMINAL_ALT_M),
    dt_s: float = 0.02,
) -> tuple[np.ndarray, np.ndarray]:
    """Return dense (t_grid, pos_ned_grid [N, 3]) along the full maneuver [0, tau_end]."""
    sched = scenario_schedule(sc)
    t_end = sched["tau_end_s"] + 0.5
    ts = np.arange(0.0, t_end + 1e-9, dt_s, dtype=np.float64)
    pts = np.zeros((len(ts), 3), dtype=np.float64)
    for i, t in enumerate(ts):
        pts[i] = eval_3d_trajectory(sc, float(t), origin_ned=origin_ned)["pos"]
    return ts, pts


def scenario_wind_vectors(
    sc: dict[str, Any],
    maneuver_start_sim_s: float = MANEUVER_START_SIM_S,
) -> tuple[tuple[float, float, float], tuple[float, float, float], float, float]:
    """
    Convert IN-3 wind/gust parameters in scenario dict to ENU vectors and exact Gazebo sim time.
    Note: wind_az_deg is in ENU degrees (0=+East, 90=+North).
    gust_start_s is anchored to exact simulation clock: maneuver_start_sim_s + tau_sw1_s + gust_offset_s.
    """
    ws = float(sc.get("wind_speed_m_s", 0.0))
    wa = math.radians(float(sc.get("wind_az_deg", 0.0)))
    wz = float(sc.get("wind_vz_m_s", 0.0))
    wind_enu = (ws * math.cos(wa), ws * math.sin(wa), wz) if (ws > 1e-6 or abs(wz) > 1e-6) else (0.0, 0.0, 0.0)

    gs = float(sc.get("gust_speed_m_s", 0.0))
    ga = math.radians(float(sc.get("gust_az_deg", 0.0)))
    gz = float(sc.get("gust_vz_m_s", 0.0))
    gdur = float(sc.get("gust_dur_s", 0.0))
    goff = float(sc.get("gust_offset_s", 0.0))
    if (gs > 1e-6 or abs(gz) > 1e-6) and gdur > 1e-6:
        gust_enu = (gs * math.cos(ga), gs * math.sin(ga), gz)
        gust_start_s = float(maneuver_start_sim_s) + float(sc["tau_sw1_s"]) + goff
    else:
        gust_enu = (0.0, 0.0, 0.0)
        gust_start_s = -1.0
        gdur = 0.0
    return wind_enu, gust_enu, gust_start_s, gdur
