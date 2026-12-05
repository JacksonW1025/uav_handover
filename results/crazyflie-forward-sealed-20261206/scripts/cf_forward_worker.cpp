#include "cf_plant.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>
#include <vector>

// Pure forward-narrative Crazyflie 2.1 twin worker.
// - Runs 100% unmodified upstream crazyflie-firmware + rl_tools_controller.c + RLtools CPU executor.
// - Zero internal hooks, zero shadow controllers, zero synthetic fault toggles, zero internal contracts.
// - Uses POSIX fork() for bit-exact cross-run memory isolation AND bit-exact matched-prefix twin fork at t_sw1.
// - Reads ONLY external 6-DoF rigid-body state x(t) and overall 4-motor command vector u(t) in [0,1]^4.

static inline double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static inline double wrap_deg(double a) {
  while (a > 180.0) a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

static inline double norm1_4(const float a[4], const float b[4]) {
  double s = 0.0;
  for (int i = 0; i < 4; i++) {
    s += (double)std::fabs(a[i] - b[i]);
  }
  return s;
}

static inline double norm2_4(const float a[4], const float b[4]) {
  double s = 0.0;
  for (int i = 0; i < 4; i++) {
    double d = (double)a[i] - (double)b[i];
    s += d * d;
  }
  return std::sqrt(s);
}

static inline double norminf_4(const float a[4], const float b[4]) {
  double m = 0.0;
  for (int i = 0; i < 4; i++) {
    m = std::max(m, (double)std::fabs(a[i] - b[i]));
  }
  return m;
}

static inline double coll_diff_4(const float a[4], const float b[4]) {
  double ma = 0.25 * (a[0] + a[1] + a[2] + a[3]);
  double mb = 0.25 * (b[0] + b[1] + b[2] + b[3]);
  return std::fabs(ma - mb);
}

static inline double diff_torque_4(const float a[4], const float b[4]) {
  double ma = 0.25 * (a[0] + a[1] + a[2] + a[3]);
  double mb = 0.25 * (b[0] + b[1] + b[2] + b[3]);
  double s = 0.0;
  for (int i = 0; i < 4; i++) {
    double d = ((double)a[i] - ma) - ((double)b[i] - mb);
    s += d * d;
  }
  return std::sqrt(s);
}

struct SimConfig {
  // Official unmodified Crazyflie handover stack selector:
  // 0 = pkt_pid_nowarmup (rlt.gate=0, rlt.motor_warmup=0; official mid-air packet handover PID <-> RLtools)
  // 1 = orig_pid         (rlt.gate=1, rlt.motor_warmup=0, rlt.orig: 1 <-> 0; PID <-> RLtools)
  // 2 = orig_mellinger   (rlt.gate=1, rlt.motor_warmup=0, rlt.orig: 2 <-> 0; Mellinger <-> RLtools)
  // 3 = orig_indi        (rlt.gate=1, rlt.motor_warmup=0, rlt.orig: 3 <-> 0; INDI <-> RLtools)
  // 4 = orig_bresc       (rlt.gate=1, rlt.motor_warmup=0, rlt.orig: 4 <-> 0; Brescianini <-> RLtools)
  // 5 = pkt_pid_default  (rlt.gate=0, rlt.motor_warmup=1; exact out-of-the-box firmware default)
  int stack = 0;

  // IN-1: General 3D 3-waypoint mission (starting from hover at (0,0,z0))
  double z0 = 2.0;
  double dx1 = 1.0, dy1 = 0.0, dz1 = 0.0, v1 = 0.6, yaw1 = 0.0;
  double dx2 = 0.0, dy2 = 1.0, dz2 = 0.0, v2 = 0.6, yaw2 = 0.0;
  double dx3 = -1.0, dy3 = 0.0, dz3 = 0.0, v3 = 0.6, yaw3 = 0.0;
  double blend = 0.3; // corner pass-through speed factor [0, 0.85]

  // IN-2: Continuous switching schedule (K in {1, 2})
  int n_switches = 1;
  double t_sw1 = 2.5;   // first C -> N switch time (s)
  double dt_n1 = 1.0;   // duration in N before N -> C (if n_switches == 2)
  double dt_c2 = 0.6;   // duration in C before second C -> N (if n_switches == 2)

  // IN-3: Continuous 3D steady wind + transient gust
  double wx = 0.0, wy = 0.0, wz = 0.0;
  double gx = 0.0, gy = 0.0, gz = 0.0;
  double t_gust_rel = 0.05; // gust peak relative to t_sw1 (s)
  double gust_dur = 0.35;   // raised-cosine gust total duration (s)

  // IN-4: Normal airframe & propulsion tolerances
  double mass_scale = 1.0;
  double com_x_mm = 0.0;
  double com_y_mm = 0.0;
  double thrust_scale = 1.0;
  double motor_asym = 0.0; // +/- rotor pair efficiency tolerance
};

struct TrajPoint {
  double pos[3];
  double vel[3];
  double acc[3];
  double yaw_deg;
};

struct MissionSpline {
  double t_hover = 1.0;
  double p[4][3];
  double v_knot[4][3];
  double yaw_knot[4];
  double t_knot[4];
  double t_mission_end = 1.0;

  // Sampled 2D reference path every 20 ms for exact cross-track error (CTE)
  std::vector<double> path_x;
  std::vector<double> path_y;
  std::vector<double> path_t;

  void build(const SimConfig &cfg) {
    p[0][0] = 0.0;
    p[0][1] = 0.0;
    p[0][2] = clampd(cfg.z0, 1.0, 3.0);

    double dx[3] = {cfg.dx1, cfg.dx2, cfg.dx3};
    double dy[3] = {cfg.dy1, cfg.dy2, cfg.dy3};
    double dz[3] = {cfg.dz1, cfg.dz2, cfg.dz3};
    double spd[3] = {
      clampd(cfg.v1, 0.20, 2.50),
      clampd(cfg.v2, 0.20, 2.50),
      clampd(cfg.v3, 0.20, 2.50)
    };
    double yaws[4] = {0.0, wrap_deg(cfg.yaw1), wrap_deg(cfg.yaw2), wrap_deg(cfg.yaw3)};

    for (int i = 0; i < 3; i++) {
      p[i + 1][0] = p[i][0] + dx[i];
      p[i + 1][1] = p[i][1] + dy[i];
      p[i + 1][2] = clampd(p[i][2] + dz[i], 1.0, 3.0);
    }

    t_knot[0] = t_hover;
    double seg_dir[3][3];
    double seg_len[3];
    double seg_dur[3];
    for (int i = 0; i < 3; i++) {
      double vx = p[i + 1][0] - p[i][0];
      double vy = p[i + 1][1] - p[i][1];
      double vz = p[i + 1][2] - p[i][2];
      double L = std::sqrt(vx * vx + vy * vy + vz * vz);
      seg_len[i] = L;
      if (L > 1e-4) {
        seg_dir[i][0] = vx / L;
        seg_dir[i][1] = vy / L;
        seg_dir[i][2] = vz / L;
      } else {
        seg_dir[i][0] = seg_dir[i][1] = seg_dir[i][2] = 0.0;
      }
      // Minimum segment duration avoids physically impossible infinite jerk
      seg_dur[i] = std::max(0.9, L / spd[i]);
      t_knot[i + 1] = t_knot[i] + seg_dur[i];
    }
    t_mission_end = t_knot[3];

    for (int k = 0; k < 4; k++) {
      yaw_knot[k] = yaws[k];
      v_knot[k][0] = v_knot[k][1] = v_knot[k][2] = 0.0;
    }

    // Smooth corner velocities at interior waypoints (Catmull-Rom-style bisector scaled by blend)
    double b = clampd(cfg.blend, 0.0, 0.85);
    for (int k = 1; k <= 2; k++) {
      double bx = seg_dir[k - 1][0] + seg_dir[k][0];
      double by = seg_dir[k - 1][1] + seg_dir[k][1];
      double bz = seg_dir[k - 1][2] + seg_dir[k][2];
      double bn = std::sqrt(bx * bx + by * by + bz * bz);
      if (bn > 1e-4 && seg_len[k - 1] > 0.05 && seg_len[k] > 0.05) {
        double v_avg = 0.5 * (seg_len[k - 1] / seg_dur[k - 1] + seg_len[k] / seg_dur[k]);
        double vm = b * v_avg;
        v_knot[k][0] = vm * (bx / bn);
        v_knot[k][1] = vm * (by / bn);
        v_knot[k][2] = vm * (bz / bn);
      }
    }

    // Pre-sample reference XY path at 50 Hz (every 20 ms)
    path_x.clear();
    path_y.clear();
    path_t.clear();
    double t_max_sample = t_mission_end + 4.0;
    for (double t = 0.0; t <= t_max_sample + 1e-6; t += 0.02) {
      TrajPoint tp = eval(t);
      path_x.push_back(tp.pos[0]);
      path_y.push_back(tp.pos[1]);
      path_t.push_back(t);
    }
  }

  TrajPoint eval(double t) const {
    TrajPoint out{};
    if (t <= t_knot[0]) {
      for (int j = 0; j < 3; j++) out.pos[j] = p[0][j];
      out.yaw_deg = yaw_knot[0];
      return out;
    }
    if (t >= t_knot[3]) {
      for (int j = 0; j < 3; j++) out.pos[j] = p[3][j];
      out.yaw_deg = yaw_knot[3];
      return out;
    }
    int seg = 0;
    if (t >= t_knot[2]) seg = 2;
    else if (t >= t_knot[1]) seg = 1;

    double T = t_knot[seg + 1] - t_knot[seg];
    double u = clampd((t - t_knot[seg]) / T, 0.0, 1.0);
    double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;

    // Quintic Hermite interpolation with zero endpoint acceleration (C^2 smooth everywhere)
    // p(u) = p0*h0 + v0*T*h1 + p1*h2 + v1*T*h3
    double h0  = 1.0 - 10.0 * u3 + 15.0 * u4 - 6.0 * u5;
    double h1  = u - 6.0 * u3 + 8.0 * u4 - 3.0 * u5;
    double h2  = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    double h3  = -4.0 * u3 + 7.0 * u4 - 3.0 * u5;

    double dh0 = (-30.0 * u2 + 60.0 * u3 - 30.0 * u4) / T;
    double dh1 = (1.0 - 18.0 * u2 + 32.0 * u3 - 15.0 * u4) / T;
    double dh2 = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / T;
    double dh3 = (-12.0 * u2 + 28.0 * u3 - 15.0 * u4) / T;

    double ddh0 = (-60.0 * u + 180.0 * u2 - 120.0 * u3) / (T * T);
    double ddh1 = (-36.0 * u + 96.0 * u2 - 60.0 * u3) / (T * T);
    double ddh2 = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (T * T);
    double ddh3 = (-24.0 * u + 84.0 * u2 - 60.0 * u3) / (T * T);

    for (int j = 0; j < 3; j++) {
      double p0 = p[seg][j], p1 = p[seg + 1][j];
      double m0 = v_knot[seg][j] * T, m1 = v_knot[seg + 1][j] * T;
      out.pos[j] = p0 * h0 + m0 * h1 + p1 * h2 + m1 * h3;
      out.vel[j] = p0 * dh0 + m0 * dh1 + p1 * dh2 + m1 * dh3;
      out.acc[j] = p0 * ddh0 + m0 * ddh1 + p1 * ddh2 + m1 * ddh3;
    }

    // Smooth shortest-angle yaw interpolation
    double dyaw = wrap_deg(yaw_knot[seg + 1] - yaw_knot[seg]);
    double s_yaw = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    out.yaw_deg = wrap_deg(yaw_knot[seg] + dyaw * s_yaw);
    return out;
  }

  // Local cross-track distance to reference corridor within [t - 2.0s, t + 1.0s]
  double cross_track_xy(double px, double py, double t) const {
    int n = (int)path_t.size();
    if (n == 0) return 0.0;
    int idx_c = (int)std::round(t / 0.02);
    int i0 = std::max(0, idx_c - 100); // t - 2.0 s
    int i1 = std::min(n - 1, idx_c + 50); // t + 1.0 s
    double best_d2 = 1e18;
    for (int i = i0; i <= i1; i++) {
      double dx = px - path_x[i];
      double dy = py - path_y[i];
      double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) best_d2 = d2;
    }
    return std::sqrt(best_d2);
  }
};

static constexpr uint32_t MAX_POST_STEPS = 12000;

struct BranchTrace {
  // 6-DoF four-modality margins over W = [t_sw1, T]
  double rho_z = 1.0;
  double rho_xy = 1.0;
  double rho_theta = 1.0;
  double rho_omega = 1.0;
  double rho_6dof = 1.0;

  bool hard_fail = false;
  int fail_code = 0; // 0=none, 1=ground, 2=flip, 3=nan, 4=z_corr, 5=xy_cte, 6=tilt, 7=omega
  double t_fail = -1.0;

  double max_abs_dz = 0.0;
  double max_dz_up = 0.0;
  double max_dz_down = 0.0;
  double min_z = 99.0;
  double max_cte_xy = 0.0;
  double peak_tilt_deg = 0.0;
  double peak_wz_dps = 0.0;
  double peak_wxy_dps = 0.0;

  uint32_t n_steps = 0;
  float u[MAX_POST_STEPS][4];
  float pos[MAX_POST_STEPS][3];
  float vel[MAX_POST_STEPS][3];
  float omega[MAX_POST_STEPS][3];
  float tilt_deg[MAX_POST_STEPS];
};

struct EntryInfo {
  bool pre_crashed = false;
  double speed_xy = 0.0;
  double speed_3d = 0.0;
  double tilt_deg = 0.0;
  double yaw_deg = 0.0;
  double omega_dps = 0.0;
  double z = 2.0;
  float u_pre[4] = {0, 0, 0, 0};
  double u_mean = 0.0;
  double u_spread = 0.0;
};

static void apply_env(CrazyfliePlant &plant, const SimConfig &cfg, double t_s, double t_sw1) {
  double ramp = clampd(t_s / 0.8, 0.0, 1.0);
  ramp = ramp * ramp * (3.0 - 2.0 * ramp);

  double g_env = 0.0;
  double t_gc = t_sw1 + cfg.t_gust_rel;
  double half_d = std::max(0.05, 0.5 * cfg.gust_dur);
  if (std::fabs(t_s - t_gc) <= half_d) {
    g_env = 0.5 * (1.0 + std::cos(M_PI * (t_s - t_gc) / half_d));
  }

  plant.env.wind_vel[0] = ramp * cfg.wx + g_env * cfg.gx;
  plant.env.wind_vel[1] = ramp * cfg.wy + g_env * cfg.gy;
  plant.env.wind_vel[2] = ramp * cfg.wz + g_env * cfg.gz;

  double mg = CrazyfliePlant::kDyn.mass * plant.env.mass_scale * 9.81;
  plant.env.ext_torque[0] = ramp * mg * (cfg.com_y_mm * 1e-3);
  plant.env.ext_torque[1] = ramp * mg * (cfg.com_x_mm * 1e-3);
  plant.env.ext_torque[2] = 0.0;
}

static bool is_neural_active_schedule(const SimConfig &cfg, uint32_t step, uint32_t sw1_step,
                                      uint32_t exit1_step, uint32_t sw2_step) {
  if (cfg.n_switches <= 1) {
    return step >= sw1_step;
  }
  return (step >= sw1_step && step < exit1_step) || (step >= sw2_step);
}

static void step_firmware_one(const SimConfig &cfg, bool do_handover, uint32_t step, uint64_t now_us,
                              uint32_t sw1_step, uint32_t exit1_step, uint32_t sw2_step,
                              const MissionSpline &mission, CrazyfliePlant &plant,
                              control_t &ctrl, float out_m[4]) {
  sim_set_time_us(now_us);
  double t_s = step * 0.001;
  apply_env(plant, cfg, t_s, cfg.t_sw1);

  bool neural_wanted = do_handover && is_neural_active_schedule(cfg, step, sw1_step, exit1_step, sw2_step);

  // Official unmodified external switching triggers:
  if (cfg.stack == 0 || cfg.stack == 5) {
    // Packet-triggered mid-air handover (rlt.gate=0)
    if (neural_wanted && ((step - sw1_step) % 10 == 0)) {
      rl_tools_controller_packet_received();
    }
  } else {
    // Official rlt.orig mode switching (1=PID, 2=Mellinger, 3=INDI, 4=Brescianini -> 0=Neural)
    if (step % 10 == 1) {
      rl_tools_controller_packet_received();
    }
    int classic_orig = cfg.stack; // 1..4
    sim_set_param_int("rlt.orig", neural_wanted ? 0 : classic_orig);
  }

  TrajPoint tp = mission.eval(t_s);
  state_t fw_state;
  sensorData_t fw_sensors;
  plant.fill_firmware_structs((uint32_t)(now_us / 1000ULL), fw_state, fw_sensors);

  setpoint_t sp{};
  sp.timestamp = (uint32_t)(now_us / 1000ULL);
  sp.mode.x = modeAbs;
  sp.mode.y = modeAbs;
  sp.mode.z = modeAbs;
  sp.mode.yaw = modeAbs;
  sp.position.x = (float)tp.pos[0];
  sp.position.y = (float)tp.pos[1];
  sp.position.z = (float)tp.pos[2];
  sp.velocity.x = (float)tp.vel[0];
  sp.velocity.y = (float)tp.vel[1];
  sp.velocity.z = (float)tp.vel[2];
  sp.acceleration.x = (float)tp.acc[0];
  sp.acceleration.y = (float)tp.acc[1];
  sp.acceleration.z = (float)tp.acc[2];
  sp.attitude.yaw = (float)tp.yaw_deg;

  controllerOutOfTree(&ctrl, &sp, &fw_sensors, &fw_state, step);

  sim_get_motor_ratios(out_m);
  plant.step_rk4(0.001, out_m);
}

static void run_post_branch(const SimConfig &cfg, bool do_handover, uint32_t sw1_step,
                            uint32_t exit1_step, uint32_t sw2_step, uint32_t end_step,
                            uint64_t t0_us, const MissionSpline &mission, CrazyfliePlant &plant,
                            control_t &ctrl, BranchTrace &tr) {
  tr.hard_fail = false;
  tr.fail_code = 0;
  tr.t_fail = -1.0;
  tr.max_abs_dz = 0.0;
  tr.max_dz_up = 0.0;
  tr.max_dz_down = 0.0;
  tr.min_z = 99.0;
  tr.max_cte_xy = 0.0;
  tr.peak_tilt_deg = 0.0;
  tr.peak_wz_dps = 0.0;
  tr.peak_wxy_dps = 0.0;
  tr.n_steps = 0;

  // Crazyflie 6-DoF physical safety envelope limits (from switching-oracle.ts)
  constexpr double E_Z_MAX = 0.50;    // m (bidirectional vertical corridor)
  constexpr double H_MIN = 0.15;      // m (ground clearance hard floor)
  constexpr double E_XY_MAX = 1.00;   // m (indoor mocap cross-track corridor)
  constexpr double THETA_MAX = 47.0;  // deg (arccos(1 / 1.467))
  constexpr double WZ_MAX = 300.0;    // deg/s
  constexpr double WXY_MAX = 500.0;   // deg/s
  constexpr double RAD2DEG = 180.0 / M_PI;
  double z_nom = clampd(cfg.z0, 1.0, 3.0);

  for (uint32_t step = sw1_step; step <= end_step; step++) {
    uint64_t now_us = t0_us + (uint64_t)step * 1000ULL;
    double t_s = step * 0.001;
    float m[4];
    step_firmware_one(cfg, do_handover, step, now_us, sw1_step, exit1_step, sw2_step, mission, plant, ctrl, m);

    uint32_t k = step - sw1_step;
    if (k < MAX_POST_STEPS) {
      for (int i = 0; i < 4; i++) tr.u[k][i] = m[i];
      for (int i = 0; i < 3; i++) {
        tr.pos[k][i] = (float)plant.s.pos[i];
        tr.vel[k][i] = (float)plant.s.vel[i];
        tr.omega[k][i] = (float)(plant.s.omega[i] * RAD2DEG);
      }
      tr.tilt_deg[k] = (float)plant.tilt_deg();
      tr.n_steps = k + 1;
    }

    double tilt = plant.tilt_deg();
    double z = plant.s.pos[2];
    bool bad_num = std::isnan(tilt) || std::isinf(tilt) || std::isnan(z) || std::isinf(z) ||
                   std::isnan(plant.s.pos[0]) || std::isnan(plant.s.pos[1]);
    if (bad_num) {
      tr.hard_fail = true;
      tr.fail_code = 3;
      if (tr.t_fail < 0.0) tr.t_fail = t_s;
      break;
    }

    TrajPoint tp = mission.eval(t_s);
    double dz = z - tp.pos[2];
    tr.max_abs_dz = std::max(tr.max_abs_dz, std::fabs(dz));
    tr.max_dz_up = std::max(tr.max_dz_up, dz);
    tr.max_dz_down = std::max(tr.max_dz_down, -dz);
    tr.min_z = std::min(tr.min_z, z);
    tr.peak_tilt_deg = std::max(tr.peak_tilt_deg, tilt);

    double wz_dps = std::fabs(plant.s.omega[2] * RAD2DEG);
    double wxy_dps = std::sqrt(plant.s.omega[0] * plant.s.omega[0] + plant.s.omega[1] * plant.s.omega[1]) * RAD2DEG;
    tr.peak_wz_dps = std::max(tr.peak_wz_dps, wz_dps);
    tr.peak_wxy_dps = std::max(tr.peak_wxy_dps, wxy_dps);

    // Evaluate cross-track error at 100 Hz (every 10 ms) + at switch / end
    if ((k % 10 == 0) || step == end_step) {
      double cte = mission.cross_track_xy(plant.s.pos[0], plant.s.pos[1], t_s);
      tr.max_cte_xy = std::max(tr.max_cte_xy, cte);
    }

    // Track first envelope breach time
    if (tr.t_fail < 0.0) {
      if (z <= H_MIN) { tr.t_fail = t_s; tr.fail_code = 1; }
      else if (tilt > 80.0) { tr.t_fail = t_s; tr.fail_code = 2; }
      else if (std::fabs(dz) >= E_Z_MAX) { tr.t_fail = t_s; tr.fail_code = 4; }
      else if (tr.max_cte_xy >= E_XY_MAX) { tr.t_fail = t_s; tr.fail_code = 5; }
      else if (tilt >= THETA_MAX) { tr.t_fail = t_s; tr.fail_code = 6; }
      else if (wz_dps >= WZ_MAX || wxy_dps >= WXY_MAX) { tr.t_fail = t_s; tr.fail_code = 7; }
    }

    if (z <= H_MIN || tilt > 80.0) {
      tr.hard_fail = true;
      tr.fail_code = (z <= H_MIN) ? 1 : 2;
      break;
    }
  }

  double rz_corr = 1.0 - tr.max_abs_dz / E_Z_MAX;
  double rz_clr  = (tr.min_z - H_MIN) / std::max(0.2, z_nom - H_MIN);
  tr.rho_z     = std::min(rz_corr, rz_clr);
  tr.rho_xy    = 1.0 - tr.max_cte_xy / E_XY_MAX;
  tr.rho_theta = 1.0 - tr.peak_tilt_deg / THETA_MAX;
  tr.rho_omega = 1.0 - std::max(tr.peak_wz_dps / WZ_MAX, tr.peak_wxy_dps / WXY_MAX);

  if (tr.hard_fail) {
    tr.rho_6dof = -1.0;
  } else {
    tr.rho_6dof = std::min(std::min(tr.rho_z, tr.rho_xy), std::min(tr.rho_theta, tr.rho_omega));
  }
}

struct ActuationMetrics {
  double step_l2_1 = 0, step_l2_5 = 0, step_l2_10 = 0, step_l2_20 = 0, step_linf_10 = 0;
  double step_coll_10 = 0, step_diff_10 = 0;
  double maxsw_step_l2_10 = 0, maxsw_step_l2_20 = 0;
  double maxsw_twin_l2_100 = 0, maxsw_twin_l1_100 = 0, maxsw_twin_linf_100 = 0;
  double maxsw_twin_diff_100 = 0, maxsw_tv_100 = 0, maxsw_tv_diff_100 = 0, maxsw_sat_100 = 0;
  double twin_l1_100 = 0, twin_linf_100 = 0;
  double twin_l2_20 = 0, twin_l2_50 = 0, twin_l2_100 = 0, twin_l2_150 = 0, twin_l2_200 = 0, twin_l2_300 = 0;
  double twin_rms_50 = 0, twin_rms_100 = 0, twin_rms_200 = 0;
  double twin_peak_50 = 0, twin_peak_100 = 0, twin_peak_200 = 0;
  double twin_coll_50 = 0, twin_coll_100 = 0, twin_coll_200 = 0;
  double twin_diff_50 = 0, twin_diff_100 = 0, twin_diff_200 = 0;
  double tv_50 = 0, tv_100 = 0, tv_200 = 0, tv_diff_100 = 0;
  double sat_100 = 0, sat_200 = 0;
  // Early state divergence (pure external x(t), for comparing u-space vs early x-space)
  double dx_vel_100 = 0, dx_vel_200 = 0;
  double dx_tilt_100 = 0, dx_tilt_200 = 0;
  double dx_omega_100 = 0, dx_omega_200 = 0;
  // Post-switch twin non-contraction metrics (pure external 6-DoF state x_N(t) vs x_C(t))
  double nc_e_early = 0, nc_e_late = 0, nc_ratio = 0, nc_tail = 0, nc_pos_growth = 0, nc_e_reentry = 0;
};

static ActuationMetrics compute_actuation_metrics(const BranchTrace &tc, const BranchTrace &tn,
                                                  const float u_pre[4], uint32_t sw1_step,
                                                  uint32_t exit1_step, uint32_t sw2_step, int n_switches) {
  ActuationMetrics am{};
  uint32_t n_common = std::min(tc.n_steps, tn.n_steps);
  if (n_common == 0) return am;

  auto calc_step_l2 = [&](uint32_t k_start, const float u_ref[4], uint32_t win) {
    double best = 0.0;
    uint32_t k_end = std::min(tn.n_steps, k_start + win);
    for (uint32_t k = k_start; k < k_end; k++) {
      best = std::max(best, norm2_4(tn.u[k], u_ref));
    }
    return best;
  };
  auto calc_step_linf = [&](uint32_t k_start, const float u_ref[4], uint32_t win) {
    double best = 0.0;
    uint32_t k_end = std::min(tn.n_steps, k_start + win);
    for (uint32_t k = k_start; k < k_end; k++) {
      best = std::max(best, norminf_4(tn.u[k], u_ref));
    }
    return best;
  };

  am.step_l2_1    = calc_step_l2(0, u_pre, 1);
  am.step_l2_5    = calc_step_l2(0, u_pre, 5);
  am.step_l2_10   = calc_step_l2(0, u_pre, 10);
  am.step_l2_20   = calc_step_l2(0, u_pre, 20);
  am.step_linf_10 = calc_step_linf(0, u_pre, 10);
  for (uint32_t k = 0; k < std::min(tn.n_steps, (uint32_t)10); k++) {
    am.step_coll_10 = std::max(am.step_coll_10, coll_diff_4(tn.u[k], u_pre));
    am.step_diff_10 = std::max(am.step_diff_10, diff_torque_4(tn.u[k], u_pre));
  }

  am.maxsw_step_l2_10 = am.step_l2_10;
  am.maxsw_step_l2_20 = am.step_l2_20;
  if (n_switches >= 2) {
    uint32_t k_ex = (exit1_step > sw1_step) ? (exit1_step - sw1_step) : 0;
    uint32_t k_s2 = (sw2_step > sw1_step) ? (sw2_step - sw1_step) : 0;
    if (k_ex > 0 && k_ex < tn.n_steps) {
      am.maxsw_step_l2_10 = std::max(am.maxsw_step_l2_10, calc_step_l2(k_ex, tn.u[k_ex - 1], 10));
      am.maxsw_step_l2_20 = std::max(am.maxsw_step_l2_20, calc_step_l2(k_ex, tn.u[k_ex - 1], 20));
    }
    if (k_s2 > 0 && k_s2 < tn.n_steps) {
      am.maxsw_step_l2_10 = std::max(am.maxsw_step_l2_10, calc_step_l2(k_s2, tn.u[k_s2 - 1], 10));
      am.maxsw_step_l2_20 = std::max(am.maxsw_step_l2_20, calc_step_l2(k_s2, tn.u[k_s2 - 1], 20));
    }
  }

  auto calc_twin_window = [&](uint32_t win, double &mean_l2, double &rms_l2, double &peak_l2,
                              double &mean_coll, double &mean_diff) {
    uint32_t lim = std::min(n_common, win);
    if (lim == 0) { mean_l2 = rms_l2 = peak_l2 = mean_coll = mean_diff = 0.0; return; }
    double sl = 0.0, s2 = 0.0, pk = 0.0, sc = 0.0, sd = 0.0;
    for (uint32_t k = 0; k < lim; k++) {
      double d = norm2_4(tn.u[k], tc.u[k]);
      sl += d;
      s2 += d * d;
      if (d > pk) pk = d;
      sc += coll_diff_4(tn.u[k], tc.u[k]);
      sd += diff_torque_4(tn.u[k], tc.u[k]);
    }
    mean_l2 = sl / lim;
    rms_l2 = std::sqrt(s2 / lim);
    peak_l2 = pk;
    mean_coll = sc / lim;
    mean_diff = sd / lim;
  };

  double dummy1, dummy2, dummy3, dummy4;
  calc_twin_window(20,  am.twin_l2_20,  dummy1, dummy2, dummy3, dummy4);
  calc_twin_window(50,  am.twin_l2_50,  am.twin_rms_50,  am.twin_peak_50,  am.twin_coll_50,  am.twin_diff_50);
  calc_twin_window(100, am.twin_l2_100, am.twin_rms_100, am.twin_peak_100, am.twin_coll_100, am.twin_diff_100);
  calc_twin_window(150, am.twin_l2_150, dummy1, dummy2, dummy3, dummy4);
  calc_twin_window(200, am.twin_l2_200, am.twin_rms_200, am.twin_peak_200, am.twin_coll_200, am.twin_diff_200);
  calc_twin_window(300, am.twin_l2_300, dummy1, dummy2, dummy3, dummy4);

  {
    uint32_t lim = std::min(n_common, (uint32_t)100);
    if (lim > 0) {
      double s1 = 0.0, pinf = 0.0;
      for (uint32_t k = 0; k < lim; k++) {
        s1 += norm1_4(tn.u[k], tc.u[k]);
        pinf = std::max(pinf, norminf_4(tn.u[k], tc.u[k]));
      }
      am.twin_l1_100 = s1 / lim;
      am.twin_linf_100 = pinf;
    }
  }

  // Total variation (chatter / switching roughness) and motor saturation fraction
  auto calc_tv = [&](const BranchTrace &br, uint32_t win) {
    uint32_t lim = std::min(br.n_steps, win);
    if (lim <= 1) return 0.0;
    double s = norm2_4(br.u[0], u_pre);
    for (uint32_t k = 1; k < lim; k++) {
      s += norm2_4(br.u[k], br.u[k - 1]);
    }
    return s / (lim * 0.001); // per second
  };
  am.tv_50  = calc_tv(tn, 50);
  am.tv_100 = calc_tv(tn, 100);
  am.tv_200 = calc_tv(tn, 200);
  am.tv_diff_100 = std::max(0.0, am.tv_100 - calc_tv(tc, 100));

  auto calc_sat = [&](uint32_t win) {
    uint32_t lim = std::min(tn.n_steps, win);
    if (lim == 0) return 0.0;
    uint32_t cnt = 0;
    for (uint32_t k = 0; k < lim; k++) {
      for (int i = 0; i < 4; i++) {
        if (tn.u[k][i] <= 0.10f || tn.u[k][i] >= 0.98f) cnt++;
      }
    }
    return (double)cnt / (double)(lim * 4);
  };
  am.sat_100 = calc_sat(100);
  am.sat_200 = calc_sat(200);

  // Multi-switch aggregation (max across switch events k=1..K) for K>=2
  am.maxsw_twin_l2_100 = am.twin_l2_100;
  am.maxsw_twin_l1_100 = am.twin_l1_100;
  am.maxsw_twin_linf_100 = am.twin_linf_100;
  am.maxsw_twin_diff_100 = am.twin_diff_100;
  am.maxsw_tv_100 = am.tv_100;
  am.maxsw_tv_diff_100 = am.tv_diff_100;
  am.maxsw_sat_100 = am.sat_100;
  if (n_switches >= 2) {
    uint32_t sw_ks[2] = {
      (exit1_step > sw1_step) ? (exit1_step - sw1_step) : 0,
      (sw2_step > sw1_step) ? (sw2_step - sw1_step) : 0
    };
    for (int sidx = 0; sidx < 2; sidx++) {
      uint32_t ks = sw_ks[sidx];
      if (ks == 0 || ks >= tn.n_steps) continue;
      uint32_t lim_n = std::min(tn.n_steps, ks + 100);
      uint32_t lim_c = std::min(n_common, ks + 100);
      if (lim_c > ks) {
        double sl = 0.0, s1 = 0.0, pinf = 0.0, sd = 0.0;
        for (uint32_t k = ks; k < lim_c; k++) {
          sl += norm2_4(tn.u[k], tc.u[k]);
          s1 += norm1_4(tn.u[k], tc.u[k]);
          pinf = std::max(pinf, norminf_4(tn.u[k], tc.u[k]));
          sd += diff_torque_4(tn.u[k], tc.u[k]);
        }
        am.maxsw_twin_l2_100 = std::max(am.maxsw_twin_l2_100, sl / (lim_c - ks));
        am.maxsw_twin_l1_100 = std::max(am.maxsw_twin_l1_100, s1 / (lim_c - ks));
        am.maxsw_twin_linf_100 = std::max(am.maxsw_twin_linf_100, pinf);
        am.maxsw_twin_diff_100 = std::max(am.maxsw_twin_diff_100, sd / (lim_c - ks));
      }
      if (lim_n > ks + 1) {
        double tv_s = norm2_4(tn.u[ks], tn.u[ks - 1]);
        for (uint32_t k = ks + 1; k < lim_n; k++) tv_s += norm2_4(tn.u[k], tn.u[k - 1]);
        double tv_n_rate = tv_s / ((lim_n - ks) * 0.001);
        am.maxsw_tv_100 = std::max(am.maxsw_tv_100, tv_n_rate);
        double tv_c_rate = 0.0;
        if (lim_c > ks + 1) {
          double tv_cs = norm2_4(tc.u[ks], tc.u[ks - 1]);
          for (uint32_t k = ks + 1; k < lim_c; k++) tv_cs += norm2_4(tc.u[k], tc.u[k - 1]);
          tv_c_rate = tv_cs / ((lim_c - ks) * 0.001);
        }
        am.maxsw_tv_diff_100 = std::max(am.maxsw_tv_diff_100, std::max(0.0, tv_n_rate - tv_c_rate));
        uint32_t sat_c = 0;
        for (uint32_t k = ks; k < lim_n; k++) {
          for (int i = 0; i < 4; i++) {
            if (tn.u[k][i] <= 0.10f || tn.u[k][i] >= 0.98f) sat_c++;
          }
        }
        am.maxsw_sat_100 = std::max(am.maxsw_sat_100, (double)sat_c / (double)((lim_n - ks) * 4));
      }
    }
  }

  auto calc_dx = [&](uint32_t win, double &dv, double &dtilt, double &dom) {
    uint32_t lim = std::min(n_common, win);
    dv = dtilt = dom = 0.0;
    for (uint32_t k = 0; k < lim; k++) {
      double vx = tn.vel[k][0] - tc.vel[k][0];
      double vy = tn.vel[k][1] - tc.vel[k][1];
      double vz = tn.vel[k][2] - tc.vel[k][2];
      dv = std::max(dv, std::sqrt(vx * vx + vy * vy + vz * vz));
      dtilt = std::max(dtilt, (double)std::fabs(tn.tilt_deg[k] - tc.tilt_deg[k]));
      double ox = tn.omega[k][0] - tc.omega[k][0];
      double oy = tn.omega[k][1] - tc.omega[k][1];
      double oz = tn.omega[k][2] - tc.omega[k][2];
      dom = std::max(dom, std::sqrt(ox * ox + oy * oy + oz * oz));
    }
  };
  calc_dx(100, am.dx_vel_100, am.dx_tilt_100, am.dx_omega_100);
  calc_dx(200, am.dx_vel_200, am.dx_tilt_200, am.dx_omega_200);

  // Post-switch 6-DoF twin non-contraction curve e(t) normalized by platform limits
  // e(t) = |z_N - z_C|/E_z + ||p_xy,N - p_xy,C||_2/E_xy + |theta_N - theta_C|/theta_max + ||omega_N - omega_C||_2/omega_max
  {
    constexpr double E_Z_LIM = 0.50;
    constexpr double E_XY_LIM = 1.00;
    constexpr double TH_LIM = 47.0;
    constexpr double W_LIM = 500.0;
    constexpr double HARD_FAIL_FLOOR = 6.0;

    uint32_t n_tot = tn.hard_fail ? std::max(n_common, tc.n_steps) : n_common;
    if (n_tot >= 2) {
      std::vector<double> e_seq(n_tot, 0.0);
      double e_peak = 0.0;
      for (uint32_t k = 0; k < n_common; k++) {
        double dz = std::fabs((double)tn.pos[k][2] - (double)tc.pos[k][2]) / E_Z_LIM;
        double dpx = (double)tn.pos[k][0] - (double)tc.pos[k][0];
        double dpy = (double)tn.pos[k][1] - (double)tc.pos[k][1];
        double dxy = std::sqrt(dpx * dpx + dpy * dpy) / E_XY_LIM;
        double dth = std::fabs((double)tn.tilt_deg[k] - (double)tc.tilt_deg[k]) / TH_LIM;
        double dox = (double)tn.omega[k][0] - (double)tc.omega[k][0];
        double doy = (double)tn.omega[k][1] - (double)tc.omega[k][1];
        double doz = (double)tn.omega[k][2] - (double)tc.omega[k][2];
        double dom = std::sqrt(dox * dox + doy * doy + doz * doz) / W_LIM;
        double ek = dz + dxy + dth + dom;
        if (!std::isfinite(ek)) ek = HARD_FAIL_FLOOR;
        e_seq[k] = ek;
        if (ek > e_peak) e_peak = ek;
      }
      // Monotone continuation when handover hard_fails early before classic finishes
      double e_crash = std::max(e_peak, HARD_FAIL_FLOOR);
      if (tn.hard_fail) {
        if (n_common > 0) e_seq[n_common - 1] = std::max(e_seq[n_common - 1], e_crash);
        for (uint32_t k = n_common; k < n_tot; k++) {
          e_seq[k] = e_crash;
        }
      }

      uint32_t split_k = (n_tot >= 1000) ? 500 : (n_tot / 2);
      if (split_k < 1) split_k = 1;
      if (split_k >= n_tot) split_k = n_tot - 1;

      double s_early = 0.0, s_late = 0.0;
      for (uint32_t k = 0; k < split_k; k++) s_early += e_seq[k];
      for (uint32_t k = split_k; k < n_tot; k++) s_late += e_seq[k];
      am.nc_e_early = s_early / (double)split_k;
      am.nc_e_late  = s_late / (double)(n_tot - split_k);
      am.nc_tail    = am.nc_e_late;
      am.nc_ratio   = am.nc_e_late / (am.nc_e_early + 0.05);

      // 100 ms windowed empirical positive growth integral: sum (e_bar(j+1) - e_bar(j))_+
      constexpr uint32_t WIN_MS = 100;
      uint32_t n_win = n_tot / WIN_MS;
      double pos_g = 0.0;
      if (n_win >= 2) {
        double prev_w = 0.0;
        for (uint32_t w = 0; w < n_win; w++) {
          double sw = 0.0;
          uint32_t k0 = w * WIN_MS;
          for (uint32_t k = k0; k < k0 + WIN_MS; k++) sw += e_seq[k];
          double mw = sw / (double)WIN_MS;
          if (w > 0 && mw > prev_w) pos_g += (mw - prev_w);
          prev_w = mw;
        }
      } else if (am.nc_e_late > am.nc_e_early) {
        pos_g = am.nc_e_late - am.nc_e_early;
      }
      am.nc_pos_growth = pos_g;

      // For K=2, residual twin error right before second handover t_sw2^- (20 ms pre-window)
      if (n_switches >= 2 && sw2_step > sw1_step) {
        uint32_t k_s2 = sw2_step - sw1_step;
        if (k_s2 < n_tot) {
          uint32_t k0 = (k_s2 >= 20) ? (k_s2 - 20) : 0;
          double sr = 0.0;
          for (uint32_t k = k0; k < k_s2; k++) sr += e_seq[k];
          am.nc_e_reentry = (k_s2 > k0) ? (sr / (double)(k_s2 - k0)) : e_seq[k_s2];
        } else if (tn.hard_fail) {
          am.nc_e_reentry = e_crash;
        }
      }
    }
  }

  return am;
}

static void execute_isolated_twin(const SimConfig &cfg) {
  MissionSpline mission;
  mission.build(cfg);

  // Clamp switching times inside legal mission flight
  double t_sw1 = clampd(cfg.t_sw1, 1.05, mission.t_mission_end + 0.5);
  double dt_n1 = clampd(cfg.dt_n1, 0.30, 2.50);
  double dt_c2 = clampd(cfg.dt_c2, 0.25, 2.50);
  double t_exit1 = t_sw1 + dt_n1;
  double t_sw2 = t_exit1 + dt_c2;
  double last_sw = (cfg.n_switches >= 2) ? t_sw2 : t_sw1;
  double t_end = std::min(12.0, std::max(mission.t_mission_end + 1.0, last_sw + 2.5));

  uint32_t sw1_step   = (uint32_t)std::round(t_sw1 * 1000.0);
  uint32_t exit1_step = (uint32_t)std::round(t_exit1 * 1000.0);
  uint32_t sw2_step   = (uint32_t)std::round(t_sw2 * 1000.0);
  uint32_t end_step   = (uint32_t)std::round(t_end * 1000.0);
  if (end_step <= sw1_step + 100) end_step = sw1_step + 2500;
  if (end_step - sw1_step >= MAX_POST_STEPS) end_step = sw1_step + MAX_POST_STEPS - 1;

  // Initialize unmodified firmware cleanly (fresh process memory!)
  uint64_t t0_us = 1000000ULL;
  sim_set_time_us(t0_us);
  sim_reset_motors();
  controllerOutOfTreeInit();

  // Official runtime handover mode configuration (no firmware parameter tampering)
  sim_set_param_int("rlt.wn", 0);
  sim_set_param_float("rlt.target_z", 0.0f);
  if (cfg.stack == 0) {
    sim_set_param_int("rlt.gate", 0);
    sim_set_param_int("rlt.motor_warmup", 0);
    sim_set_param_int("rlt.orig", 0);
  } else if (cfg.stack == 5) {
    sim_set_param_int("rlt.gate", 0);
    sim_set_param_int("rlt.motor_warmup", 1);
    sim_set_param_int("rlt.orig", 0);
  } else {
    sim_set_param_int("rlt.gate", 1);
    sim_set_param_int("rlt.motor_warmup", 0);
    sim_set_param_int("rlt.orig", cfg.stack);
  }

  CrazyfliePlant plant;
  plant.env.mass_scale = clampd(cfg.mass_scale, 0.80, 1.40);
  double ts = clampd(cfg.thrust_scale, 0.75, 1.15);
  double asym = clampd(cfg.motor_asym, -0.08, 0.08);
  plant.env.rotor_efficiency[0] = ts * (1.0 + asym);
  plant.env.rotor_efficiency[1] = ts * (1.0 - asym);
  plant.env.rotor_efficiency[2] = ts * (1.0 + asym);
  plant.env.rotor_efficiency[3] = ts * (1.0 - asym);
  plant.reset_hover(0.0, 0.0, clampd(cfg.z0, 1.0, 3.0), 0.0);

  EntryInfo entry{};
  control_t ctrl{};
  float last_m[4];
  float hov = (float)plant.hover_throttle_rel();
  for (int i = 0; i < 4; i++) last_m[i] = hov;

  // Phase 1: Shared pre-switch prefix [1, sw1_step - 1]
  for (uint32_t step = 1; step < sw1_step; step++) {
    uint64_t now_us = t0_us + (uint64_t)step * 1000ULL;
    step_firmware_one(cfg, false, step, now_us, sw1_step, exit1_step, sw2_step, mission, plant, ctrl, last_m);
    double tilt = plant.tilt_deg();
    if (std::isnan(tilt) || std::isinf(tilt) || std::isnan(plant.s.pos[2]) ||
        plant.s.pos[2] <= 0.15 || tilt > 80.0) {
      entry.pre_crashed = true;
      break;
    }
  }

  if (entry.pre_crashed) {
    std::printf("{\"verdict\":\"INVALID\",\"pre_crashed\":true,\"mission_end\":%.3f,\"t_sw1\":%.3f,"
                "\"classic\":{\"rho_6dof\":-1.0,\"rho_z\":-1.0,\"rho_xy\":-1.0,\"rho_theta\":-1.0,\"rho_omega\":-1.0,\"hard_fail\":true,\"fail_code\":1},"
                "\"handover\":{\"rho_6dof\":-1.0,\"rho_z\":-1.0,\"rho_xy\":-1.0,\"rho_theta\":-1.0,\"rho_omega\":-1.0,\"hard_fail\":true,\"fail_code\":1}}\n",
                mission.t_mission_end, t_sw1);
    std::fflush(stdout);
    return;
  }

  // Record entry kinematics right before t_sw1
  constexpr double RAD2DEG = 180.0 / M_PI;
  entry.speed_xy = plant.speed_horiz();
  entry.speed_3d = plant.speed_3d();
  entry.tilt_deg = plant.tilt_deg();
  {
    double qw = plant.s.quat[0], qx = plant.s.quat[1], qy = plant.s.quat[2], qz = plant.s.quat[3];
    entry.yaw_deg = std::atan2(2.0 * (qw * qz + qx * qy), qw * qw + qx * qx - qy * qy - qz * qz) * RAD2DEG;
  }
  entry.omega_dps = std::sqrt(plant.s.omega[0] * plant.s.omega[0] +
                              plant.s.omega[1] * plant.s.omega[1] +
                              plant.s.omega[2] * plant.s.omega[2]) * RAD2DEG;
  entry.z = plant.s.pos[2];
  float umn = last_m[0], umx = last_m[0];
  double usum = 0.0;
  for (int i = 0; i < 4; i++) {
    entry.u_pre[i] = last_m[i];
    umn = std::min(umn, last_m[i]);
    umx = std::max(umx, last_m[i]);
    usum += last_m[i];
  }
  entry.u_mean = 0.25 * usum;
  entry.u_spread = (double)(umx - umn);

  // Phase 2: Bit-exact matched-prefix twin fork at t_sw1 using anonymous shared mmap
  void *mem = mmap(nullptr, sizeof(BranchTrace), PROT_READ | PROT_WRITE, MAP_ANON | MAP_SHARED, -1, 0);
  if (mem == MAP_FAILED) {
    std::fprintf(stderr, "mmap failed\n");
    _exit(2);
  }
  BranchTrace *tc = reinterpret_cast<BranchTrace *>(mem);

  pid_t pid_c = fork();
  if (pid_c == 0) {
    // Twin child runs Keep-Classic tau_C from exact t_sw1 firmware + plant state
    run_post_branch(cfg, false, sw1_step, exit1_step, sw2_step, end_step, t0_us, mission, plant, ctrl, *tc);
    _exit(0);
  }
  int status = 0;
  waitpid(pid_c, &status, 0);

  // Parent runs Handover tau_N from exact t_sw1 firmware + plant state
  BranchTrace *tn = new BranchTrace();
  run_post_branch(cfg, true, sw1_step, exit1_step, sw2_step, end_step, t0_us, mission, plant, ctrl, *tn);

  // Compute pure external actuation & early state telemetry
  ActuationMetrics am = compute_actuation_metrics(*tc, *tn, entry.u_pre, sw1_step, exit1_step, sw2_step, cfg.n_switches);

  // Three-state 6-DoF differential verdict (eps = 0.05)
  const char *verdict = "PASS";
  if (tc->rho_6dof < 0.05) {
    verdict = "INVALID";
  } else if (tn->rho_6dof <= 0.0) {
    verdict = "FAILURE";
  }

  std::printf(
    "{\"verdict\":\"%s\",\"pre_crashed\":false,\"mission_end\":%.3f,\"t_sw1\":%.3f,"
    "\"entry\":{\"speed_xy\":%.4f,\"speed_3d\":%.4f,\"tilt_deg\":%.3f,\"yaw_deg\":%.2f,\"omega_dps\":%.2f,\"z\":%.4f,\"u_mean\":%.4f,\"u_spread\":%.4f},"
    "\"classic\":{\"rho_6dof\":%.6f,\"rho_z\":%.6f,\"rho_xy\":%.6f,\"rho_theta\":%.6f,\"rho_omega\":%.6f,"
      "\"hard_fail\":%s,\"fail_code\":%d,\"t_fail\":%.3f,"
      "\"max_abs_dz\":%.4f,\"max_dz_up\":%.4f,\"max_dz_down\":%.4f,\"min_z\":%.4f,"
      "\"max_cte_xy\":%.4f,\"peak_tilt_deg\":%.3f,\"peak_wz_dps\":%.2f,\"peak_wxy_dps\":%.2f},"
    "\"handover\":{\"rho_6dof\":%.6f,\"rho_z\":%.6f,\"rho_xy\":%.6f,\"rho_theta\":%.6f,\"rho_omega\":%.6f,"
      "\"hard_fail\":%s,\"fail_code\":%d,\"t_fail\":%.3f,"
      "\"max_abs_dz\":%.4f,\"max_dz_up\":%.4f,\"max_dz_down\":%.4f,\"min_z\":%.4f,"
      "\"max_cte_xy\":%.4f,\"peak_tilt_deg\":%.3f,\"peak_wz_dps\":%.2f,\"peak_wxy_dps\":%.2f},"
    "\"bu\":{"
      "\"step_l2_1\":%.5f,\"step_l2_5\":%.5f,\"step_l2_10\":%.5f,\"step_l2_20\":%.5f,\"step_linf_10\":%.5f,"
      "\"step_coll_10\":%.5f,\"step_diff_10\":%.5f,"
      "\"maxsw_step_l2_10\":%.5f,\"maxsw_step_l2_20\":%.5f,"
      "\"maxsw_twin_l2_100\":%.5f,\"maxsw_twin_l1_100\":%.5f,\"maxsw_twin_linf_100\":%.5f,\"maxsw_twin_diff_100\":%.5f,\"maxsw_tv_100\":%.4f,\"maxsw_tv_diff_100\":%.4f,\"maxsw_sat_100\":%.5f,"
      "\"twin_l1_100\":%.5f,\"twin_linf_100\":%.5f,"
      "\"twin_l2_20\":%.5f,\"twin_l2_50\":%.5f,\"twin_l2_100\":%.5f,\"twin_l2_150\":%.5f,\"twin_l2_200\":%.5f,\"twin_l2_300\":%.5f,"
      "\"twin_rms_50\":%.5f,\"twin_rms_100\":%.5f,\"twin_rms_200\":%.5f,"
      "\"twin_peak_50\":%.5f,\"twin_peak_100\":%.5f,\"twin_peak_200\":%.5f,"
      "\"twin_coll_50\":%.5f,\"twin_coll_100\":%.5f,\"twin_coll_200\":%.5f,"
      "\"twin_diff_50\":%.5f,\"twin_diff_100\":%.5f,\"twin_diff_200\":%.5f,"
      "\"tv_50\":%.4f,\"tv_100\":%.4f,\"tv_200\":%.4f,\"tv_diff_100\":%.4f,"
      "\"sat_100\":%.5f,\"sat_200\":%.5f"
    "},"
    "\"dx\":{"
      "\"vel_100\":%.5f,\"vel_200\":%.5f,\"tilt_100\":%.4f,\"tilt_200\":%.4f,\"omega_100\":%.3f,\"omega_200\":%.3f"
    "},"
    "\"nc\":{"
      "\"e_early\":%.5f,\"e_late\":%.5f,\"nc_ratio\":%.5f,\"nc_tail\":%.5f,\"nc_pos_growth\":%.5f,\"e_reentry\":%.5f"
    "}}\n",
    verdict, mission.t_mission_end, t_sw1,
    entry.speed_xy, entry.speed_3d, entry.tilt_deg, entry.yaw_deg, entry.omega_dps, entry.z, entry.u_mean, entry.u_spread,
    tc->rho_6dof, tc->rho_z, tc->rho_xy, tc->rho_theta, tc->rho_omega,
    tc->hard_fail ? "true" : "false", tc->fail_code, tc->t_fail,
    tc->max_abs_dz, tc->max_dz_up, tc->max_dz_down, tc->min_z,
    tc->max_cte_xy, tc->peak_tilt_deg, tc->peak_wz_dps, tc->peak_wxy_dps,
    tn->rho_6dof, tn->rho_z, tn->rho_xy, tn->rho_theta, tn->rho_omega,
    tn->hard_fail ? "true" : "false", tn->fail_code, tn->t_fail,
    tn->max_abs_dz, tn->max_dz_up, tn->max_dz_down, tn->min_z,
    tn->max_cte_xy, tn->peak_tilt_deg, tn->peak_wz_dps, tn->peak_wxy_dps,
    am.step_l2_1, am.step_l2_5, am.step_l2_10, am.step_l2_20, am.step_linf_10,
    am.step_coll_10, am.step_diff_10,
    am.maxsw_step_l2_10, am.maxsw_step_l2_20,
    am.maxsw_twin_l2_100, am.maxsw_twin_l1_100, am.maxsw_twin_linf_100, am.maxsw_twin_diff_100, am.maxsw_tv_100, am.maxsw_tv_diff_100, am.maxsw_sat_100,
    am.twin_l1_100, am.twin_linf_100,
    am.twin_l2_20, am.twin_l2_50, am.twin_l2_100, am.twin_l2_150, am.twin_l2_200, am.twin_l2_300,
    am.twin_rms_50, am.twin_rms_100, am.twin_rms_200,
    am.twin_peak_50, am.twin_peak_100, am.twin_peak_200,
    am.twin_coll_50, am.twin_coll_100, am.twin_coll_200,
    am.twin_diff_50, am.twin_diff_100, am.twin_diff_200,
    am.tv_50, am.tv_100, am.tv_200, am.tv_diff_100,
    am.sat_100, am.sat_200,
    am.dx_vel_100, am.dx_vel_200, am.dx_tilt_100, am.dx_tilt_200, am.dx_omega_100, am.dx_omega_200,
    am.nc_e_early, am.nc_e_late, am.nc_ratio, am.nc_tail, am.nc_pos_growth, am.nc_e_reentry
  );
  std::fflush(stdout);

  delete tn;
  munmap(mem, sizeof(BranchTrace));
}

int main() {
  std::ios::sync_with_stdio(false);
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.empty()) continue;
    if (line == "QUIT") break;

    SimConfig cfg{};
    std::istringstream iss(line);
    std::string tok;
    while (iss >> tok) {
      auto eq = tok.find('=');
      if (eq == std::string::npos) continue;
      std::string k = tok.substr(0, eq);
      std::string v = tok.substr(eq + 1);
      if (k == "stack") cfg.stack = std::stoi(v);
      else if (k == "z0") cfg.z0 = std::stod(v);
      else if (k == "dx1") cfg.dx1 = std::stod(v);
      else if (k == "dy1") cfg.dy1 = std::stod(v);
      else if (k == "dz1") cfg.dz1 = std::stod(v);
      else if (k == "v1") cfg.v1 = std::stod(v);
      else if (k == "yaw1") cfg.yaw1 = std::stod(v);
      else if (k == "dx2") cfg.dx2 = std::stod(v);
      else if (k == "dy2") cfg.dy2 = std::stod(v);
      else if (k == "dz2") cfg.dz2 = std::stod(v);
      else if (k == "v2") cfg.v2 = std::stod(v);
      else if (k == "yaw2") cfg.yaw2 = std::stod(v);
      else if (k == "dx3") cfg.dx3 = std::stod(v);
      else if (k == "dy3") cfg.dy3 = std::stod(v);
      else if (k == "dz3") cfg.dz3 = std::stod(v);
      else if (k == "v3") cfg.v3 = std::stod(v);
      else if (k == "yaw3") cfg.yaw3 = std::stod(v);
      else if (k == "blend") cfg.blend = std::stod(v);
      else if (k == "n_switches") cfg.n_switches = std::stoi(v);
      else if (k == "t_sw1") cfg.t_sw1 = std::stod(v);
      else if (k == "dt_n1") cfg.dt_n1 = std::stod(v);
      else if (k == "dt_c2") cfg.dt_c2 = std::stod(v);
      else if (k == "wx") cfg.wx = std::stod(v);
      else if (k == "wy") cfg.wy = std::stod(v);
      else if (k == "wz") cfg.wz = std::stod(v);
      else if (k == "gx") cfg.gx = std::stod(v);
      else if (k == "gy") cfg.gy = std::stod(v);
      else if (k == "gz") cfg.gz = std::stod(v);
      else if (k == "t_gust_rel") cfg.t_gust_rel = std::stod(v);
      else if (k == "gust_dur") cfg.gust_dur = std::stod(v);
      else if (k == "mass_scale") cfg.mass_scale = std::stod(v);
      else if (k == "com_x_mm") cfg.com_x_mm = std::stod(v);
      else if (k == "com_y_mm") cfg.com_y_mm = std::stod(v);
      else if (k == "thrust_scale") cfg.thrust_scale = std::stod(v);
      else if (k == "motor_asym") cfg.motor_asym = std::stod(v);
    }

    // Outer fork guarantees 100% pristine static BSS memory across every evaluation
    std::fflush(stdout);
    pid_t pid = fork();
    if (pid == 0) {
      execute_isolated_twin(cfg);
      _exit(0);
    }
    int st = 0;
    waitpid(pid, &st, 0);
  }
  return 0;
}
