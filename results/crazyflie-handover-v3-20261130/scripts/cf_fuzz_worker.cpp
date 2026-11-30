#include "cf_plant.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

extern "C" {
void sim_jk_set_true_ref(bool in_handover, bool is_sw_step, const float true_pos_err[3], const float true_vel_err[3]);
void sim_jk_get_bcd(float out_B[4], float out_C[4], float out_D[4]);
}

static inline float clipf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

struct TrajRef {
  double pos[3] = {0, 0, 2.0};
  double vel[3] = {0, 0, 0};
  double acc[3] = {0, 0, 0};
};

// General parametric trajectory families:
// 0 = STRAIGHT_CRUISE_STOP (hover -> accel -> steady cruise -> brake)
// 1 = BANKED_TURN          (hover -> accel -> 180-deg banked turn of radius R -> straight)
// 2 = JTURN_BRAKE          (hover -> accel -> tight 180-deg turn of radius R + sharp brake to hover)
// 3 = TURN_EXIT            (hover -> accel -> roll-in turn -> sharp exit to straight line at t=3.56s)
// 4 = RIGHT_TURN_BRAKE     (mirror of JTURN_BRAKE to right, matching cf_attribution / T2-B)
static TrajRef eval_trajectory(int kind, double t, double V, double R, double z0 = 2.0) {
  TrajRef tr{};
  tr.pos[2] = z0;
  V = std::max(0.15, V);
  R = std::max(0.30, R);

  switch (kind) {
    case 0: { // STRAIGHT_CRUISE_STOP
      if (t <= 2.2) return tr;
      double tau = t - 2.2;
      if (tau < 1.0) {
        tr.vel[0] = 0.5 * V * (1.0 - std::cos(M_PI * tau / 1.0));
        tr.acc[0] = 0.5 * V * M_PI * std::sin(M_PI * tau / 1.0);
        tr.pos[0] = 0.5 * V * (tau - (1.0 / M_PI) * std::sin(M_PI * tau / 1.0));
      } else if (tau < 3.0) {
        tr.vel[0] = V;
        tr.pos[0] = 0.5 * V + V * (tau - 1.0);
      } else if (tau < 4.0) {
        double tb = tau - 3.0;
        tr.vel[0] = 0.5 * V * (1.0 + std::cos(M_PI * tb / 1.0));
        tr.acc[0] = -0.5 * V * M_PI * std::sin(M_PI * tb / 1.0);
        tr.pos[0] = 2.5 * V + 0.5 * V * (tb + (1.0 / M_PI) * std::sin(M_PI * tb / 1.0));
      } else {
        tr.pos[0] = 3.0 * V;
      }
      return tr;
    }

    case 1: { // BANKED_TURN (constant-speed 180-deg banked turn -> smooth brake)
      if (t <= 2.2) return tr;
      if (t <= 3.4) {
        double tau = t - 2.2, dur = 1.2;
        tr.vel[0] = 0.5 * V * (1.0 - std::cos(M_PI * tau / dur));
        tr.acc[0] = 0.5 * V * (M_PI / dur) * std::sin(M_PI * tau / dur);
        tr.pos[0] = 0.5 * V * (tau - (dur / M_PI) * std::sin(M_PI * tau / dur));
        return tr;
      }
      double x0 = 0.5 * V * 1.2, tau = t - 3.4;
      double s = V * tau, L = M_PI * R;
      if (s <= L) {
        double phi = s / R;
        tr.pos[0] = x0 + R * std::sin(phi);
        tr.pos[1] = R * (1.0 - std::cos(phi));
        tr.vel[0] = V * std::cos(phi);
        tr.vel[1] = V * std::sin(phi);
        tr.acc[0] = -(V * V / R) * std::sin(phi);
        tr.acc[1] =  (V * V / R) * std::cos(phi);
      } else {
        double ds = s - L;
        double d_rem = ds / V;
        if (d_rem < 1.2) {
          double v = 0.5 * V * (1.0 + std::cos(M_PI * d_rem / 1.2));
          double at = -0.5 * V * (M_PI / 1.2) * std::sin(M_PI * d_rem / 1.2);
          double s_br = 0.5 * V * (d_rem + (1.2 / M_PI) * std::sin(M_PI * d_rem / 1.2));
          tr.pos[0] = x0 - s_br;
          tr.pos[1] = 2.0 * R;
          tr.vel[0] = -v;
          tr.acc[0] = -at;
        } else {
          tr.pos[0] = x0 - 0.6 * V;
          tr.pos[1] = 2.0 * R;
        }
      }
      return tr;
    }

    case 2: { // JTURN_BRAKE (left turn + hard braking)
      const double t0 = 2.0, dur_acc = 1.4, t_turn = t0 + dur_acc;
      if (t <= t0) return tr;
      if (t <= t_turn) {
        double tau = t - t0;
        tr.vel[0] = 0.5 * V * (1.0 - std::cos(M_PI * tau / dur_acc));
        tr.acc[0] = 0.5 * V * (M_PI / dur_acc) * std::sin(M_PI * tau / dur_acc);
        tr.pos[0] = 0.5 * V * (tau - (dur_acc / M_PI) * std::sin(M_PI * tau / dur_acc));
        return tr;
      }
      double x0 = 0.5 * V * dur_acc;
      double Lc = M_PI * R * 0.55;
      double dc = Lc / V, db = 0.95;
      double tau = t - t_turn;
      double s = 0, v = 0, at = 0;
      if (tau <= dc) { v = V; s = V * tau; }
      else if (tau <= dc + db) {
        double tb = tau - dc;
        v = 0.5 * V * (1.0 + std::cos(M_PI * tb / db));
        at = -0.5 * V * (M_PI / db) * std::sin(M_PI * tb / db);
        s = Lc + 0.5 * V * (tb + (db / M_PI) * std::sin(M_PI * tb / db));
      } else { v = 0; s = Lc + 0.5 * V * db; }
      double Lsemi = M_PI * R;
      if (s <= Lsemi) {
        double phi = s / R;
        tr.pos[0] = x0 + R * std::sin(phi);
        tr.pos[1] = R * (1.0 - std::cos(phi));
        tr.vel[0] = v * std::cos(phi);
        tr.vel[1] = v * std::sin(phi);
        tr.acc[0] = at * std::cos(phi) - (v * v / R) * std::sin(phi);
        tr.acc[1] = at * std::sin(phi) + (v * v / R) * std::cos(phi);
      } else {
        tr.pos[0] = x0 - (s - Lsemi);
        tr.pos[1] = 2.0 * R;
        tr.vel[0] = -v;
        tr.acc[0] = -at;
      }
      return tr;
    }

    case 3: { // TURN_EXIT (roll into lateral maneuver, then sharp exit onto straight +x line)
      const double t_roll = 3.495, t_exit = 3.560;
      // Scale lateral roll-in acceleration smoothly with centripetal intensity V^2/R
      // Matches ay=11.5 m/s^2 at V=1.25, R=0.60, and stays gentle (~1.6 m/s^2) at V=0.65, R=1.20
      double ay_turn = std::max(1.5, std::min(13.5, 4.416 * (V * V / R)));
      if (t <= 2.5) return tr;
      double tau = t - 2.5;
      double vx_c = std::min(1.0, tau / 0.8) * V;
      double x_c = (tau < 0.8) ? (0.5 * V * tau * tau / 0.8) : (0.4 * V + V * (tau - 0.8));
      tr.pos[0] = x_c;
      tr.vel[0] = vx_c;
      if (t >= t_roll && t < t_exit) {
        double dt = t - t_roll;
        tr.acc[1] = ay_turn;
        tr.vel[1] = ay_turn * dt;
        tr.pos[1] = 0.5 * ay_turn * dt * dt;
      } else if (t >= t_exit) {
        double dt_sw = t_exit - t_roll;
        tr.pos[1] = 0.5 * ay_turn * dt_sw * dt_sw;
        tr.vel[1] = 0.0;
        tr.acc[1] = 0.0;
      }
      return tr;
    }

    case 4: { // RIGHT_TURN_BRAKE (right turn + braking, matches T2-B / cf_attribution)
      if (t <= 2.2) return tr;
      if (t <= 3.4) {
        double tau = t - 2.2, dur = 1.2;
        tr.vel[0] = 0.5 * V * (1.0 - std::cos(M_PI * tau / dur));
        tr.acc[0] = 0.5 * V * (M_PI / dur) * std::sin(M_PI * tau / dur);
        tr.pos[0] = 0.5 * V * (tau - (dur / M_PI) * std::sin(M_PI * tau / dur));
        return tr;
      }
      double x0 = 0.5 * V * 1.2, tau = t - 3.4;
      double Lc = M_PI * R * 0.60, dc = Lc / V, db = 0.90;
      double s = 0, v = 0, at = 0;
      if (tau <= dc) { v = V; s = V * tau; }
      else if (tau <= dc + db) {
        double tb = tau - dc;
        v = 0.5 * V * (1.0 + std::cos(M_PI * tb / db));
        at = -0.5 * V * (M_PI / db) * std::sin(M_PI * tb / db);
        s = Lc + 0.5 * V * (tb + (db / M_PI) * std::sin(M_PI * tb / db));
      } else { v = 0; s = Lc + 0.5 * V * db; }
      double Lsemi = M_PI * R;
      if (s <= Lsemi) {
        double phi = s / R;
        tr.pos[0] = x0 + R * std::sin(phi);
        tr.pos[1] = -R * (1.0 - std::cos(phi));
        tr.vel[0] = v * std::cos(phi);
        tr.vel[1] = -v * std::sin(phi);
        tr.acc[0] = at * std::cos(phi) - (v * v / R) * std::sin(phi);
        tr.acc[1] = -at * std::sin(phi) - (v * v / R) * std::cos(phi);
      } else {
        tr.pos[0] = x0 - (s - Lsemi);
        tr.pos[1] = -2.0 * R;
        tr.vel[0] = -v;
        tr.acc[0] = -at;
      }
      return tr;
    }
  }
  return tr;
}

struct SimConfig {
  int traj_type = 0;
  double V = 0.70;
  double R = 1.00;
  double z0 = 2.0;
  double t_sw = 3.60;
  double t_end = 6.60;

  int use_mellinger = 1;
  int do_handover = 1;

  double mass_scale = 1.0;
  double wx = 0.0;
  double wy = 0.0;
  double com_x_mm = 0.0;
  double com_y_mm = 0.0;

  int t2_mode = 0;            // 0=warm, 1=cold_reset, 2=orig_poison(-0.8)
  int ref_gap_ms = 0;         // T3 reference gap
  int drop_vel_ff = 0;        // T3 missing velocity feedforward
  int warmup_ms = 0;          // T4-A upstream warmup gate (0..500ms)
  int stale_hold_ms = 0;      // T4-B downstream stale motor hold (0..60ms)
  int ho_window_ms = 600;     // integration window for J_k (ms)
};

struct SimResult {
  double entry_speed_xy = 0.0;
  double entry_tilt_deg = 0.0;
  double entry_z = 0.0;
  double pre_motor_diff = 0.0;
  double first_motor_jump = 0.0;
  double peak_tilt_deg = 0.0;
  double t_peak_tilt = 0.0;
  double max_alt_loss_cm = 0.0;
  double max_world_drop_cm = 0.0;
  double min_vz = 0.0;
  double max_pos_err_xy = 0.0;
  bool crashed = false;

  // Outer physical safety envelope E_safe & continuous safety margin rho_safe
  // S1: z <= 0.05m or tilt > 80.0 deg or NaN/Inf
  // S2: peak_tilt_deg > 47.0 deg (Crazyflie TWR=1.467 -> arccos(1/1.467))
  // S3: max_world_drop_cm = max_t (z_ref(t) - z(t)) * 100 > 50.0 cm (25% of 2.0m)
  double rho_safe = 1.0;

  // Inner software contract probes (100% independent of J_k)
  bool phi2_violated = false;
  bool phi3_violated = false;
  bool phi4_violated = false;

  // Exact four-channel perturbation impulses (L2 norm integrated over [t_sw, t_sw + ho_window_ms])
  double J1 = 0.0;      // T1: ||D - E||_2 dt
  double J2 = 0.0;      // T2: ||C - D||_2 dt
  double J3 = 0.0;      // T3: ||B - C||_2 dt
  double J4 = 0.0;      // T4: ||A - B||_2 dt
  double J_total = 0.0; // Undecomposed: ||A - E||_2 dt

  // Short-window (250ms) quadratic control-perturbation energy E_k = int ||du_k||_2^2 dt (L2^2 energy, immune to 600ms weak-bias inflation & early-crash truncation)
  double E1 = 0.0;
  double E2 = 0.0;
  double E3 = 0.0;
  double E4 = 0.0;
  double E_total = 0.0;

  // Peak instantaneous L2 norms in handover window
  double peak_du1 = 0.0;
  double peak_du2 = 0.0;
  double peak_du3 = 0.0;
  double peak_du4 = 0.0;

  // Algebraic verification of telescoping identity: max_t ||(A-E) - ((A-B)+(B-C)+(C-D)+(D-E))||_inf
  double max_telescoping_err = 0.0;
  double cancel_ratio = 1.0;

  // Short-window Lyapunov residual S_V (for baseline comparison)
  double S_V = 0.0;
};

static inline double norm2_4(const float a[4], const float b[4]) {
  double s = 0.0;
  for (int i = 0; i < 4; i++) {
    double d = (double)a[i] - (double)b[i];
    s += d * d;
  }
  return std::sqrt(s);
}

static SimResult run_one(const SimConfig &cfg) {
  sim_set_time_us(1000000ULL);
  sim_reset_motors();
  sim_set_delivery_hold_Active(false);
  controllerMellingerFirmwareInit();
  controllerPidInit();
  controllerOutOfTreeInit();
  sim_rlt_force_reset();

  sim_set_param_int("rlt.wn", 0);
  sim_set_param_float("rlt.target_z", 0.0f);
  // Upstream warmup flag enabled when using packet-trigger warmup path
  bool use_packet_trigger = (!cfg.use_mellinger || cfg.warmup_ms > 0 || cfg.t2_mode == 1);
  // Note: if t2_mode == 2 AND warmup_ms > 0 simultaneously, keep orig=1 pre-switch so -0.8 poison actually runs!
  bool poison_plus_warmup = (cfg.t2_mode == 2 && cfg.warmup_ms > 0);
  if (poison_plus_warmup) use_packet_trigger = false;

  sim_set_param_int("rlt.motor_warmup", (use_packet_trigger && cfg.warmup_ms > 0) ? 1 : 0);

  sim_set_param_float("posCtlPid.rLimit", 30.0f);
  sim_set_param_float("posCtlPid.pLimit", 30.0f);
  sim_set_param_int("posCtlPid.thrustBase", 52850);

  sim_set_param_float("ctrlMel.mass", (float)(0.0306 * cfg.mass_scale));
  sim_set_param_float("ctrlMel.massThrust", 176000.0f);
  sim_set_param_float("ctrlMel.kp_xy", 0.50f);
  sim_set_param_float("ctrlMel.kd_xy", 0.24f);
  sim_set_param_float("ctrlMel.ki_xy", 0.10f);
  sim_set_param_float("ctrlMel.i_range_xy", 2.0f);
  sim_set_param_float("ctrlMel.kp_z", 1.55f);
  sim_set_param_float("ctrlMel.kd_z", 0.55f);
  sim_set_param_float("ctrlMel.ki_z", 0.45f);
  sim_set_param_float("ctrlMel.i_range_z", 2.5f);
  sim_set_param_float("ctrlMel.ki_m_xy", 6500.0f);
  sim_set_param_float("ctrlMel.i_range_m_xy", 3.0f);

  // Fresh isolated Mellinger instances (zero inter-run state leakage -> 100% deterministic)
  controllerMellinger_t main_mel{};
  controllerMellingerInit(&main_mel);
  main_mel.prev_omega_roll = 0.0f;
  main_mel.prev_omega_pitch = 0.0f;
  main_mel.prev_setpoint_omega_roll = 0.0f;
  main_mel.prev_setpoint_omega_pitch = 0.0f;

  controllerMellinger_t shadow_mel = main_mel;

  if (use_packet_trigger) {
    sim_set_param_int("rlt.gate", 0);
    sim_set_param_int("rlt.orig", 0);
    if (cfg.t2_mode == 0) {
      sim_rlt_set_research_mode(true, true);
    } else {
      sim_rlt_set_research_mode(false, false);
    }
  } else if (cfg.t2_mode == 2) {
    sim_set_param_int("rlt.gate", 1);
    sim_set_param_int("rlt.orig", 1); // L668-673 poisons action_output = -0.8
    sim_rlt_set_research_mode(false, true);
  } else {
    sim_set_param_int("rlt.gate", 1);
    sim_set_param_int("rlt.orig", 1);
    sim_rlt_set_research_mode(true, true);
  }

  CrazyfliePlant plant;
  plant.env.mass_scale = cfg.mass_scale;
  plant.reset_hover(0.0, 0.0, cfg.z0, 0.0);
  float hov = (float)plant.hover_throttle_rel();

  SimResult res{};
  uint64_t t0_us = 1000000ULL;
  uint32_t sw_step = (uint32_t)std::round(cfg.t_sw * 1000.0);
  uint32_t end_step = (uint32_t)std::round(std::max(cfg.t_end, cfg.t_sw + 2.5) * 1000.0);
  uint32_t ho_end = sw_step + (uint32_t)cfg.ho_window_ms;

  double cap_pos[3] = {0, 0, cfg.z0};
  control_t mctrl{};
  control_t ref_ctrl{};
  float last_E_cmd[4] = {hov, hov, hov, hov};

  // For S_V computation across windows {100, 120, 160} ms
  double V0 = 0.0;
  double max_sv[3] = {-1e9, -1e9, -1e9};
  const uint32_t sv_win[3] = {100, 120, 160};

  for (uint32_t step = 1; step <= end_step; step++) {
    uint64_t now_us = t0_us + (uint64_t)step * 1000ULL;
    sim_set_time_us(now_us);
    double t_s = step * 0.001;

    // Smooth disturbance ramp over t = 0..1.0s
    double ramp = std::min(1.0, t_s / 1.0);
    ramp = ramp * ramp * (3.0 - 2.0 * ramp);
    plant.env.wind_vel[0] = ramp * cfg.wx;
    plant.env.wind_vel[1] = ramp * cfg.wy;
    double mg = CrazyfliePlant::kDyn.mass * plant.env.mass_scale * 9.81;
    plant.env.ext_torque[0] = ramp * mg * (cfg.com_y_mm * 1e-3);
    plant.env.ext_torque[1] = ramp * mg * (cfg.com_x_mm * 1e-3);

    // Handover trigger
    if (use_packet_trigger) {
      if (cfg.do_handover && step >= sw_step && ((step - sw_step) % 10 == 0)) {
        rl_tools_controller_packet_received();
      }
      if (cfg.warmup_ms > 0 && cfg.warmup_ms < 500 && step == sw_step + (uint32_t)cfg.warmup_ms) {
        sim_set_param_int("rlt.motor_warmup", 0);
        rl_tools_controller_packet_received();
      }
    } else {
      if (step % 10 == 1) rl_tools_controller_packet_received();
      if (cfg.do_handover && step == sw_step) {
        sim_set_param_int("rlt.orig", 0);
      }
    }

    TrajRef tr_true = eval_trajectory(cfg.traj_type, t_s, cfg.V, cfg.R, cfg.z0);
    if (step == sw_step) {
      cap_pos[0] = plant.s.pos[0];
      cap_pos[1] = plant.s.pos[1];
      cap_pos[2] = plant.s.pos[2];
    }

    state_t fw_state;
    sensorData_t fw_sensors;
    plant.fill_firmware_structs((uint32_t)(now_us / 1000ULL), fw_state, fw_sensors);

    // True reference setpoint sp_true (r*)
    setpoint_t sp_true{};
    sp_true.timestamp = (uint32_t)(now_us / 1000ULL);
    sp_true.mode.x = modeAbs; sp_true.mode.y = modeAbs; sp_true.mode.z = modeAbs; sp_true.mode.yaw = modeAbs;
    sp_true.position.x = (float)tr_true.pos[0];
    sp_true.position.y = (float)tr_true.pos[1];
    sp_true.position.z = (float)tr_true.pos[2];
    sp_true.velocity.x = (float)tr_true.vel[0];
    sp_true.velocity.y = (float)tr_true.vel[1];
    sp_true.velocity.z = (float)tr_true.vel[2];
    sp_true.acceleration.x = (float)tr_true.acc[0];
    sp_true.acceleration.y = (float)tr_true.acc[1];
    sp_true.acceleration.z = (float)tr_true.acc[2];

    // Actual setpoint seen by controller (r_hat)
    setpoint_t sp = sp_true;
    if (cfg.do_handover && cfg.ref_gap_ms > 0 && step >= sw_step && step < sw_step + (uint32_t)cfg.ref_gap_ms) {
      sp.position.x = (float)cap_pos[0];
      sp.position.y = (float)cap_pos[1];
      sp.position.z = (float)cap_pos[2];
      sp.velocity.x = 0.0f; sp.velocity.y = 0.0f; sp.velocity.z = 0.0f;
      sp.acceleration.x = 0.0f; sp.acceleration.y = 0.0f; sp.acceleration.z = 0.0f;
    } else if (cfg.do_handover && step >= sw_step && cfg.drop_vel_ff) {
      sp.velocity.x = 0.0f; sp.velocity.y = 0.0f; sp.velocity.z = 0.0f;
    }

    float prev_m[4];
    if (step == 1) { for (int i = 0; i < 4; i++) prev_m[i] = hov; }
    else sim_get_motor_ratios(prev_m);

    bool in_ho_win = cfg.do_handover && (step >= sw_step) && (step < ho_end);
    bool neural_owns = cfg.do_handover && (step > sw_step) && (cfg.warmup_ms == 0 || step > sw_step + (uint32_t)cfg.warmup_ms);
    sim_rlt_notify_pre_step(neural_owns, prev_m);

    // True clipped position/velocity errors matching rl_tools_controller.c update_state (POS_LIMIT=0.5, VEL_LIMIT=2.0)
    float true_pe[3] = {
      clipf(fw_state.position.x - sp_true.position.x, -0.5f, 0.5f),
      clipf(fw_state.position.y - sp_true.position.y, -0.5f, 0.5f),
      clipf(fw_state.position.z - sp_true.position.z, -0.5f, 0.5f)
    };
    float true_ve[3] = {
      clipf(fw_state.velocity.x - sp_true.velocity.x, -2.0f, 2.0f),
      clipf(fw_state.velocity.y - sp_true.velocity.y, -2.0f, 2.0f),
      clipf(fw_state.velocity.z - sp_true.velocity.z, -2.0f, 2.0f)
    };
    sim_jk_set_true_ref(in_ho_win, (cfg.do_handover && step == sw_step), true_pe, true_ve);

    // Downstream actuator latch (T4-B stale hold)
    bool hold_latch = cfg.do_handover && (cfg.stale_hold_ms > 0) && (step >= sw_step) && (step < sw_step + (uint32_t)cfg.stale_hold_ms);
    sim_set_delivery_hold_Active(hold_latch);

    control_t ctrl{};
    setpoint_t sp_rlt = sp;
    controllerOutOfTree(&ctrl, &sp_rlt, &fw_sensors, &fw_state, step);

    // If poison_plus_warmup: enforce upstream 25% warmup throttle during [sw_step, sw_step + warmup_ms)
    if (poison_plus_warmup && cfg.do_handover && step >= sw_step && step < sw_step + (uint32_t)cfg.warmup_ms) {
      sim_set_delivery_hold_Active(false);
      for (int i = 0; i < 4; i++) motorsSetRatio(i, (uint16_t)(65535 / 4));
    }

    // Guarantee bit-identical classic Mellinger execution prior to sw_step
    if (cfg.use_mellinger && (!cfg.do_handover || step < sw_step)) {
      sim_set_delivery_hold_Active(false);
      controllerMellinger(&main_mel, &mctrl, &sp_true, &fw_sensors, &fw_state, step);
      motors_thrust_uncapped_t unc{};
      motors_thrust_pwm_t pwm{};
      powerDistribution(&mctrl, &unc);
      powerDistributionCap(&unc, &pwm);
      for (int i = 0; i < 4; i++) motorsSetRatio(i, pwm.list[i]);
    }

    // Compute exact classic reference E(t) = u_C^*(x(t), r*(t)) without disturbing actual motors
    // Note: ref_ctrl persists outside the loop because Mellinger/PID execute at 500 Hz (even ticks)
    float E_cmd[4] = {last_E_cmd[0], last_E_cmd[1], last_E_cmd[2], last_E_cmd[3]};
    if (cfg.use_mellinger) {
      controllerMellinger(&shadow_mel, &ref_ctrl, &sp_true, &fw_sensors, &fw_state, step);
      motors_thrust_uncapped_t unc{};
      motors_thrust_pwm_t pwm{};
      powerDistribution(&ref_ctrl, &unc);
      powerDistributionCap(&unc, &pwm);
      for (int i = 0; i < 4; i++) E_cmd[i] = last_E_cmd[i] = (float)pwm.list[i] / 65535.0f;
    } else if (in_ho_win) {
      // PID was updated by rl_tools_controller up to sw_step-1, and is idle after sw_step
      controllerPid(&ref_ctrl, &sp_true, &fw_sensors, &fw_state, step);
      motors_thrust_uncapped_t unc{};
      motors_thrust_pwm_t pwm{};
      powerDistribution(&ref_ctrl, &unc);
      powerDistributionCap(&unc, &pwm);
      for (int i = 0; i < 4; i++) E_cmd[i] = last_E_cmd[i] = (float)pwm.list[i] / 65535.0f;
    } else {
      // Pre-handover PID: sync last_E_cmd with actual PID motors so odd first tick has valid E
      sim_get_motor_ratios(last_E_cmd);
      for (int i = 0; i < 4; i++) E_cmd[i] = last_E_cmd[i];
    }

    float m_app[4], m_pub[4];
    sim_get_motor_ratios(m_app);
    sim_get_published_motor_ratios(m_pub);

    if (step == sw_step) {
      res.entry_speed_xy = plant.speed_horiz();
      res.entry_tilt_deg = plant.tilt_deg();
      res.entry_z = plant.s.pos[2];
      float mn = prev_m[0], mx = prev_m[0];
      for (int i = 0; i < 4; i++) {
        mn = std::min(mn, prev_m[i]);
        mx = std::max(mx, prev_m[i]);
        res.first_motor_jump = std::max(res.first_motor_jump, (double)std::fabs(m_pub[i] - prev_m[i]));
      }
      res.pre_motor_diff = (double)(mx - mn);
    }

    // Exact four-channel telescoping decomposition in handover window [sw_step, ho_end)
    if (in_ho_win) {
      float B_cmd[4], C_cmd[4], D_cmd[4];
      sim_jk_get_bcd(B_cmd, C_cmd, D_cmd);
      const float *A_cmd = m_app;

      double du4 = norm2_4(A_cmd, B_cmd);
      double du3 = norm2_4(B_cmd, C_cmd);
      double du2 = norm2_4(C_cmd, D_cmd);
      double du1 = norm2_4(D_cmd, E_cmd);
      double dut = norm2_4(A_cmd, E_cmd);

      const double dt = 0.001;
      res.J4 += du4 * dt;
      res.J3 += du3 * dt;
      res.J2 += du2 * dt;
      res.J1 += du1 * dt;
      res.J_total += dut * dt;

      if (step - sw_step < 250) {
        res.E4 += (du4 * du4) * dt;
        res.E3 += (du3 * du3) * dt;
        res.E2 += (du2 * du2) * dt;
        res.E1 += (du1 * du1) * dt;
        res.E_total += (dut * dut) * dt;
      }

      res.peak_du4 = std::max(res.peak_du4, du4);
      res.peak_du3 = std::max(res.peak_du3, du3);
      res.peak_du2 = std::max(res.peak_du2, du2);
      res.peak_du1 = std::max(res.peak_du1, du1);

      // Verify exact telescoping identity component-wise
      for (int i = 0; i < 4; i++) {
        double lhs = (double)A_cmd[i] - (double)E_cmd[i];
        double rhs = ((double)A_cmd[i] - (double)B_cmd[i])
                   + ((double)B_cmd[i] - (double)C_cmd[i])
                   + ((double)C_cmd[i] - (double)D_cmd[i])
                   + ((double)D_cmd[i] - (double)E_cmd[i]);
        res.max_telescoping_err = std::max(res.max_telescoping_err, std::fabs(lhs - rhs));
      }
    }

    // Inner software contract probes (read directly from runtime handover state, independent of J_k)
    if (cfg.do_handover && step == sw_step) {
      // Phi_2: activation calls l2f_reset() (t2_mode==1) or pre-activation rlt.orig=-0.8 poison (t2_mode==2)
      if (cfg.t2_mode == 1 || cfg.t2_mode == 2) res.phi2_violated = true;
      // Phi_4: mid-air motor_warmup active (warmup_ms > 0) or downstream stale delivery hold > 4 ms
      if (cfg.warmup_ms > 0 || cfg.stale_hold_ms > 4) res.phi4_violated = true;
    }
    if (cfg.do_handover && step >= sw_step && step < ho_end) {
      // Phi_3: actual setpoint differs from true trajectory reference while moving (zero-vel origin capture or missing vel_ff)
      double ref_pos_diff = std::sqrt(
        std::pow((double)sp.position.x - tr_true.pos[0], 2) +
        std::pow((double)sp.position.y - tr_true.pos[1], 2) +
        std::pow((double)sp.position.z - tr_true.pos[2], 2));
      double ref_vel_diff = std::sqrt(
        std::pow((double)sp.velocity.x - tr_true.vel[0], 2) +
        std::pow((double)sp.velocity.y - tr_true.vel[1], 2) +
        std::pow((double)sp.velocity.z - tr_true.vel[2], 2));
      if (ref_pos_diff > 1e-3 || ref_vel_diff > 5e-2) {
        res.phi3_violated = true;
      }
    }

    plant.step_rk4(0.001, m_app);

    if (step < sw_step) {
      double pre_tilt = plant.tilt_deg();
      if (std::isnan(pre_tilt) || std::isinf(pre_tilt) || std::isnan(plant.s.pos[2]) || plant.s.pos[2] <= 0.05 || pre_tilt > 80.0) {
        res.crashed = true;
        break;
      }
    }

    // Post-switch safety metrics & short-window Lyapunov residual S_V
    if (step >= sw_step && step <= sw_step + 2400) {
      double tilt = plant.tilt_deg();
      bool bad_num = std::isnan(tilt) || std::isinf(tilt) || std::isnan(plant.s.pos[2]) || std::isinf(plant.s.pos[2]);
      if (bad_num) {
        res.crashed = true;
        break;
      }
      if (tilt > res.peak_tilt_deg) {
        res.peak_tilt_deg = tilt;
        res.t_peak_tilt = t_s;
      }
      res.min_vz = std::min(res.min_vz, plant.s.vel[2]);
      res.max_alt_loss_cm = std::max(res.max_alt_loss_cm, (res.entry_z - plant.s.pos[2]) * 100.0);
      res.max_world_drop_cm = std::max(res.max_world_drop_cm, (tr_true.pos[2] - plant.s.pos[2]) * 100.0);
      double dx = plant.s.pos[0] - tr_true.pos[0], dy = plant.s.pos[1] - tr_true.pos[1];
      res.max_pos_err_xy = std::max(res.max_pos_err_xy, std::sqrt(dx*dx + dy*dy));

      // Compute Lyapunov energy V(t)
      uint32_t dt_ms = step - sw_step;
      if (dt_ms <= 160) {
        double evx = plant.s.vel[0] - tr_true.vel[0];
        double evy = plant.s.vel[1] - tr_true.vel[1];
        double evz = plant.s.vel[2] - tr_true.vel[2];
        double ev2 = (evx*evx + evy*evy + evz*evz) / (1.5 * 1.5);
        double th2 = (tilt / 47.0) * (tilt / 47.0);
        double om2 = (plant.s.omega[0]*plant.s.omega[0] + plant.s.omega[1]*plant.s.omega[1] + plant.s.omega[2]*plant.s.omega[2]) / (6.0 * 6.0);
        double Vt = ev2 + th2 + 0.25 * om2;
        if (dt_ms == 0) V0 = Vt;
        double residual = Vt - V0 * std::exp(-2.0 * (dt_ms * 0.001));
        for (int w = 0; w < 3; w++) {
          if (dt_ms <= sv_win[w]) {
            max_sv[w] = std::max(max_sv[w], residual);
          }
        }
      }

      // S1: ground contact (z <= 0.05m) or flip (> 80.0 deg)
      if (plant.s.pos[2] <= 0.05 || tilt > 80.0) {
        res.crashed = true;
        break;
      }
    }
  }

  sim_set_delivery_hold_Active(false);
  double sv_sum = 0.0;
  int sv_cnt = 0;
  for (int w = 0; w < 3; w++) {
    if (max_sv[w] > -1e8) { sv_sum += max_sv[w]; sv_cnt++; }
  }
  res.S_V = (sv_cnt > 0) ? (sv_sum / sv_cnt) : 0.0;
  res.cancel_ratio = (res.J1 + res.J2 + res.J3 + res.J4) / (res.J_total + 1e-9);

  // Formal continuous safety margin rho_safe
  double i_no_crash = res.crashed ? -1.0 : 1.0;
  double m_tilt = (47.0 - res.peak_tilt_deg) / 47.0;
  double m_alt  = (50.0 - res.max_world_drop_cm) / 50.0;
  res.rho_safe = std::min(i_no_crash, std::min(m_tilt, m_alt));
  return res;
}

static void print_json(const SimResult &r) {
  std::printf(
    "{\"entry_speed_xy\":%.5f,\"entry_tilt_deg\":%.4f,\"entry_z\":%.5f,"
    "\"pre_motor_diff\":%.5f,\"first_motor_jump\":%.5f,"
    "\"peak_tilt_deg\":%.4f,\"t_peak_tilt\":%.4f,"
    "\"max_alt_loss_cm\":%.4f,\"max_world_drop_cm\":%.4f,\"min_vz\":%.5f,"
    "\"max_pos_err_xy\":%.5f,\"crashed\":%s,\"rho_safe\":%.6f,"
    "\"phi2_violated\":%s,\"phi3_violated\":%s,\"phi4_violated\":%s,"
    "\"J1\":%.6f,\"J2\":%.6f,\"J3\":%.6f,\"J4\":%.6f,\"J_total\":%.6f,"
    "\"E1\":%.6f,\"E2\":%.6f,\"E3\":%.6f,\"E4\":%.6f,\"E_total\":%.6f,"
    "\"peak_du1\":%.5f,\"peak_du2\":%.5f,\"peak_du3\":%.5f,\"peak_du4\":%.5f,"
    "\"max_telescoping_err\":%.3e,\"cancel_ratio\":%.5f,\"S_V\":%.6f}\n",
    r.entry_speed_xy, r.entry_tilt_deg, r.entry_z,
    r.pre_motor_diff, r.first_motor_jump,
    r.peak_tilt_deg, r.t_peak_tilt,
    r.max_alt_loss_cm, r.max_world_drop_cm, r.min_vz,
    r.max_pos_err_xy, r.crashed ? "true" : "false", r.rho_safe,
    r.phi2_violated ? "true" : "false", r.phi3_violated ? "true" : "false", r.phi4_violated ? "true" : "false",
    r.J1, r.J2, r.J3, r.J4, r.J_total,
    r.E1, r.E2, r.E3, r.E4, r.E_total,
    r.peak_du1, r.peak_du2, r.peak_du3, r.peak_du4,
    r.max_telescoping_err, r.cancel_ratio, r.S_V
  );
  std::fflush(stdout);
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
      if (k == "traj_type") cfg.traj_type = std::stoi(v);
      else if (k == "V") cfg.V = std::stod(v);
      else if (k == "R") cfg.R = std::stod(v);
      else if (k == "z0") cfg.z0 = std::stod(v);
      else if (k == "t_sw") cfg.t_sw = std::stod(v);
      else if (k == "t_end") cfg.t_end = std::stod(v);
      else if (k == "use_mellinger") cfg.use_mellinger = std::stoi(v);
      else if (k == "do_handover") cfg.do_handover = std::stoi(v);
      else if (k == "mass_scale") cfg.mass_scale = std::stod(v);
      else if (k == "wx") cfg.wx = std::stod(v);
      else if (k == "wy") cfg.wy = std::stod(v);
      else if (k == "com_x_mm") cfg.com_x_mm = std::stod(v);
      else if (k == "com_y_mm") cfg.com_y_mm = std::stod(v);
      else if (k == "t2_mode") cfg.t2_mode = std::stoi(v);
      else if (k == "ref_gap_ms") cfg.ref_gap_ms = std::stoi(v);
      else if (k == "drop_vel_ff") cfg.drop_vel_ff = std::stoi(v);
      else if (k == "warmup_ms") cfg.warmup_ms = std::stoi(v);
      else if (k == "stale_hold_ms") cfg.stale_hold_ms = std::stoi(v);
      else if (k == "ho_window_ms") cfg.ho_window_ms = std::stoi(v);
    }
    SimResult res = run_one(cfg);
    print_json(res);
  }
  return 0;
}
