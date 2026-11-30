#include <rl_tools/operations/cpu.h>
#include <rl_tools/nn/layers/standardize/operations_generic.h>
#include <rl_tools/nn/layers/dense/operations_generic.h>
#include <rl_tools/nn/layers/sample_and_squash/operations_generic.h>
#include <rl_tools/nn/layers/gru/operations_generic.h>
#include <rl_tools/nn_models/mlp/operations_generic.h>
#include <rl_tools/nn_models/sequential/operations_generic.h>
#include <rl_tools/inference/executor/executor.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "actor.h"
#include "sim_hal.h"

namespace rlt = rl_tools;

namespace other {
    using DEV_SPEC = rlt::devices::DefaultCPUSpecification;
    using DEVICE = rlt::devices::CPU<DEV_SPEC>;
}

struct RL_TOOLS_INFERENCE_APPLICATIONS_L2F_CONFIG {
    using DEVICE = other::DEVICE;
    using TI = typename other::DEVICE::index_t;
    using RNG = other::DEVICE::SPEC::RANDOM::ENGINE<>;
    static constexpr TI TEST_SEQUENCE_LENGTH_ACTUAL = 5;
    static constexpr TI TEST_BATCH_SIZE_ACTUAL = 2;
    using ACTOR_TYPE_ORIGINAL = rlt::checkpoint::actor::TYPE;
    using POLICY_TEST = rlt::checkpoint::actor::TYPE::template CHANGE_BATCH_SIZE<TI, 1>::template CHANGE_SEQUENCE_LENGTH<TI, 1>;
    using POLICY = ACTOR_TYPE_ORIGINAL::template CHANGE_BATCH_SIZE<TI, 1>::template CHANGE_SEQUENCE_LENGTH<TI, 1>;
    using TYPE_POLICY = typename POLICY::SPEC::TYPE_POLICY;
    using T = typename TYPE_POLICY::DEFAULT;
    static auto& policy() {
        return rlt::checkpoint::actor::module;
    }
    static constexpr TI ACTION_HISTORY_LENGTH = 1;
    static constexpr TI CONTROL_INTERVAL_INTERMEDIATE_NS = 1 * 1000 * 1000; // 1000 Hz stabilizer loop
    static constexpr TI CONTROL_INTERVAL_NATIVE_NS = 10 * 1000 * 1000;      // 100 Hz native GRU step
    static constexpr TI TIMING_STATS_NUM_STEPS = 100;
    static constexpr bool FORCE_SYNC_INTERMEDIATE = true;
    static constexpr TI FORCE_SYNC_NATIVE = 10;
    static constexpr bool FORCE_SYNC_NATIVE_RUNTIME = false;
    static constexpr bool DYNAMIC_ALLOCATION = false;
    struct WARNING_LEVELS: rlt::inference::executor::WarningLevelsDefault<TYPE_POLICY> {
        static constexpr T INTERMEDIATE_TIMING_JITTER_HIGH_THRESHOLD = 1.3;
        static constexpr T INTERMEDIATE_TIMING_JITTER_LOW_THRESHOLD = 0.7;
    };
};

// Rename upstream reset/control symbols so we can wrap them cleanly
#define rl_tools_inference_applications_l2f_reset _upstream_rlt_l2f_reset
#define rl_tools_inference_applications_l2f_control _upstream_rlt_l2f_control
#include <rl_tools/inference/applications/l2f/c_backend.h>
#undef rl_tools_inference_applications_l2f_reset
#undef rl_tools_inference_applications_l2f_control

static bool g_teacher_force_shadow = false;
static bool g_skip_activation_reset = false;
static bool g_neural_owns_motors = false;
static bool g_initialized_once = false;
static float g_last_applied_ratios[4] = {0, 0, 0, 0};
static float g_last_obs22[22] = {0};
static float g_last_act4[4] = {0};

// Exact J_k decomposition read-only shadow state (zero effect on real controller)
static rl_tools::inference::applications::L2F<rl_tools::inference::applications::l2f::SPEC> g_shadow_exec;
static bool g_shadow_initialized = false;
static bool g_jk_in_handover = false;
static bool g_jk_is_sw_step = false;
static float g_true_pos_err[3] = {0, 0, 0};
static float g_true_vel_err[3] = {0, 0, 0};

// Outputs B, C, D in motor-ratio space [0, 1]^4 from the latest step
static float g_last_B[4] = {0, 0, 0, 0};
static float g_last_C[4] = {0, 0, 0, 0};
static float g_last_D[4] = {0, 0, 0, 0};

static inline float clamp01(float v) {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

static inline void to_l2f_obs(
    const RLtoolsInferenceApplicationsL2FObservation& c_obs,
    rl_tools::inference::applications::l2f::Observation<rl_tools::inference::applications::l2f::SPEC>& out)
{
    for (int i = 0; i < 3; i++) {
        out.position[i] = c_obs.position[i];
        out.orientation[i] = c_obs.orientation[i];
        out.linear_velocity[i] = c_obs.linear_velocity[i];
        out.angular_velocity[i] = c_obs.angular_velocity[i];
    }
    out.orientation[3] = c_obs.orientation[3];
    for (int i = 0; i < 4; i++) {
        out.previous_action[i] = c_obs.previous_action[i];
    }
    out.position_set = true;
    out.orientation_set = true;
    out.linear_velocity_set = true;
    out.angular_velocity_set = true;
    out.previous_action_set = true;
}

extern "C" void sim_rlt_set_research_mode(bool teacher_force_shadow, bool skip_activation_reset) {
    g_teacher_force_shadow = teacher_force_shadow;
    g_skip_activation_reset = skip_activation_reset;
}

extern "C" void sim_rlt_notify_pre_step(bool neural_owns_motors, const float last_applied_motor_ratios[4]) {
    g_neural_owns_motors = neural_owns_motors;
    for (int i = 0; i < 4; i++) {
        g_last_applied_ratios[i] = last_applied_motor_ratios[i];
    }
}

extern "C" void sim_jk_set_true_ref(bool in_handover, bool is_sw_step, const float true_pos_err[3], const float true_vel_err[3]) {
    g_jk_in_handover = in_handover;
    g_jk_is_sw_step = is_sw_step;
    for (int i = 0; i < 3; i++) {
        g_true_pos_err[i] = true_pos_err[i];
        g_true_vel_err[i] = true_vel_err[i];
    }
}

extern "C" void sim_jk_get_bcd(float out_B[4], float out_C[4], float out_D[4]) {
    for (int i = 0; i < 4; i++) {
        out_B[i] = g_last_B[i];
        out_C[i] = g_last_C[i];
        out_D[i] = g_last_D[i];
    }
}

extern "C" void sim_rlt_force_reset(void) {
    using namespace rl_tools::inference::applications::l2f;
    _upstream_rlt_l2f_reset();
    g_initialized_once = true;
    if (!g_shadow_initialized) {
        rl_tools::malloc(device, g_shadow_exec);
        g_shadow_initialized = true;
    }
    rl_tools::reset(device, g_shadow_exec, CONFIG::policy(), rng);
}

extern "C" void rl_tools_inference_applications_l2f_reset(void) {
    if (g_initialized_once && g_skip_activation_reset) {
        using namespace rl_tools::inference::applications::l2f;
        for (int i = 0; i < 4; i++) {
            executor.action_history[0][i] = 2.0f * g_last_applied_ratios[i] - 1.0f;
            g_shadow_exec.action_history[0][i] = 2.0f * g_last_applied_ratios[i] - 1.0f;
        }
        return;
    }
    _upstream_rlt_l2f_reset();
    g_initialized_once = true;
}

extern "C" RLtoolsInferenceExecutorStatus rl_tools_inference_applications_l2f_control(
    RLtoolsInferenceTimestamp nanoseconds,
    RLtoolsInferenceApplicationsL2FObservation* c_observation,
    RLtoolsInferenceApplicationsL2FAction* c_action)
{
    using namespace rl_tools::inference::applications::l2f;
    RLtoolsInferenceApplicationsL2FObservation obs_actual = *c_observation;
    if (g_teacher_force_shadow && !g_neural_owns_motors) {
        for (int i = 0; i < 4; i++) {
            obs_actual.previous_action[i] = 2.0f * g_last_applied_ratios[i] - 1.0f;
        }
    }

    // 1) Snapshot pre-step actual executor state h_act BEFORE advancing it
    auto act_pre = executor;

    // 2) Execute actual policy -> B = pi_theta(x, h_act, r_hat)
    auto status = _upstream_rlt_l2f_control(nanoseconds, &obs_actual, c_action);
    for (int i = 0; i < 22; i++) {
        g_last_obs22[i] = rlt::get(device, executor.input, 0, i);
    }
    for (int i = 0; i < 4; i++) {
        g_last_act4[i] = c_action->action[i];
        g_last_B[i] = clamp01((c_action->action[i] + 1.0f) * 0.5f);
    }

    // 3) Compute C = pi_theta(x, h_act, r*) and D = pi_theta(x, h*, r*) during handover window
    if (g_jk_in_handover) {
        // C: same h_act, same prev_action as actual, ONLY reference replaced with r*
        RLtoolsInferenceApplicationsL2FObservation obs_C = obs_actual;
        for (int i = 0; i < 3; i++) {
            obs_C.position[i] = g_true_pos_err[i];
            obs_C.linear_velocity[i] = g_true_vel_err[i];
        }
        rl_tools::inference::applications::l2f::Observation<SPEC> l2f_obs_C;
        to_l2f_obs(obs_C, l2f_obs_C);
        rl_tools::inference::applications::l2f::Action<SPEC> act_C;
        auto rng_c = rng;
        rl_tools::control(device, act_pre, nanoseconds, CONFIG::policy(), l2f_obs_C, act_C, rng_c);
        for (int i = 0; i < 4; i++) {
            g_last_C[i] = clamp01((act_C.action[i] + 1.0f) * 0.5f);
        }

        // D: warm shadow h*, true reference r*, clean prev_action
        auto sh_pre = g_shadow_exec;
        RLtoolsInferenceApplicationsL2FObservation obs_D = obs_C;
        if (!g_neural_owns_motors) {
            for (int i = 0; i < 4; i++) {
                obs_D.previous_action[i] = 2.0f * g_last_applied_ratios[i] - 1.0f;
            }
        }
        rl_tools::inference::applications::l2f::Observation<SPEC> l2f_obs_D;
        to_l2f_obs(obs_D, l2f_obs_D);
        rl_tools::inference::applications::l2f::Action<SPEC> act_D;
        auto rng_d = rng;
        rl_tools::control(device, sh_pre, nanoseconds, CONFIG::policy(), l2f_obs_D, act_D, rng_d);
        for (int i = 0; i < 4; i++) {
            g_last_D[i] = clamp01((act_D.action[i] + 1.0f) * 0.5f);
        }

        // Advance persistent warm-shadow g_shadow_exec along the SAME post-switch input stream
        // as actual (x, r_hat, prev_act_clean) so clean T2 stays bit-identical to actual (J2 === 0)
        // while faulty T2's initial hidden-state mismatch decays naturally via GRU dynamics.
        RLtoolsInferenceApplicationsL2FObservation obs_sh_adv = obs_actual;
        if (!g_neural_owns_motors) {
            for (int i = 0; i < 4; i++) {
                obs_sh_adv.previous_action[i] = 2.0f * g_last_applied_ratios[i] - 1.0f;
            }
        }
        rl_tools::inference::applications::l2f::Observation<SPEC> l2f_obs_sh;
        to_l2f_obs(obs_sh_adv, l2f_obs_sh);
        rl_tools::inference::applications::l2f::Action<SPEC> act_sh;
        auto rng_sh = rng;
        rl_tools::control(device, g_shadow_exec, nanoseconds, CONFIG::policy(), l2f_obs_sh, act_sh, rng_sh);
    } else {
        // Pre-handover: advance warm-shadow executor with true state, true ref r*, teacher-forced classic motors
        RLtoolsInferenceApplicationsL2FObservation obs_sh = *c_observation;
        for (int i = 0; i < 3; i++) {
            obs_sh.position[i] = g_true_pos_err[i];
            obs_sh.linear_velocity[i] = g_true_vel_err[i];
        }
        for (int i = 0; i < 4; i++) {
            obs_sh.previous_action[i] = 2.0f * g_last_applied_ratios[i] - 1.0f;
        }
        rl_tools::inference::applications::l2f::Observation<SPEC> l2f_obs_sh;
        to_l2f_obs(obs_sh, l2f_obs_sh);
        rl_tools::inference::applications::l2f::Action<SPEC> act_sh;
        auto rng_sh = rng;
        rl_tools::control(device, g_shadow_exec, nanoseconds, CONFIG::policy(), l2f_obs_sh, act_sh, rng_sh);
        for (int i = 0; i < 4; i++) {
            g_last_C[i] = g_last_B[i];
            g_last_D[i] = clamp01((act_sh.action[i] + 1.0f) * 0.5f);
        }
    }

    return status;
}

extern "C" void sim_rlt_get_gru(float out_gru[16]) {
    using namespace rl_tools::inference::applications::l2f;
    auto& gru_tensor = rlt::get<1>(executor.executor.policy_state.content_state.states).state;
    for (int i = 0; i < 16; i++) {
        out_gru[i] = rlt::get(device, gru_tensor, 0, i);
    }
}

extern "C" void sim_rlt_set_gru(const float in_gru[16]) {
    using namespace rl_tools::inference::applications::l2f;
    auto& gru1 = rlt::get<1>(executor.executor.policy_state.content_state.states).state;
    auto& gru2 = rlt::get<1>(executor.executor.policy_state_temp.content_state.states).state;
    for (int i = 0; i < 16; i++) {
        rlt::set(device, gru1, in_gru[i], 0, i);
        rlt::set(device, gru2, in_gru[i], 0, i);
    }
}

extern "C" void sim_rlt_get_last_io(float out_obs22[22], float out_act4[4]) {
    for (int i = 0; i < 22; i++) out_obs22[i] = g_last_obs22[i];
    for (int i = 0; i < 4; i++) out_act4[i] = g_last_act4[i];
}
