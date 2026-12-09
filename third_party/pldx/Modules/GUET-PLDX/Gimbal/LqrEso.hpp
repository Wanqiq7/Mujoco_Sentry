#pragma once

/*
 * Header-only C++ adaptation of LYHrmer/gimbal-lqr-eso.
 * Source: d056b38b1ba081f670e4613a33d6e598510e2b24
 * include/{yaw,gimbal}_controller.h and src/{yaw,gimbal}_controller.c.
 * Arithmetic, checks, update order and lifecycle retain the upstream contract.
 * Detail state layout is reordered for Ozone; it is not a C ABI.
 *
 * MIT License
 *
 * Copyright (c) 2026 LYHrmer
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#if defined(__FAST_MATH__) || \
    (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Finite-value checks require disabling fast-math and finite-math-only"
#endif

namespace pldx_lqr_eso_detail {
/* All angles are continuous, unwrapped output-shaft radians. No implicit wrap.
 * Torque is N.m, time is seconds. No allocation, I/O, driver, or auto-enable.
 * Configure once before init; use reset after a deliberate fault
 * acknowledgement. Do not compile with -ffast-math: finite-value checks are
 * part of the contract. */
struct YawConfig {
  float inertia_kg_m2;
  float damping_nm_s_rad;
  float k_position;
  float k_velocity;
  float k_integral;
  float integral_limit_nm;
  float antiwindup_rate_s;
  float coulomb_nm;
  float coulomb_velocity_rad_s;
  float eso_bandwidth_rad_s; /* 0 disables observer. */
  float eso_gain;            /* [0,1]; 0 observes without compensating. */
  float disturbance_limit_nm;
  float compensation_limit_nm;
  float compensation_slew_nm_s;
  float torque_limit_nm; /* Application limit, NOT protocol TMAX. */
  float torque_slew_nm_s;
  float dt_min_s;
  float dt_max_s;
  float feedback_timeout_s;
  float reference_timeout_s;
  float position_min_rad;
  float position_max_rad;
  float velocity_limit_rad_s;
  float tracking_error_limit_rad;
  float velocity_error_filter_tau_s; /* 0 bypasses; >0 filters ref - measured
                                        velocity. */
};

struct YawFeedback {
  float position_rad;
  float velocity_rad_s;
  float age_s;             /* Computed by host from a monotonic clock. */
  float applied_torque_nm; /* Optional mean torque over PREVIOUS interval. */
  bool valid;
  bool applied_torque_valid; /* false: observer uses last limited command. */
};

struct YawReference {
  float position_rad;
  float velocity_rad_s;
  float acceleration_rad_s2;
  float age_s; /* Seconds since source sample, not loop readout. */
  bool valid;
};

enum class Status {
  OK = 0,
  WARMUP = 1,
  BAD_ARGUMENT = 2,
  BAD_CONFIG = 3,
  BAD_TIMING = 4,
  BAD_FEEDBACK = 5,
  STALE_FEEDBACK = 6,
  BAD_REFERENCE = 7,
  STALE_REFERENCE = 8,
  POSITION_LIMIT = 9,
  VELOCITY_LIMIT = 10,
  TRACKING_LIMIT = 11,
  NUMERIC_FAULT = 12
};
using YawStatus = Status;

enum Flag : uint32_t {
  TORQUE_LIMITED = 1u << 0,
  SLEW_LIMITED = 1u << 1,
  INTEGRAL_LIMITED = 1u << 2,
  DISTURBANCE_LIMITED = 1u << 3,
  COMPENSATION_LIMITED = 1u << 4
};

struct YawOutput {
  float torque_nm;
  float unconstrained_torque_nm;
  float feedforward_nm;
  float feedback_nm;
  float integral_nm;
  float compensation_nm;
  float disturbance_nm;
  float position_error_rad;   /* reference - measurement */
  float velocity_error_rad_s; /* Error used for feedback, after optional filter.
                               */
  uint32_t flags;
  YawStatus status;
};

/* Exposed for static allocation and diagnostics, not for direct mutation. */
struct YawController {
  YawStatus fault;
  bool initialized;
  bool ready;
  float observer_position_rad;
  float observer_velocity_rad_s;
  float last_velocity_rad_s;
  float last_torque_nm;
  float observer_disturbance_nm;
  float integral_nm;
  float compensation_nm;
  float velocity_error_filtered_rad_s;
  YawConfig config;
};

inline bool yaw_config_valid(const YawConfig *config);
inline bool yaw_controller_init(YawController *controller,
                                const YawConfig *config);
/* Explicitly clears a latched fault/history; next valid step outputs zero. */
inline void yaw_controller_reset(YawController *controller);
/* A lower limit takes precedence over slew continuity on the next step. */
inline bool yaw_controller_set_torque_limit(YawController *controller,
                                            float limit_nm);
/* Faults latch and return exact software zero, bypassing slew. Caller must
 * implement motor disable/watchdog; zero torque alone is not a physical stop.
 * A successful call represents one measured control interval. Never silently
 * substitute nominal dt. First valid call seeds ESO and returns Status::WARMUP.
 */
inline YawStatus yaw_controller_step(YawController *controller,
                                     const YawFeedback *feedback,
                                     const YawReference *reference, float dt_s,
                                     YawOutput *output);
/* Known passive load: plant J*a = motor_torque - drag - load + residual.
 * current_load is added BEFORE all output limits and integral back-calculation.
 * previous_load is the held model load over the PREVIOUS interval, subtracted
 * in the observer. Feedback applied_torque remains total motor torque.
 * Both loads must be finite. The legacy step uses zero for both. */
inline YawStatus yaw_controller_step_with_load(
    YawController *controller, const YawFeedback *feedback,
    const YawReference *reference, float dt_s, float current_load_nm,
    float previous_load_nm, YawOutput *output);
/* Host/axis adapter fault injection; preserves an existing fault. Only fault
 * statuses are accepted. This outputs software zero, not a physical stop. */
inline YawStatus yaw_controller_latch_fault(YawController *controller,
                                            YawStatus reason,
                                            YawOutput *output);
inline const char *yaw_status_string(YawStatus status);

/* Single-axis adapter. Allocate separate instances for yaw and pitch.
 * The legacy Yaw* types express SI axis quantities and remain
 * source-compatible. Pitch gravity uses world inclination; joint limits use
 * encoder-relative angle. Positive angle, angular velocity and motor torque
 * must share one direction. */
struct GimbalConfig {
  YawConfig control;
  float gravity_cos_nm; /* Required holding torque
                           A*cos(theta_g)+B*sin(theta_g). */
  float gravity_sin_nm;
  float joint_min_rad; /* Verified mechanical boundaries, relative encoder. */
  float joint_max_rad;
  float joint_margin_rad; /* References must stay inside this inset. */
  bool pitch_enabled;     /* false: exact legacy yaw path; pose may be NULL. */
};

struct GimbalPose {
  float joint_position_rad;
  float joint_velocity_rad_s;
  float gravity_angle_rad; /* Inclination to horizontal, not encoder zero. */
  float age_s;             /* Age of the oldest source used in this pose. */
  bool valid;
};

struct GimbalOutput {
  YawOutput control;
  float gravity_feedforward_nm; /* Term used in this step, zero on warmup/fault.
                                 */
  float joint_reference_rad;
};

struct GimbalController {
  bool initialized;
  float last_gravity_nm;
  YawController core;
  GimbalConfig config;
};

inline bool gimbal_config_valid(const GimbalConfig *config);
/* Pitch reference bounds, rounded inward to representable float endpoints.
 * Host clamps and endpoint velocity checks must use these same values instead
 * of recomputing joint_min + margin / joint_max - margin with float arithmetic.
 * Only pitch_enabled and joint geometry are validated here; use
 * gimbal_config_valid() for the complete controller/gravity configuration.
 * Returns false if disabled, invalid, or fewer than two distinct floats fit
 * inside the inset. On failure, non-NULL outputs are zeroed. Outputs must be
 * distinct and must not alias config. Physical hard limits remain unchanged. */
inline bool gimbal_joint_reference_bounds(const GimbalConfig *config,
                                          float *low_rad, float *high_rad);
inline bool gimbal_controller_init(GimbalController *controller,
                                   const GimbalConfig *config);
inline void gimbal_controller_reset(GimbalController *controller);
inline bool gimbal_controller_set_torque_limit(GimbalController *controller,
                                               float limit_nm);
/* Pitch assumes the planar relation q_joint_ref=q_joint+q_ref-q_feedback.
 * Supply continuous angles in a coherent snapshot. General tilted-axis/roll
 * geometry requires a host coordinate transform, not this planar adapter.
 * Invalid/stale pose and joint/reference violations latch a core fault. Limits
 * reject references; they are not a braking trajectory or a mechanical stop.
 * Fault/warmup output is zero: a gravity-loaded axis can fall. Host owns brake,
 * counterbalance/support, inhibit/disable and deliberate fault recovery. */
inline YawStatus gimbal_controller_step(GimbalController *controller,
                                        const YawFeedback *feedback,
                                        const YawReference *reference,
                                        const GimbalPose *pose, float dt_s,
                                        GimbalOutput *output);
/* Custom pitch gravity model, with the SAME pose/joint/fault/limiter checks.
 * Requires pitch_enabled=true and both built-in gravity coefficients zero.
 * holding_torque_nm is the signed motor torque needed to balance gravity:
 * plant J*a = motor_torque - drag - holding_torque + residual.
 * Pass the CURRENT model value; the adapter retains the previous value for ESO.
 * Include all model input source ages in pose.age_s; retain valid pose fields.
 * No extra gravity may be added after this call. This is not a PRBS/excitation
 * input or a measured torque. Reset on deliberate control/model transitions.
 * Existing struct layouts and the built-in-model step remain unchanged. */
inline YawStatus gimbal_controller_step_with_gravity(
    GimbalController *controller, const YawFeedback *feedback,
    const YawReference *reference, const GimbalPose *pose, float dt_s,
    float holding_torque_nm, GimbalOutput *output);

inline float clampf(float x, float low, float high) {
  return fminf(fmaxf(x, low), high);
}

inline bool yaw_config_valid(const YawConfig *c) {
  if (c == NULL) return false;
  const float values[] = {c->inertia_kg_m2,
                          c->damping_nm_s_rad,
                          c->k_position,
                          c->k_velocity,
                          c->k_integral,
                          c->integral_limit_nm,
                          c->antiwindup_rate_s,
                          c->coulomb_nm,
                          c->coulomb_velocity_rad_s,
                          c->eso_bandwidth_rad_s,
                          c->eso_gain,
                          c->disturbance_limit_nm,
                          c->compensation_limit_nm,
                          c->compensation_slew_nm_s,
                          c->torque_limit_nm,
                          c->torque_slew_nm_s,
                          c->dt_min_s,
                          c->dt_max_s,
                          c->feedback_timeout_s,
                          c->reference_timeout_s,
                          c->position_min_rad,
                          c->position_max_rad,
                          c->velocity_limit_rad_s,
                          c->tracking_error_limit_rad,
                          c->velocity_error_filter_tau_s};
  for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
    if (!std::isfinite(values[i])) return false;
  /* Necessary nominal continuous-time stability condition only. Discrete
   * poles, delay, saturation and the full ESO loop still need validation. */
  const double damping = (double)c->damping_nm_s_rad + (double)c->k_velocity;
  if (damping <= 0.0 || (c->k_integral > 0.0f &&
                         damping * (double)c->k_position <=
                             (double)c->inertia_kg_m2 * (double)c->k_integral))
    return false;
  return c->inertia_kg_m2 >= 1e-7f && c->damping_nm_s_rad >= 0.0f &&
         c->k_position > 0.0f && c->k_velocity >= 0.0f &&
         c->k_integral >= 0.0f && c->integral_limit_nm >= 0.0f &&
         c->antiwindup_rate_s >= 0.0f &&
         (c->k_integral == 0.0f ||
          (c->integral_limit_nm > 0.0f && c->antiwindup_rate_s > 0.0f)) &&
         c->coulomb_nm >= 0.0f && c->coulomb_velocity_rad_s > 0.0f &&
         c->eso_bandwidth_rad_s >= 0.0f && c->eso_gain >= 0.0f &&
         c->eso_gain <= 1.0f && c->disturbance_limit_nm > 0.0f &&
         c->compensation_limit_nm > 0.0f && c->compensation_slew_nm_s > 0.0f &&
         (c->eso_bandwidth_rad_s > 0.0f || c->eso_gain == 0.0f) &&
         c->torque_limit_nm > 0.0f && c->torque_slew_nm_s > 0.0f &&
         c->dt_min_s >= 1e-6f && c->dt_max_s >= c->dt_min_s &&
         c->dt_max_s <= 0.05f && c->eso_bandwidth_rad_s * c->dt_max_s <= 1.0f &&
         c->feedback_timeout_s > 0.0f && c->reference_timeout_s > 0.0f &&
         c->position_min_rad < c->position_max_rad &&
         c->velocity_limit_rad_s > 0.0f && c->tracking_error_limit_rad > 0.0f &&
         c->velocity_error_filter_tau_s >= 0.0f;
}

inline void clear_history(YawController *c) {
  c->observer_position_rad = 0.0f;
  c->observer_velocity_rad_s = 0.0f;
  c->observer_disturbance_nm = 0.0f;
  c->integral_nm = 0.0f;
  c->compensation_nm = 0.0f;
  c->last_torque_nm = 0.0f;
  c->last_velocity_rad_s = 0.0f;
  c->velocity_error_filtered_rad_s = 0.0f;
  c->ready = false;
}

inline bool yaw_controller_init(YawController *c, const YawConfig *config) {
  if (c == NULL) return false;
  /* Copy before clearing, so init(c, &c->config) is well-defined. */
  if (!yaw_config_valid(config)) {
    std::memset(c, 0, sizeof(*c));
    c->fault = Status::BAD_CONFIG;
    return false;
  }
  const YawConfig copy = *config;
  std::memset(c, 0, sizeof(*c));
  c->config = copy;
  c->initialized = true;
  c->fault = Status::OK;
  return true;
}

inline void yaw_controller_reset(YawController *c) {
  if (c == NULL) return;
  clear_history(c);
  c->fault = c->initialized ? Status::OK : Status::BAD_CONFIG;
}

inline bool yaw_controller_set_torque_limit(YawController *c, float limit_nm) {
  if (c == NULL || !c->initialized || !std::isfinite(limit_nm) ||
      limit_nm <= 0.0f)
    return false;
  c->config.torque_limit_nm = limit_nm;
  return true;
}

inline YawStatus fault(YawController *c, YawOutput *out, YawStatus reason) {
  if (c != NULL) {
    clear_history(c);
    c->fault = reason;
  }
  if (out != NULL) {
    std::memset(out, 0, sizeof(*out));
    out->status = reason;
  }
  return reason;
}

inline YawStatus yaw_controller_latch_fault(YawController *c, YawStatus reason,
                                            YawOutput *out) {
  if (c == NULL) return fault(c, out, Status::BAD_ARGUMENT);
  if (!c->initialized) return fault(c, out, Status::BAD_CONFIG);
  if (c->fault != Status::OK) return fault(c, out, c->fault);
  if (reason < Status::BAD_ARGUMENT || reason > Status::NUMERIC_FAULT)
    reason = Status::BAD_ARGUMENT;
  return fault(c, out, reason);
}

inline float friction(const YawConfig *c, float velocity) {
  return c->coulomb_nm * tanhf(velocity / c->coulomb_velocity_rad_s);
}

inline bool finite_history(const YawController *c) {
  return std::isfinite(c->observer_position_rad) &&
         std::isfinite(c->observer_velocity_rad_s) &&
         std::isfinite(c->observer_disturbance_nm) &&
         std::isfinite(c->integral_nm) && std::isfinite(c->compensation_nm) &&
         std::isfinite(c->last_torque_nm) &&
         std::isfinite(c->last_velocity_rad_s) &&
         std::isfinite(c->velocity_error_filtered_rad_s);
}

/* Predict/correct ESO for the residual double-integrator model.
 * Nominal drag is an explicitly known, held input from the last measurement.
 * z_d is residual disturbance torque (N.m), not total acceleration: therefore
 * nominal viscous/Coulomb feedforward is not compensated a second time.
 * For fixed h, constant held inputs and no clamps, all three error poles are
 * p=exp(-w*h). This is NOT a proof for the full nonlinear saturated loop.
 */
inline bool update_observer(YawController *c, const YawFeedback *f, float h,
                            float previous_load_nm, uint32_t *flags) {
  const YawConfig *cfg = &c->config;
  if (cfg->eso_bandwidth_rad_s == 0.0f) {
    c->observer_position_rad = f->position_rad;
    c->observer_velocity_rad_s = f->velocity_rad_s;
    c->observer_disturbance_nm = 0.0f;
    return true;
  }
  const float u =
      f->applied_torque_valid ? f->applied_torque_nm : c->last_torque_nm;
  const float net = u - cfg->damping_nm_s_rad * c->last_velocity_rad_s -
                    friction(cfg, c->last_velocity_rad_s) +
                    c->observer_disturbance_nm - previous_load_nm;
  const float acceleration = net / cfg->inertia_kg_m2;
  const float pred_p = c->observer_position_rad +
                       h * c->observer_velocity_rad_s +
                       0.5f * h * h * acceleration;
  const float pred_v = c->observer_velocity_rad_s + h * acceleration;
  const float innovation = f->position_rad - pred_p;
  const float wh = cfg->eso_bandwidth_rad_s * h;
  const float q = -expm1f(-wh); /* 1-exp(-wh), accurate for small wh. */
  const float l1 = -expm1f(-3.0f * wh);
  const float l2 = 1.5f * q * q * (2.0f - q) / h;
  const float l3 = cfg->inertia_kg_m2 * q * q * q / (h * h);
  const float next_d = c->observer_disturbance_nm + l3 * innovation;
  c->observer_position_rad = pred_p + l1 * innovation;
  c->observer_velocity_rad_s = pred_v + l2 * innovation;
  if (!std::isfinite(next_d) || !std::isfinite(c->observer_position_rad) ||
      !std::isfinite(c->observer_velocity_rad_s))
    return false;
  c->observer_disturbance_nm =
      clampf(next_d, -cfg->disturbance_limit_nm, cfg->disturbance_limit_nm);
  if (next_d != c->observer_disturbance_nm) *flags |= DISTURBANCE_LIMITED;
  return true;
}

inline YawStatus yaw_controller_step(YawController *c, const YawFeedback *f,
                                     const YawReference *r, float h,
                                     YawOutput *out) {
  return yaw_controller_step_with_load(c, f, r, h, 0.0f, 0.0f, out);
}

inline YawStatus yaw_controller_step_with_load(
    YawController *c, const YawFeedback *f, const YawReference *r, float h,
    float current_load_nm, float previous_load_nm, YawOutput *out) {
  if (out != NULL) std::memset(out, 0, sizeof(*out));
  if (c == NULL) return fault(c, out, Status::BAD_ARGUMENT);
  if (!c->initialized) return fault(c, out, Status::BAD_CONFIG);
  /* A later caller error must not replace the latched root cause. */
  if (c->fault != Status::OK) return fault(c, out, c->fault);
  if (f == NULL || r == NULL || out == NULL)
    return fault(c, out, Status::BAD_ARGUMENT);
  if (!std::isfinite(current_load_nm) || !std::isfinite(previous_load_nm))
    return fault(c, out, Status::NUMERIC_FAULT);
  const YawConfig *cfg = &c->config;
  if (!std::isfinite(h) || h < cfg->dt_min_s || h > cfg->dt_max_s)
    return fault(c, out, Status::BAD_TIMING);
  if (!f->valid || !std::isfinite(f->position_rad) ||
      !std::isfinite(f->velocity_rad_s) || !std::isfinite(f->age_s) ||
      f->age_s < 0.0f ||
      (f->applied_torque_valid && !std::isfinite(f->applied_torque_nm)))
    return fault(c, out, Status::BAD_FEEDBACK);
  if (f->age_s > cfg->feedback_timeout_s)
    return fault(c, out, Status::STALE_FEEDBACK);
  if (!r->valid || !std::isfinite(r->position_rad) ||
      !std::isfinite(r->velocity_rad_s) ||
      !std::isfinite(r->acceleration_rad_s2) || !std::isfinite(r->age_s) ||
      r->age_s < 0.0f)
    return fault(c, out, Status::BAD_REFERENCE);
  if (r->age_s > cfg->reference_timeout_s)
    return fault(c, out, Status::STALE_REFERENCE);
  if (f->position_rad < cfg->position_min_rad ||
      f->position_rad > cfg->position_max_rad ||
      r->position_rad < cfg->position_min_rad ||
      r->position_rad > cfg->position_max_rad)
    return fault(c, out, Status::POSITION_LIMIT);
  if (fabsf(f->velocity_rad_s) > cfg->velocity_limit_rad_s ||
      fabsf(r->velocity_rad_s) > cfg->velocity_limit_rad_s)
    return fault(c, out, Status::VELOCITY_LIMIT);
  const float ep = r->position_rad - f->position_rad;
  const float raw_ev = r->velocity_rad_s - f->velocity_rad_s;
  if (!std::isfinite(ep) || !std::isfinite(raw_ev))
    return fault(c, out, Status::NUMERIC_FAULT);
  if (fabsf(ep) > cfg->tracking_error_limit_rad)
    return fault(c, out, Status::TRACKING_LIMIT);
  if (!finite_history(c)) return fault(c, out, Status::NUMERIC_FAULT);
  if (!c->ready) {
    c->observer_position_rad = f->position_rad;
    c->observer_velocity_rad_s = f->velocity_rad_s;
    c->last_velocity_rad_s = f->velocity_rad_s;
    c->velocity_error_filtered_rad_s = raw_ev;
    c->ready = true;
    out->status = Status::WARMUP;
    return Status::WARMUP;
  }
  if (!update_observer(c, f, h, previous_load_nm, &out->flags))
    return fault(c, out, Status::NUMERIC_FAULT);

  /* Filter the velocity error, so the reference and measurement receive the
   * same dynamics. Optional filtering trades noise attenuation for feedback
   * phase lag; it is not an unconditional stability/performance improvement. */
  if (cfg->velocity_error_filter_tau_s == 0.0f) {
    c->velocity_error_filtered_rad_s = raw_ev;
  } else {
    const float alpha = -expm1f(-h / cfg->velocity_error_filter_tau_s);
    /* A double convex combination avoids overflowing raw_ev - old when
     * both finite float endpoints have opposite signs. */
    c->velocity_error_filtered_rad_s =
        (float)((1.0 - (double)alpha) *
                    (double)c->velocity_error_filtered_rad_s +
                (double)alpha * (double)raw_ev);
  }
  const float ev = c->velocity_error_filtered_rad_s;
  if (!std::isfinite(ev)) return fault(c, out, Status::NUMERIC_FAULT);

  const float target_comp = -cfg->eso_gain * c->observer_disturbance_nm;
  const float bounded_comp = clampf(target_comp, -cfg->compensation_limit_nm,
                                    cfg->compensation_limit_nm);
  const float comp_delta = cfg->compensation_slew_nm_s * h;
  c->compensation_nm =
      cfg->eso_gain == 0.0f
          ? 0.0f
          : clampf(bounded_comp, c->compensation_nm - comp_delta,
                   c->compensation_nm + comp_delta);
  if (target_comp != c->compensation_nm) out->flags |= COMPENSATION_LIMITED;

  const float i_unbounded = cfg->k_integral == 0.0f
                                ? 0.0f
                                : c->integral_nm + cfg->k_integral * ep * h;
  if (!std::isfinite(i_unbounded)) return fault(c, out, Status::NUMERIC_FAULT);
  const float i_used =
      clampf(i_unbounded, -cfg->integral_limit_nm, cfg->integral_limit_nm);
  if (i_unbounded != i_used) out->flags |= INTEGRAL_LIMITED;
  out->feedforward_nm = cfg->inertia_kg_m2 * r->acceleration_rad_s2 +
                        cfg->damping_nm_s_rad * r->velocity_rad_s +
                        friction(cfg, r->velocity_rad_s) + current_load_nm;
  out->feedback_nm = cfg->k_position * ep + cfg->k_velocity * ev;
  out->integral_nm = i_used;
  out->compensation_nm = c->compensation_nm;
  out->disturbance_nm = c->observer_disturbance_nm;
  out->position_error_rad = ep;
  out->velocity_error_rad_s = ev;
  const float raw =
      out->feedforward_nm + out->feedback_nm + i_used + c->compensation_nm;
  if (!std::isfinite(raw) || !std::isfinite(out->feedforward_nm) ||
      !std::isfinite(out->feedback_nm))
    return fault(c, out, Status::NUMERIC_FAULT);
  out->unconstrained_torque_nm = raw;
  const float bounded =
      clampf(raw, -cfg->torque_limit_nm, cfg->torque_limit_nm);
  const float delta = cfg->torque_slew_nm_s * h;
  const float slewed =
      clampf(bounded, c->last_torque_nm - delta, c->last_torque_nm + delta);
  /* Final hard limit wins, including abrupt online derating and fault recovery.
   */
  const float command =
      clampf(slewed, -cfg->torque_limit_nm, cfg->torque_limit_nm);
  if (bounded != raw || command != slewed) out->flags |= TORQUE_LIMITED;
  if (slewed != bounded) out->flags |= SLEW_LIMITED;

  /* Back-calculation uses the final executable command, including slew.
   * Exponential tracking weight stays in [0,1] under valid timing.
   * output.integral_nm is the term used THIS step; state holds NEXT step's
   * term. */
  if (cfg->k_integral > 0.0f) {
    const float weight = -expm1f(-cfg->antiwindup_rate_s * h);
    const float next_i = i_used + weight * (command - raw);
    if (!std::isfinite(next_i)) return fault(c, out, Status::NUMERIC_FAULT);
    c->integral_nm =
        clampf(next_i, -cfg->integral_limit_nm, cfg->integral_limit_nm);
    if (next_i != c->integral_nm) out->flags |= INTEGRAL_LIMITED;
  } else
    c->integral_nm = 0.0f;
  c->last_torque_nm = command;
  c->last_velocity_rad_s = f->velocity_rad_s;
  if (!std::isfinite(command) || !finite_history(c))
    return fault(c, out, Status::NUMERIC_FAULT);
  out->torque_nm = command;
  out->status = Status::OK;
  return Status::OK;
}

inline const char *yaw_status_string(YawStatus status) {
  switch (status) {
    case Status::OK:
      return "ok";
    case Status::WARMUP:
      return "warmup";
    case Status::BAD_ARGUMENT:
      return "bad_argument";
    case Status::BAD_CONFIG:
      return "bad_config";
    case Status::BAD_TIMING:
      return "bad_timing";
    case Status::BAD_FEEDBACK:
      return "bad_feedback";
    case Status::STALE_FEEDBACK:
      return "stale_feedback";
    case Status::BAD_REFERENCE:
      return "bad_reference";
    case Status::STALE_REFERENCE:
      return "stale_reference";
    case Status::POSITION_LIMIT:
      return "position_limit";
    case Status::VELOCITY_LIMIT:
      return "velocity_limit";
    case Status::TRACKING_LIMIT:
      return "tracking_limit";
    case Status::NUMERIC_FAULT:
      return "numeric_fault";
    default:
      return "unknown";
  }
}

inline double sum_roundoff(double a, double b, double sum) {
  /* TwoSum residual: even double can lose a tiny positive float margin next
   * to a large endpoint. Retain its sign when sum lands exactly on a float. */
  const double b_rounded = sum - a;
  return (a - (sum - b_rounded)) + (b - b_rounded);
}

inline bool gimbal_joint_reference_bounds(const GimbalConfig *c, float *low,
                                          float *high) {
  if (low == NULL || high == NULL || low == high || c == NULL ||
      !c->pitch_enabled || !std::isfinite(c->joint_min_rad) ||
      !std::isfinite(c->joint_max_rad) || !std::isfinite(c->joint_margin_rad) ||
      c->joint_margin_rad < 0.0f || c->joint_min_rad >= c->joint_max_rad) {
    if (low != NULL) *low = 0.0f;
    if (high != NULL) *high = 0.0f;
    return false;
  }
  const double exact_low =
      (double)c->joint_min_rad + (double)c->joint_margin_rad;
  const double exact_high =
      (double)c->joint_max_rad - (double)c->joint_margin_rad;
  if (exact_low >= exact_high) {
    *low = *high = 0.0f;
    return false;
  }
  /* Round INTO the mathematical inset. A nearest float may otherwise fall
   * outside the requested margin; comparisons and host clamps need the same
   * representable endpoints. A single nextafter is sufficient from nearest. */
  float lower = (float)exact_low;
  float upper = (float)exact_high;
  const double low_roundoff = sum_roundoff(
      (double)c->joint_min_rad, (double)c->joint_margin_rad, exact_low);
  const double high_roundoff = sum_roundoff(
      (double)c->joint_max_rad, -(double)c->joint_margin_rad, exact_high);
  if ((double)lower < exact_low ||
      ((double)lower == exact_low && low_roundoff > 0.0))
    lower = nextafterf(lower, INFINITY);
  if ((double)upper > exact_high ||
      ((double)upper == exact_high && high_roundoff < 0.0))
    upper = nextafterf(upper, -INFINITY);
  if (lower >= upper) {
    *low = *high = 0.0f;
    return false;
  }
  *low = lower;
  *high = upper;
  return true;
}

inline bool gimbal_config_valid(const GimbalConfig *c) {
  if (c == NULL || !yaw_config_valid(&c->control)) return false;
  if (!std::isfinite(c->gravity_cos_nm) || !std::isfinite(c->gravity_sin_nm) ||
      !std::isfinite(c->joint_min_rad) || !std::isfinite(c->joint_max_rad) ||
      !std::isfinite(c->joint_margin_rad))
    return false;
  if (!c->pitch_enabled)
    return c->gravity_cos_nm == 0.0f && c->gravity_sin_nm == 0.0f;
  float low, high;
  return gimbal_joint_reference_bounds(c, &low, &high) &&
         std::isfinite(hypotf(c->gravity_cos_nm, c->gravity_sin_nm));
}

inline bool gimbal_controller_init(GimbalController *c,
                                   const GimbalConfig *config) {
  if (c == NULL) return false;
  if (!gimbal_config_valid(config)) {
    std::memset(c, 0, sizeof(*c));
    c->core.fault = Status::BAD_CONFIG;
    return false;
  }
  const GimbalConfig copy = *config;
  std::memset(c, 0, sizeof(*c));
  c->config = copy;
  c->initialized = yaw_controller_init(&c->core, &copy.control);
  return c->initialized;
}

inline void gimbal_controller_reset(GimbalController *c) {
  if (c == NULL) return;
  yaw_controller_reset(&c->core);
  c->last_gravity_nm = 0.0f;
}

inline bool gimbal_controller_set_torque_limit(GimbalController *c,
                                               float limit_nm) {
  if (c == NULL || !c->initialized ||
      !yaw_controller_set_torque_limit(&c->core, limit_nm))
    return false;
  c->config.control.torque_limit_nm = limit_nm;
  return true;
}

inline YawStatus reject(GimbalController *c, GimbalOutput *out,
                        YawStatus reason) {
  if (out != NULL) std::memset(out, 0, sizeof(*out));
  if (c != NULL) c->last_gravity_nm = 0.0f;
  return yaw_controller_latch_fault(c == NULL ? NULL : &c->core, reason,
                                    out == NULL ? NULL : &out->control);
}

inline YawStatus step(GimbalController *c, const YawFeedback *f,
                      const YawReference *r, const GimbalPose *p, float h,
                      bool external_gravity, float holding_torque_nm,
                      GimbalOutput *out) {
  if (out != NULL) std::memset(out, 0, sizeof(*out));
  if (c == NULL || f == NULL || r == NULL || out == NULL)
    return reject(c, out, Status::BAD_ARGUMENT);
  if (!c->initialized) return reject(c, out, Status::BAD_CONFIG);
  if (c->core.fault != Status::OK) return reject(c, out, c->core.fault);
  if (external_gravity &&
      (!c->config.pitch_enabled || c->config.gravity_cos_nm != 0.0f ||
       c->config.gravity_sin_nm != 0.0f))
    return reject(c, out, Status::BAD_CONFIG);
  if (!c->config.pitch_enabled)
    return yaw_controller_step(&c->core, f, r, h, &out->control);
  if (p == NULL || !p->valid || !std::isfinite(p->joint_position_rad) ||
      !std::isfinite(p->joint_velocity_rad_s) ||
      !std::isfinite(p->gravity_angle_rad) || !std::isfinite(p->age_s) ||
      p->age_s < 0.0f)
    return reject(c, out, Status::BAD_FEEDBACK);
  if (p->age_s > c->core.config.feedback_timeout_s)
    return reject(c, out, Status::STALE_FEEDBACK);
  /* Let the core diagnose invalid primary samples before using them in the
   * frame transform. Do not turn NaN input into an apparent joint-limit hit. */
  if (!f->valid || !std::isfinite(f->position_rad) ||
      !std::isfinite(f->velocity_rad_s) || !std::isfinite(f->age_s) ||
      f->age_s < 0.0f ||
      (f->applied_torque_valid && !std::isfinite(f->applied_torque_nm)))
    return reject(c, out, Status::BAD_FEEDBACK);
  if (!r->valid || !std::isfinite(r->position_rad) ||
      !std::isfinite(r->velocity_rad_s) ||
      !std::isfinite(r->acceleration_rad_s2) || !std::isfinite(r->age_s) ||
      r->age_s < 0.0f)
    return reject(c, out, Status::BAD_REFERENCE);
  const GimbalConfig *cfg = &c->config;
  const double joint_reference = (double)p->joint_position_rad +
                                 (double)r->position_rad -
                                 (double)f->position_rad;
  const double joint_ref_velocity = (double)p->joint_velocity_rad_s +
                                    (double)r->velocity_rad_s -
                                    (double)f->velocity_rad_s;
  float low, high;
  if (!gimbal_joint_reference_bounds(cfg, &low, &high))
    return reject(c, out, Status::BAD_CONFIG);
  if (p->joint_position_rad < cfg->joint_min_rad ||
      p->joint_position_rad > cfg->joint_max_rad || joint_reference < low ||
      joint_reference > high ||
      (joint_reference <= low && joint_ref_velocity < 0.0) ||
      (joint_reference >= high && joint_ref_velocity > 0.0))
    return reject(c, out, Status::POSITION_LIMIT);
  const float gravity =
      external_gravity ? holding_torque_nm
                       : cfg->gravity_cos_nm * cosf(p->gravity_angle_rad) +
                             cfg->gravity_sin_nm * sinf(p->gravity_angle_rad);
  if (!std::isfinite(gravity) || !std::isfinite(c->last_gravity_nm))
    return reject(c, out, Status::NUMERIC_FAULT);
  const YawStatus status = yaw_controller_step_with_load(
      &c->core, f, r, h, gravity, c->last_gravity_nm, &out->control);
  if (status == Status::OK || status == Status::WARMUP) {
    c->last_gravity_nm = gravity;
    out->joint_reference_rad = (float)joint_reference;
    if (status == Status::OK) out->gravity_feedforward_nm = gravity;
  } else
    c->last_gravity_nm = 0.0f;
  return status;
}

inline YawStatus gimbal_controller_step(GimbalController *c,
                                        const YawFeedback *f,
                                        const YawReference *r,
                                        const GimbalPose *p, float h,
                                        GimbalOutput *out) {
  return step(c, f, r, p, h, false, 0.0f, out);
}

inline YawStatus gimbal_controller_step_with_gravity(
    GimbalController *c, const YawFeedback *f, const YawReference *r,
    const GimbalPose *p, float h, float holding_torque_nm, GimbalOutput *out) {
  return step(c, f, r, p, h, true, holding_torque_nm, out);
}

}  // namespace pldx_lqr_eso_detail

// Stateful single-axis controller. All angles are continuous output-shaft
// radians. The caller supplies coherent samples, real dt and source ages.
// Initialization/reset never enables a motor; the first valid call is WARMUP.
class LqrEso final {
 public:
  using Param = pldx_lqr_eso_detail::YawConfig;
  using Reference = pldx_lqr_eso_detail::YawReference;
  using Feedback = pldx_lqr_eso_detail::YawFeedback;
  using Output = pldx_lqr_eso_detail::YawOutput;
  using State = pldx_lqr_eso_detail::YawController;
  using Status = pldx_lqr_eso_detail::Status;
  using Flag = pldx_lqr_eso_detail::Flag;

  LqrEso() { state_.fault = Status::BAD_CONFIG; }
  explicit LqrEso(const Param &param) { Configure(param); }

  [[nodiscard]] static bool Validate(const Param &param) {
    return pldx_lqr_eso_detail::yaw_config_valid(&param);
  }
  // Explicit reconfiguration resets the complete history, including faults.
  bool Configure(const Param &param) {
    return pldx_lqr_eso_detail::yaw_controller_init(&state_, &param);
  }
  void Reset() { pldx_lqr_eso_detail::yaw_controller_reset(&state_); }
  [[nodiscard]] bool SetTorqueLimit(float limit_nm) {
    return pldx_lqr_eso_detail::yaw_controller_set_torque_limit(&state_,
                                                                limit_nm);
  }
  [[nodiscard]] Output Calculate(const Reference &reference,
                                 const Feedback &feedback, float dt_s) {
    return CalculateWithLoad(reference, feedback, dt_s, 0.0f, 0.0f);
  }
  // Passive load: J*a = motor_torque - drag - load + residual.
  // previous_load_nm belongs to the PREVIOUS interval; no extra output-side
  // sum.
  [[nodiscard]] Output CalculateWithLoad(const Reference &reference,
                                         const Feedback &feedback, float dt_s,
                                         float current_load_nm,
                                         float previous_load_nm) {
    Output out{};
    pldx_lqr_eso_detail::yaw_controller_step_with_load(
        &state_, &feedback, &reference, dt_s, current_load_nm, previous_load_nm,
        &out);
    return out;
  }
  [[nodiscard]] Output LatchFault(Status reason) {
    Output out{};
    pldx_lqr_eso_detail::yaw_controller_latch_fault(&state_, reason, &out);
    return out;
  }
  [[nodiscard]] const State &GetState() const { return state_; }
  [[nodiscard]] const Param &GetParam() const { return state_.config; }
  [[nodiscard]] static const char *StatusString(Status status) {
    return pldx_lqr_eso_detail::yaw_status_string(status);
  }

 private:
  State state_{};
};

// Same core with optional planar Pitch geometry and gravity. World angle,
// encoder-relative joint angle and gravity inclination are distinct inputs.
// All methods, including read-only diagnostics, require caller serialization.
class PitchLqrEso final {
 public:
  using Param = pldx_lqr_eso_detail::GimbalConfig;
  using Reference = LqrEso::Reference;
  using Feedback = LqrEso::Feedback;
  using Pose = pldx_lqr_eso_detail::GimbalPose;
  using Output = pldx_lqr_eso_detail::GimbalOutput;
  using State = pldx_lqr_eso_detail::GimbalController;
  using Status = LqrEso::Status;

  PitchLqrEso() { state_.core.fault = Status::BAD_CONFIG; }
  explicit PitchLqrEso(const Param &param) { Configure(param); }

  [[nodiscard]] static bool Validate(const Param &param) {
    return pldx_lqr_eso_detail::gimbal_config_valid(&param);
  }
  // References must use these exact inward-rounded bounds.
  [[nodiscard]] static bool ReferenceBounds(const Param &param, float &low_rad,
                                            float &high_rad) {
    return pldx_lqr_eso_detail::gimbal_joint_reference_bounds(&param, &low_rad,
                                                              &high_rad);
  }
  bool Configure(const Param &param) {
    return pldx_lqr_eso_detail::gimbal_controller_init(&state_, &param);
  }
  void Reset() { pldx_lqr_eso_detail::gimbal_controller_reset(&state_); }
  [[nodiscard]] bool SetTorqueLimit(float limit_nm) {
    return pldx_lqr_eso_detail::gimbal_controller_set_torque_limit(&state_,
                                                                   limit_nm);
  }
  [[nodiscard]] Output Calculate(const Reference &reference,
                                 const Feedback &feedback, const Pose &pose,
                                 float dt_s) {
    Output out{};
    pldx_lqr_eso_detail::gimbal_controller_step(&state_, &feedback, &reference,
                                                &pose, dt_s, &out);
    return out;
  }
  // Valid with pitch_enabled=false, matching the upstream non-Pitch adapter.
  [[nodiscard]] Output Calculate(const Reference &reference,
                                 const Feedback &feedback, float dt_s) {
    Output out{};
    pldx_lqr_eso_detail::gimbal_controller_step(&state_, &feedback, &reference,
                                                nullptr, dt_s, &out);
    return out;
  }
  // Requires pitch_enabled and zero built-in gravity coefficients. The adapter
  // owns the previous gravity history; provide the current signed hold torque.
  [[nodiscard]] Output CalculateWithGravity(const Reference &reference,
                                            const Feedback &feedback,
                                            const Pose &pose, float dt_s,
                                            float holding_torque_nm) {
    Output out{};
    pldx_lqr_eso_detail::gimbal_controller_step_with_gravity(
        &state_, &feedback, &reference, &pose, dt_s, holding_torque_nm, &out);
    return out;
  }
  [[nodiscard]] const State &GetState() const { return state_; }
  [[nodiscard]] const Param &GetParam() const { return state_.config; }

 private:
  State state_{};
};

static_assert(std::is_aggregate_v<LqrEso::Param> &&
              std::is_trivially_copyable_v<LqrEso::State> &&
              std::is_standard_layout_v<LqrEso::Param>);
static_assert(std::is_aggregate_v<PitchLqrEso::Param> &&
              std::is_trivially_copyable_v<PitchLqrEso::State> &&
              std::is_standard_layout_v<PitchLqrEso::Param>);
