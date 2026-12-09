#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "prbs_isid.h"

// Host lifecycle and physical limits around the unmodified upstream C pipeline.
// Public angles are rad; conversion to degrees occurs only at its API boundary.
enum class IdentifyAxis : uint8_t { YAW_ONLY, PITCH_ONLY, BOTH };
enum class IdentifyState : uint8_t {
  IDLE,
  ARMING,
  YAW_EXCITE,
  YAW_SETTLE,
  PITCH_EXCITE,
  PITCH_SETTLE,
  DONE,
  ABORTED
};
enum class IdentifyAbort : uint8_t {
  NONE,
  MOTOR_OFFLINE,
  OMEGA_LIMIT,
  PITCH_ANGLE_LIMIT,
  AXIS_TIMEOUT,
  EXTERNAL_EVENT,
  INVALID_CONFIG,
  INVALID_TIMESTEP,
  INVALID_FEEDBACK,
  YAW_ANGLE_LIMIT,
  UPSTREAM_STOPPED
};

class SystemIdentify final {
 public:
  struct Config {
    float arming_delay_s{3.0f};
    float settle_time_s{1.0f};
    float axis_timeout_s{30.0f};
    float pit_angle_margin_rad{0.1f};
    float window_s{0.04f};
    float max_step_s{0.01f};
    uint16_t prbs_cycles{2};
    uint16_t ramp_clocks{10};
    uint16_t arm_hold_cycles{200};
    float arm_rate_max_rad_s{0.5f};
    float prbs_amp_min_nm{0.1f};
    float prbs_amp_yaw_nm{0.5f};
    float prbs_amp_pit_nm{0.2f};
    float loop_reaction_reserve_nm{0.6f};
    float omega_abort_yaw{8.0f};
    float omega_abort_pit{4.0f};
    float j_min_kg_m2{0.005f};
    float j_max_kg_m2{0.08f};
    float b_min_nm_s_rad{0.05f};
    float b_max_nm_s_rad{2.0f};
    float coherence_min{0.5f};
    float sat_frac_max{0.05f};
    uint32_t min_fit_windows{100};
    float vaf_min_percent{80.0f};
    float sign_eps_rad_s{0.02f};
  };
  static_assert(std::is_aggregate_v<Config>);
  static_assert(std::is_trivially_copyable_v<Config>);

  struct Limits {
    float yaw_torque_nm{};
    float pit_torque_nm{};
    float yaw_min_rad{};
    float yaw_max_rad{};
    float pit_min_rad{};
    float pit_max_rad{};
  };

  struct Sensors {
    float yaw_omega_rad_s{};  // Unfiltered IMU Z, in the control frame.
    float pit_omega_rad_s{};  // Unfiltered IMU Y, in the control frame.
    float yaw_angle_rad{};    // Independent encoder joint angles.
    float pit_angle_rad{};
    float yaw_world_rad{};
    float pit_world_rad{};  // Gravity inclination; distinct from joint angle.
    float roll_rad{};
    bool yaw_motor_online{};
    bool pit_motor_online{};
    bool yaw_motor_ready{};
    bool pit_motor_ready{};
    bool feedback_valid{};
    bool rc_online{};
  };

  struct AxisResult {
    PrbsIsidConfig config{};  // Includes the mapped bands at this axis's start.
    float j{}, b{}, bias_nm{}, coulomb_reference_nm{};
    float j_candidate{}, b_candidate{}, bias_candidate_nm{};
    float vaf_percent{}, vaf_c4_percent{}, frf_match_error_pct{};
    float coherence_mean{}, gyro_scale{}, gyro_corr{};
    float prbs_amplitude_nm{}, prbs_mean_nm{}, prbs_rms_nm{};
    float nonparam_j{}, nonparam_b{};
    std::array<float, NONPARAM_NUM_FREQS> frequency_hz{}, frf_real{},
        frf_imag{}, frf_magnitude{}, frf_phase_deg{}, coherence{};
    std::array<float, NONPARAM_MAX_LAG> impulse_response{};
    uint32_t fit_windows{};
    uint16_t all_windows{}, saturated_windows{};
    uint8_t saturation_percent{}, fail_reason{}, peak_lag{}, segments{};
    bool attempted{}, completed{}, valid{};
  };

  struct Report {
    uint32_t run_id{};
    IdentifyAxis axes{};
    IdentifyState state{};
    IdentifyAbort abort_reason{};
    float elapsed_s{}, yaw_reference_rad{}, pit_reference_rad{};
    float yaw_encoder_rad{}, pit_encoder_rad{}, roll_rad{};
    Config config{};
    Limits limits{};
    AxisResult yaw{}, pitch{};
  };

  enum class ActiveAxis : uint8_t { NONE, YAW, PITCH };

  explicit SystemIdentify(const Config& config) : config_(config) {}

  // A rejected start preserves the previous report. Validate in resident
  // storage: a PrbsIsid temporary alone would use 2536 bytes of the task stack.
  bool Begin(const Limits& limits, IdentifyAxis axes, const Sensors& sensors) {
    if (IsActive() || !ValidHostConfig(limits, axes) ||
        SensorFault(sensors, limits) != IdentifyAbort::NONE)
      return false;
    const auto yaw_cfg = MakeConfig(true, sensors, limits);
    const auto pit_cfg = MakeConfig(false, sensors, limits);
    if ((axes != IdentifyAxis::PITCH_ONLY &&
         !prbs_isid_init(&yaw_, &yaw_cfg)) ||
        (axes != IdentifyAxis::YAW_ONLY && !prbs_isid_init(&pit_, &pit_cfg)))
      return false;
    limits_ = limits;
    axes_ = axes;
    ++run_id_;
    state_ = IdentifyState::ARMING;
    abort_reason_ = IdentifyAbort::NONE;
    state_time_s_ = elapsed_s_ = 0.0f;
    yaw_result_ = {};
    pit_result_ = {};
    if (axes != IdentifyAxis::PITCH_ONLY) CopyAxis(yaw_, yaw_result_);
    if (axes != IdentifyAxis::YAW_ONLY) CopyAxis(pit_, pit_result_);
    command_nm_ = 0.0f;
    command_submitted_ = false;
    yaw_reference_rad_ = sensors.yaw_world_rad;
    pit_reference_rad_ = sensors.pit_world_rad;
    yaw_encoder_rad_ = sensors.yaw_angle_rad;
    pit_encoder_rad_ = sensors.pit_angle_rad;
    roll_rad_ = sensors.roll_rad;
    return true;
  }

  void Abort(IdentifyAbort reason) {
    if (!IsActive()) return;
    const auto axis = GetActiveAxis();
    if (axis != ActiveAxis::NONE) LatchResult(axis == ActiveAxis::YAW);
    prbs_isid_set_enable(&yaw_, 0U);
    prbs_isid_set_enable(&pit_, 0U);
    abort_reason_ = reason;
    state_ = IdentifyState::ABORTED;
    command_submitted_ = false;
  }

  [[nodiscard]] bool IsActive() const {
    return state_ != IdentifyState::IDLE && state_ != IdentifyState::DONE &&
           state_ != IdentifyState::ABORTED;
  }
  [[nodiscard]] IdentifyState State() const { return state_; }
  [[nodiscard]] IdentifyAbort AbortReason() const { return abort_reason_; }
  [[nodiscard]] const Config& GetConfig() const { return config_; }
  [[nodiscard]] const AxisResult& YawResult() const { return yaw_result_; }
  [[nodiscard]] const AxisResult& PitResult() const { return pit_result_; }
  [[nodiscard]] const PrbsIsid& YawDiagnostics() const { return yaw_; }
  [[nodiscard]] const PrbsIsid& PitDiagnostics() const { return pit_; }

  [[nodiscard]] ActiveAxis GetActiveAxis() const {
    if (state_ == IdentifyState::YAW_EXCITE ||
        state_ == IdentifyState::YAW_SETTLE)
      return ActiveAxis::YAW;
    if (state_ == IdentifyState::PITCH_EXCITE ||
        state_ == IdentifyState::PITCH_SETTLE)
      return ActiveAxis::PITCH;
    return ActiveAxis::NONE;
  }

  void CopyReport(Report& out) const {
    out.run_id = run_id_;
    out.axes = axes_;
    out.state = state_;
    out.abort_reason = abort_reason_;
    out.elapsed_s = elapsed_s_;
    out.yaw_reference_rad = yaw_reference_rad_;
    out.pit_reference_rad = pit_reference_rad_;
    out.yaw_encoder_rad = yaw_encoder_rad_;
    out.pit_encoder_rad = pit_encoder_rad_;
    out.roll_rad = roll_rad_;
    out.config = config_;
    out.limits = limits_;
    out.yaw = yaw_result_;
    out.pitch = pit_result_;
    if (state_ == IdentifyState::YAW_EXCITE) CopyAxis(yaw_, out.yaw);
    if (state_ == IdentifyState::PITCH_EXCITE) CopyAxis(pit_, out.pitch);
  }

  // Consume the preceding control interval before preparing the next command.
  // This is a submitted command in N.m, not a CAN acknowledgement or torque
  // sensor.
  void Update(const Sensors& sensors, float dt_s) {
    if (!IsActive()) return;
    if (!std::isfinite(dt_s) || dt_s <= 0.0f || dt_s > config_.max_step_s) {
      Abort(IdentifyAbort::INVALID_TIMESTEP);
      return;
    }
    state_time_s_ += dt_s;
    elapsed_s_ += dt_s;
    const auto fault = SensorFault(sensors, limits_);
    if (fault != IdentifyAbort::NONE) {
      Abort(fault);
      return;
    }
    if (state_time_s_ > config_.axis_timeout_s) {
      Abort(IdentifyAbort::AXIS_TIMEOUT);
      return;
    }
    if (state_ == IdentifyState::ARMING) {
      if (sensors.yaw_motor_ready && sensors.pit_motor_ready &&
          state_time_s_ >= config_.arming_delay_s)
        EnterAxis(axes_ != IdentifyAxis::PITCH_ONLY, sensors);
      return;
    }
    if (!sensors.yaw_motor_ready || !sensors.pit_motor_ready) {
      Abort(IdentifyAbort::MOTOR_OFFLINE);
      return;
    }
    const bool yaw_axis = GetActiveAxis() == ActiveAxis::YAW;
    if (state_ == IdentifyState::YAW_SETTLE ||
        state_ == IdentifyState::PITCH_SETTLE) {
      if (state_time_s_ < config_.settle_time_s) return;
      if (yaw_axis && axes_ == IdentifyAxis::BOTH)
        EnterAxis(false, sensors);
      else
        state_ = IdentifyState::DONE;
      return;
    }
    if (!command_submitted_) return;
    PrbsIsid& id = yaw_axis ? yaw_ : pit_;
    prbs_isid_update(
        &id, command_nm_,
        yaw_axis ? sensors.yaw_omega_rad_s : sensors.pit_omega_rad_s,
        ToDegrees(yaw_axis ? sensors.yaw_angle_rad : sensors.pit_angle_rad),
        dt_s);
    command_submitted_ = false;
    if (id.state != PRBS_ISID_STATE_WAIT) return;
    if (id.run_count == 0U) {
      Abort(IdentifyAbort::UPSTREAM_STOPPED);
      return;
    }
    LatchResult(yaw_axis);
    state_ = yaw_axis ? IdentifyState::YAW_SETTLE : IdentifyState::PITCH_SETTLE;
    state_time_s_ = 0.0f;
  }

  float Apply(float nominal_nm, float known_nm, const Sensors& sensors) {
    if (!std::isfinite(nominal_nm) || !std::isfinite(known_nm)) {
      Abort(IdentifyAbort::INVALID_FEEDBACK);
      return 0.0f;
    }
    if (state_ != IdentifyState::YAW_EXCITE &&
        state_ != IdentifyState::PITCH_EXCITE)
      return nominal_nm;
    const bool yaw_axis = GetActiveAxis() == ActiveAxis::YAW;
    auto& id = yaw_axis ? yaw_ : pit_;
    const float output = prbs_isid_apply(
        &id, nominal_nm,
        ToDegrees(yaw_axis ? sensors.yaw_angle_rad : sensors.pit_world_rad),
        known_nm);
    if (id.state == PRBS_ISID_STATE_WAIT && id.run_count == 0U)
      Abort(IdentifyAbort::UPSTREAM_STOPPED);
    return IsActive() ? output : 0.0f;
  }

  void RecordCommand(float torque_nm, bool submitted) {
    command_nm_ = torque_nm;
    command_submitted_ = submitted && std::isfinite(torque_nm);
  }

 private:
  static constexpr float RAD_TO_DEG = 57.29577951308232f;
  static constexpr uint16_t PRBS_HALF_CLOCKS = 127U;

  IdentifyState state_ = IdentifyState::IDLE;
  IdentifyAbort abort_reason_ = IdentifyAbort::NONE;
  IdentifyAxis axes_ = IdentifyAxis::BOTH;
  uint32_t run_id_ = 0;
  float state_time_s_ = 0.0f;
  float elapsed_s_ = 0.0f;
  float yaw_reference_rad_ = 0.0f;
  float pit_reference_rad_ = 0.0f;
  float yaw_encoder_rad_ = 0.0f;
  float pit_encoder_rad_ = 0.0f;
  float roll_rad_ = 0.0f;
  AxisResult yaw_result_{};
  AxisResult pit_result_{};
  float command_nm_ = 0.0f;
  bool command_submitted_ = false;

  const Config config_;
  Limits limits_{};
  PrbsIsid yaw_{};
  PrbsIsid pit_{};

  static float ToDegrees(float radians) { return radians * RAD_TO_DEG; }

  IdentifyAbort SensorFault(const Sensors& sensors,
                            const Limits& limits) const {
    if (!sensors.rc_online) return IdentifyAbort::EXTERNAL_EVENT;
    if (!sensors.yaw_motor_online || !sensors.pit_motor_online)
      return IdentifyAbort::MOTOR_OFFLINE;
    if (!sensors.feedback_valid || !std::isfinite(sensors.yaw_omega_rad_s) ||
        !std::isfinite(sensors.pit_omega_rad_s) ||
        !std::isfinite(sensors.yaw_angle_rad) ||
        !std::isfinite(sensors.pit_angle_rad) ||
        !std::isfinite(sensors.yaw_world_rad) ||
        !std::isfinite(sensors.pit_world_rad) ||
        !std::isfinite(sensors.roll_rad))
      return IdentifyAbort::INVALID_FEEDBACK;
    if (sensors.pit_angle_rad <
            limits.pit_min_rad + config_.pit_angle_margin_rad ||
        sensors.pit_angle_rad >
            limits.pit_max_rad - config_.pit_angle_margin_rad)
      return IdentifyAbort::PITCH_ANGLE_LIMIT;
    if (sensors.yaw_angle_rad < limits.yaw_min_rad ||
        sensors.yaw_angle_rad > limits.yaw_max_rad)
      return IdentifyAbort::YAW_ANGLE_LIMIT;
    if (std::fabs(sensors.yaw_omega_rad_s) > config_.omega_abort_yaw ||
        std::fabs(sensors.pit_omega_rad_s) > config_.omega_abort_pit)
      return IdentifyAbort::OMEGA_LIMIT;
    return IdentifyAbort::NONE;
  }

  PrbsIsidConfig MakeConfig(bool yaw_axis, const Sensors& sensors,
                            const Limits& limits) const {
    auto cfg = yaw_axis ? prbs_isid_default_yaw_config()
                        : prbs_isid_default_pitch_config();
    cfg.window_s = config_.window_s;
    cfg.max_step_s = config_.max_step_s;
    cfg.prbs_cycles = config_.prbs_cycles;
    cfg.ramp_clocks = config_.ramp_clocks;
    cfg.arm_hold_cycles = config_.arm_hold_cycles;
    cfg.arm_rate_max_rad_s = config_.arm_rate_max_rad_s;
    cfg.torque_limit_nm =
        yaw_axis ? limits.yaw_torque_nm : limits.pit_torque_nm;
    cfg.prbs_amp_min_nm = config_.prbs_amp_min_nm;
    cfg.prbs_amp_max_nm =
        yaw_axis ? config_.prbs_amp_yaw_nm : config_.prbs_amp_pit_nm;
    cfg.loop_reaction_reserve_nm = config_.loop_reaction_reserve_nm;
    cfg.abort_rate_max_rad_s =
        yaw_axis ? config_.omega_abort_yaw : config_.omega_abort_pit;
    // Fixed base: inclination = joint angle + the captured zero offset.
    const float gravity_zero = sensors.pit_world_rad - sensors.pit_angle_rad;
    cfg.start_min_deg = cfg.abort_min_deg = ToDegrees(
        gravity_zero + limits.pit_min_rad + config_.pit_angle_margin_rad);
    cfg.start_max_deg = cfg.abort_max_deg = ToDegrees(
        gravity_zero + limits.pit_max_rad - config_.pit_angle_margin_rad);
    cfg.yaw_travel_max_deg =
        ToDegrees(std::min(sensors.yaw_angle_rad - limits.yaw_min_rad,
                           limits.yaw_max_rad - sensors.yaw_angle_rad));
    cfg.j_min_kg_m2 = config_.j_min_kg_m2;
    cfg.j_max_kg_m2 = config_.j_max_kg_m2;
    cfg.b_min_nm_s_rad = config_.b_min_nm_s_rad;
    cfg.b_max_nm_s_rad = config_.b_max_nm_s_rad;
    cfg.coherence_min = config_.coherence_min;
    cfg.sat_frac_max = config_.sat_frac_max;
    cfg.min_fit_windows = config_.min_fit_windows;
    cfg.vaf_min_percent = config_.vaf_min_percent;
    cfg.sign_eps_rad_s = config_.sign_eps_rad_s;
    return cfg;
  }

  bool ValidHostConfig(const Limits& limits, IdentifyAxis axes) const {
    return (axes == IdentifyAxis::YAW_ONLY ||
            axes == IdentifyAxis::PITCH_ONLY || axes == IdentifyAxis::BOTH) &&
           std::isfinite(config_.arming_delay_s) &&
           config_.arming_delay_s >= 0.0f &&
           std::isfinite(config_.settle_time_s) &&
           config_.settle_time_s >= 0.0f &&
           std::isfinite(config_.axis_timeout_s) &&
           config_.axis_timeout_s >
               config_.arming_delay_s + 2.0f * PRBS_HALF_CLOCKS *
                                            config_.prbs_cycles *
                                            config_.window_s &&
           std::isfinite(config_.pit_angle_margin_rad) &&
           config_.pit_angle_margin_rad >= 0.0f &&
           std::isfinite(limits.yaw_torque_nm) && limits.yaw_torque_nm > 0.0f &&
           std::isfinite(limits.pit_torque_nm) && limits.pit_torque_nm > 0.0f &&
           std::isfinite(limits.yaw_min_rad) &&
           std::isfinite(limits.yaw_max_rad) &&
           limits.yaw_min_rad < limits.yaw_max_rad &&
           std::isfinite(limits.pit_min_rad) &&
           std::isfinite(limits.pit_max_rad) &&
           limits.pit_max_rad - limits.pit_min_rad >
               2.0f * config_.pit_angle_margin_rad;
  }

  void EnterAxis(bool yaw_axis, const Sensors& sensors) {
    const auto cfg = MakeConfig(yaw_axis, sensors, limits_);
    if (!prbs_isid_init(yaw_axis ? &yaw_ : &pit_, &cfg)) {
      Abort(IdentifyAbort::INVALID_CONFIG);
      return;
    }
    (yaw_axis ? yaw_result_ : pit_result_).attempted = true;
    state_ = yaw_axis ? IdentifyState::YAW_EXCITE : IdentifyState::PITCH_EXCITE;
    state_time_s_ = 0.0f;
    command_submitted_ = false;
  }

  static void CopyAxis(const PrbsIsid& id, AxisResult& out) {
    out.config = id.config;
    out.j = id.j_kg_m2;
    out.b = id.b_nm_s_rad;
    out.bias_nm = id.bias_nm;
    out.j_candidate = id.j_live;
    out.b_candidate = id.b_live;
    out.bias_candidate_nm = id.bias_live;
    out.coulomb_reference_nm = id.coulomb_nm;
    out.vaf_percent = id.vaf_percent;
    out.vaf_c4_percent = id.vaf_c4_percent;
    out.frf_match_error_pct = id.frf_match_err_pct;
    out.coherence_mean = id.nonparam_coherence_mean;
    out.gyro_scale = id.gyro_scale;
    out.gyro_corr = id.gyro_corr;
    out.prbs_amplitude_nm = id.prbs_amp_nm;
    out.prbs_mean_nm = prbs_excitation_mean_nm(&id.stage1_prbs);
    out.prbs_rms_nm = prbs_excitation_rms_nm(&id.stage1_prbs);
    out.nonparam_j = id.nonparam_j_est;
    out.nonparam_b = id.nonparam_b_est;
    out.fit_windows = id.stage3_param.count;
    out.all_windows = id.all_windows;
    out.saturated_windows = id.sat_windows;
    out.saturation_percent = id.sat_pct;
    out.fail_reason = id.fail_reason;
    out.peak_lag = id.nonparam_peak_lag;
    out.segments = id.stage2_nonparam.segments_completed;
    out.completed = id.run_count != 0U;
    out.valid = id.valid != 0U;
    for (size_t i = 0; i < NONPARAM_NUM_FREQS; ++i) {
      out.frequency_hz[i] = id.stage2_nonparam.freq_hz[i];
      out.frf_real[i] = id.stage2_nonparam.frf_re[i];
      out.frf_imag[i] = id.stage2_nonparam.frf_im[i];
      out.frf_magnitude[i] = id.stage2_nonparam.frf_mag[i];
      out.frf_phase_deg[i] = id.stage2_nonparam.frf_phase_deg[i];
      out.coherence[i] = id.stage2_nonparam.coherence[i];
    }
    for (size_t i = 0; i < NONPARAM_MAX_LAG; ++i)
      out.impulse_response[i] = id.stage2_nonparam.impulse_ir[i];
  }

  void LatchResult(bool yaw_axis) {
    CopyAxis(yaw_axis ? yaw_ : pit_, yaw_axis ? yaw_result_ : pit_result_);
  }
};
