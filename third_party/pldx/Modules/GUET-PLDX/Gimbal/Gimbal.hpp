#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Dual-Yaw gimbal controller with IMU feedback
depends:
- id: GUET-PLDX/CMD
  ref: 7f52461fd181e9d101a587afe5b3a7da36ba5a1e
- id: GUET-PLDX/Motor
- id: xrobot-org/BMI088
  ref: 80381c13414707f7633d8a0408329fbdb8462d1f
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <type_traits>

#include "CMD.hpp"
#include "LqrEso.hpp"
#include "Motor.hpp"
#include "SystemIdentify.hpp"
#include "YawSmc.hpp"
#include "event.hpp"
#include "latest_snapshot.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "print.hpp"
#include "ramfs.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

enum class GimbalEvent : uint8_t {
  SET_MODE_RELAX,
  SET_MODE_COMMON,
  SET_MODE_AUTOPATROL,
  SET_VISION_IDLE,
  SET_VISION_AUTO_AIM,
  SET_VISION_SMALL_BUFF,
  SET_VISION_BIG_BUFF,
  SET_MODE_IDENTIFY
};
static_assert(static_cast<uint8_t>(GimbalEvent::SET_MODE_RELAX) == 0U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_MODE_COMMON) == 1U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_MODE_AUTOPATROL) == 2U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_VISION_IDLE) == 3U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_VISION_AUTO_AIM) == 4U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_VISION_SMALL_BUFF) == 5U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_VISION_BIG_BUFF) == 6U);
static_assert(static_cast<uint8_t>(GimbalEvent::SET_MODE_IDENTIFY) == 7U);

class Gimbal {
 public:
  // Navigation USB payload: both fields come from the same motor CAN frame.
  // Angle is relative to the chassis after subtracting yaw_zero; the motor's
  // reverse setting already applies to both fields (positive counter-clockwise
  // viewed from above). The CAN reception time travels in the packet header.
  struct [[gnu::packed]] YawJointFeedback {
    float angle_rad{};
    float velocity_rad_s{};
  };
  static_assert(sizeof(YawJointFeedback) == 8U);
  static_assert(std::is_trivially_copyable_v<YawJointFeedback>);
  static constexpr char YAW_JOINT_FEEDBACK_TOPIC[] = "nav_yaw_joint";

  enum class AutoAimYawState : uint8_t { INACTIVE, HOLD, RECENTER };

  struct AutoAimYawStatus {
    AutoAimYawState state = AutoAimYawState::INACTIVE;
    // Big-Yaw IMU heading, rad; valid while HOLD or RECENTER.
    float hold_world_yaw_rad = 0.0f;
  };

  enum class Algorithm : uint8_t { LEGACY, LQR_ESO };
  enum class ReferenceSource : uint8_t { HOLD, MANUAL, VISION, PATROL };
  enum class LqrPhase : uint8_t {
    INACTIVE,
    PREPARING,
    TIMING,
    WARMUP,
    RUNNING
  };
  enum class FaultAxis : uint8_t { NONE, SMALL_YAW, PITCH };
  enum class FaultReason : uint8_t {
    NONE,
    CONFIGURATION,
    PREPARE_TIMEOUT,
    DRIVE_NOT_READY,
    CONTROLLER
  };

  // SI units, shared by both reference-source parameter groups of one axis.
  // Inertia and small-Yaw torque limit reuse the existing physical parameters.
  struct LqrAxisParam {
    float damping_nm_s_rad;
    float coulomb_nm;
    float coulomb_velocity_rad_s;
    float joint_margin_rad;
    float torque_slew_nm_s;
    float dt_min_s;
    float dt_max_s;
    float feedback_timeout_s;
    float reference_timeout_s;
    float position_min_rad;
    float position_max_rad;
    float velocity_limit_rad_s;
    float tracking_error_limit_rad;
    float parent_acceleration_filter_tau_s;
  };

  struct LqrTuning {
    float k_position;
    float k_velocity;
    float k_integral;
    float integral_limit_nm;
    float antiwindup_rate_s;
    float eso_bandwidth_rad_s;
    float eso_gain;
    float disturbance_limit_nm;
    float compensation_limit_nm;
    float compensation_slew_nm_s;
    float velocity_error_filter_tau_s;
  };

  struct LqrAxisStatus {
    Algorithm algorithm = Algorithm::LEGACY;
    LqrPhase phase = LqrPhase::INACTIVE;
    float dt_s = 0.0f;
    float prepare_elapsed_s = 0.0f;
    uint64_t reference_time_us = 0;
    LqrEso::Reference requested{};
    LqrEso::Reference reference{};
    LqrEso::Feedback feedback{};
    LqrEso::Output output{};
    float joint_reference_rad = 0.0f;
    float joint_velocity_rad_s = 0.0f;
    float measured_joint_rad = 0.0f;
    float measured_joint_velocity_rad_s = 0.0f;
    float current_load_nm = 0.0f;
    float previous_load_nm = 0.0f;
    bool position_limited = false;
    bool outward_velocity_removed = false;
    bool boundary_holding = false;
    bool parent_acceleration_available = false;
    float parent_rate_rad_s = 0.0f;
    float parent_acceleration_rad_s2 = 0.0f;
    bool submitted = false;
    float last_command_nm = 0.0f;
    uint64_t last_command_time_us = 0;
  };

  struct LqrFault {
    bool latched = false;
    FaultAxis axis = FaultAxis::NONE;
    FaultReason reason = FaultReason::NONE;
    LqrEso::Status status = LqrEso::Status::OK;
    uint64_t time_us = 0;
    GimbalEvent mode = GimbalEvent::SET_MODE_RELAX;
    bool auto_aim = false;
    LqrAxisStatus small_yaw{};
    LqrAxisStatus pitch{};
  };

  struct LqrStatus {
    GimbalEvent mode = GimbalEvent::SET_MODE_RELAX;
    bool auto_aim = false;
    ReferenceSource source = ReferenceSource::HOLD;
    LqrAxisStatus small_yaw{};
    LqrAxisStatus pitch{};
    LqrFault fault{};
  };

  struct ControlParam {
    LibXR::PID<float>::Param pid_pit_angle;
    LibXR::PID<float>::Param pid_pit_omega;
    YawSmc::Param yaw_smc;
    YawSmc::Param syaw_smc;
    YawSmc::Param fold_smc;
    Algorithm syaw_algorithm;
    LqrTuning syaw_lqr;
    Algorithm pitch_algorithm;
    LqrTuning pitch_lqr;
  };

  struct PatrolParam {
    float big_yaw_period_s;
    float small_yaw_amplitude_rad;
    float small_yaw_period_s;
    float pitch_amplitude_rad;
    float pitch_period_s;
    // Fraction of each cycle spent in turnarounds; (0, 1], 1 has no cruise.
    float pitch_turn_fraction = 0.2f;
    const char* big_yaw_euler_topic_name;
    const char* big_yaw_gyro_topic_name;
  };

  struct YawDisturbanceParam {
    bool enabled = false;
    // Real 360_asm.urdf, fixed unfolded configuration; kg*m^2.
    float a_kg_m2 = 0.00457634931052f;
    float b_kg_m2 = -0.00126976799279f;
    // Provisional values, NOT hardware calibration. Verify before enabling.
    float small_yaw_sign = 1.0f;
    float small_yaw_offset_rad = 0.0f;
    float filter_time_constant_s = 0.02f;
  };

  struct YawDisturbanceStatus {
    bool sample_initialized = false;
    bool acceleration_ready = false;
    uint64_t sample_time_us = 0;
    float sample_dt_s = 0.0f;
    float previous_omega_rad_s = 0.0f;
    float omega_rad_s = 0.0f;
    float alpha_raw_rad_s2 = 0.0f;
    float alpha_filtered_rad_s2 = 0.0f;
    float cad_angle_rad = 0.0f;
    float tau_alpha_nm = 0.0f;
    float tau_omega_nm = 0.0f;
    float candidate_nm = 0.0f;
    bool injecting = false;
    float input_nm = 0.0f;
    float command_nm = 0.0f;
    bool torque_sent = false;
    float last_sent_nm = 0.0f;
    uint64_t last_sent_time_us = 0;
  };

  struct Param {
    uint32_t task_stack_depth;
    ControlParam manual;
    ControlParam auto_aim;
    float yaw_torque_limit_nm;
    std::optional<float> syaw_torque_limit_nm;
    float fold_torque_limit_nm;
    float yaw_zero;
    float syaw_zero;
    float pit_zero;
    float pitch_min_rad;
    float pitch_max_rad;
    float small_yaw_min_rad;
    float small_yaw_max_rad;
    float fold_bottom_rad;
    float fold_top_rad;
    float fold_tolerance_rad;
    float yaw_follow_deadband_rad;
    float auto_aim_recenter_trigger_min_rad;
    float auto_aim_recenter_trigger_max_rad;
    float fold_ramp_rad_s;
    float pit_lc;
    float pit_theta;
    float j_pit;
    float j_yaw;
    float j_syaw;
    float j_fold;
    float patrol_pitch_amplitude_rad;
    float patrol_pitch_angular_rate_rad_s;
    float patrol_yaw_rate_rad_s;
    LibXR::Thread::Priority thread_priority;
    SystemIdentify::Config system_identify;
    const char* euler_topic_name;
    const char* gyro_topic_name;
    const char* gimbal_cmd_topic_name;
    PatrolParam patrol;
    bool manual_configuration_interlock = false;
    YawDisturbanceParam yaw_disturbance;
    LqrAxisParam syaw_lqr;
    LqrAxisParam pitch_lqr;
    float pitch_lqr_torque_limit_nm;
    float lqr_prepare_timeout_s;
  };

  Gimbal(CMD& cmd, Motor& motor_pit, Motor& motor_yaw, Motor& motor_syaw,
         Motor& motor_fold,
         const Param& param =
             Param{.task_stack_depth = 2048,
                   .manual = {},
                   .auto_aim = {},
                   .yaw_torque_limit_nm = 2.0f,
                   .syaw_torque_limit_nm = {},
                   .fold_torque_limit_nm = 0.0f,
                   .yaw_zero = 0.0f,
                   .syaw_zero = 0.0f,
                   .pit_zero = 0.0f,
                   .pitch_min_rad = -static_cast<float>(LibXR::PI / 2.0),
                   .pitch_max_rad = static_cast<float>(LibXR::PI / 2.0),
                   .small_yaw_min_rad = 0.0f,
                   .small_yaw_max_rad = 0.0f,
                   .fold_bottom_rad = 0.0f,
                   .fold_top_rad = 0.0f,
                   .fold_tolerance_rad = 0.0f,
                   .yaw_follow_deadband_rad = 0.0f,
                   .auto_aim_recenter_trigger_min_rad = 0.0f,
                   .auto_aim_recenter_trigger_max_rad = 0.0f,
                   .fold_ramp_rad_s = 0.0f,
                   .pit_lc = 0.0f,
                   .pit_theta = 0.0f,
                   .j_pit = 0.0f,
                   .j_yaw = 0.0f,
                   .j_syaw = 0.0f,
                   .j_fold = 0.0f,
                   .patrol_pitch_amplitude_rad = 0.0f,
                   .patrol_pitch_angular_rate_rad_s = 0.0f,
                   .patrol_yaw_rate_rad_s = 0.0f,
                   .thread_priority = LibXR::Thread::Priority::MEDIUM,
                   .system_identify = {},
                   .euler_topic_name = "gimbal_euler",
                   .gyro_topic_name = "gimbal_gyro",
                   .gimbal_cmd_topic_name = "gimbal_cmd",
                   .patrol = {.pitch_turn_fraction = 0.2f},
                   .manual_configuration_interlock = false,
                   .yaw_disturbance = {false, 0.00457634931052f,
                                       -0.00126976799279f, 1.0f, 0.0f, 0.02f},
                   .syaw_lqr = {},
                   .pitch_lqr = {},
                   .pitch_lqr_torque_limit_nm = 0.0f,
                   .lqr_prepare_timeout_s = 0.0f},
         LibXR::RamFS* ramfs = nullptr)
      : yaw_disturbance_enabled_(param.yaw_disturbance.enabled),
        cmd_(cmd),
        PARAM(param),
        manual_control_(PARAM.manual, PARAM),
        auto_aim_control_(PARAM.auto_aim, PARAM),
        fold_smc_(PARAM.manual.fold_smc, PARAM.fold_torque_limit_nm, false),
        motor_yaw_(&motor_yaw),
        motor_pit_(&motor_pit),
        motor_syaw_(&motor_syaw),
        motor_fold_(&motor_fold),
        system_identify_(param.system_identify) {
    ASSERT(PARAM.small_yaw_min_rad <= PARAM.auto_aim_recenter_trigger_min_rad &&
           PARAM.auto_aim_recenter_trigger_min_rad <= 0.0f &&
           PARAM.auto_aim_recenter_trigger_max_rad >= 0.0f &&
           PARAM.auto_aim_recenter_trigger_max_rad <= PARAM.small_yaw_max_rad);
    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t event_id) {
          ASSERT(!in_isr);
          if (in_isr) return;
          LibXR::Mutex::LockGuard guard(gimbal->control_mutex_);
          gimbal->latest_cmd_.LoadLatest(gimbal->cmd_data_);
          gimbal->SetMode(static_cast<GimbalEvent>(event_id));
        },
        this);
    auto cmd_callback = LibXR::Topic::Callback::Create(
        [](bool, Gimbal* gimbal, const CMD::GimbalCMD& data) {
          gimbal->latest_cmd_.Store(data);
        },
        this);
    LibXR::Topic(LibXR::Topic::Find(PARAM.gimbal_cmd_topic_name))
        .RegisterCallback(cmd_callback);
    auto link_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Gimbal* gimbal, uint32_t) {
          ASSERT(!in_isr);
          if (in_isr) return;
          LibXR::Mutex::LockGuard guard(gimbal->control_mutex_);
          gimbal->SetMode(GimbalEvent::SET_MODE_RELAX);
        },
        this);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, link_callback);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, link_callback);
    for (const GimbalEvent event :
         {GimbalEvent::SET_MODE_RELAX, GimbalEvent::SET_MODE_COMMON,
          GimbalEvent::SET_VISION_AUTO_AIM, GimbalEvent::SET_MODE_AUTOPATROL,
          GimbalEvent::SET_VISION_IDLE, GimbalEvent::SET_VISION_SMALL_BUFF,
          GimbalEvent::SET_VISION_BIG_BUFF, GimbalEvent::SET_MODE_IDENTIFY}) {
      gimbal_event_.Register(static_cast<uint32_t>(event), callback);
    }
    if (ramfs) {
      ramfs->Add(identify_command_);
      ramfs->Add(lqr_command_);
    }
    thread_.Create(this, ThreadFunc, "GimbalThread", param.task_stack_depth,
                   PARAM.thread_priority);
  }

  static void ThreadFunc(Gimbal* gimbal) {
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_suber(
        gimbal->PARAM.euler_topic_name);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber(
        gimbal->PARAM.gyro_topic_name);
    LibXR::Topic::ASyncSubscriber<Pldx::LifterPosition> fold_target_suber(
        LibXR::Topic(LibXR::Topic::FindOrCreate<Pldx::LifterPosition>(
            Pldx::LIFTER_TARGET_TOPIC)));
    std::optional<LibXR::Topic::ASyncSubscriber<Pldx::ConfigurationFoldCommand>>
        configuration_fold_suber;
    if (gimbal->PARAM.manual_configuration_interlock) {
      configuration_fold_suber.emplace(LibXR::Topic(
          LibXR::Topic::FindOrCreate<Pldx::ConfigurationFoldCommand>(
              Pldx::CONFIGURATION_FOLD_COMMAND_TOPIC)));
      configuration_fold_suber->StartWaiting();
    }
    std::optional<LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>>
        big_yaw_euler_suber;
    std::optional<LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>>
        big_yaw_gyro_suber;
    if (gimbal->PARAM.patrol.big_yaw_euler_topic_name &&
        gimbal->PARAM.patrol.big_yaw_gyro_topic_name) {
      big_yaw_euler_suber.emplace(
          gimbal->PARAM.patrol.big_yaw_euler_topic_name);
      big_yaw_gyro_suber.emplace(gimbal->PARAM.patrol.big_yaw_gyro_topic_name);
      big_yaw_euler_suber->StartWaiting();
      big_yaw_gyro_suber->StartWaiting();
    }

    euler_suber.StartWaiting();
    gyro_suber.StartWaiting();
    fold_target_suber.StartWaiting();

    gimbal->last_online_time_ = LibXR::Timebase::GetMicroseconds();

    auto last_time = LibXR::Timebase::GetMilliseconds();
    uint8_t last_mode;
    {
      LibXR::Mutex::LockGuard guard(gimbal->control_mutex_);
      last_mode = static_cast<uint8_t>(gimbal->current_mode_);
      gimbal->topic_mode_.Publish(last_mode);
    }

    while (true) {
      {
        LibXR::Mutex::LockGuard guard(gimbal->control_mutex_);
        gimbal->latest_cmd_.LoadLatest(gimbal->cmd_data_);
        if (euler_suber.Available()) {
          gimbal->euler_ = euler_suber.GetData();
          gimbal->euler_.Pitch() *= -1.0f;
          gimbal->euler_received_ = true;
          gimbal->euler_time_us_ = euler_suber.GetTimestamp();
          euler_suber.StartWaiting();
        }
        if (gyro_suber.Available()) {
          gimbal->gyro_data_ = gyro_suber.GetData();
          gimbal->gyro_data_.y() *= -1.0f;
          gimbal->gyro_received_ = true;
          gimbal->gyro_time_us_ = gyro_suber.GetTimestamp();
          gyro_suber.StartWaiting();
        }
        if (fold_target_suber.Available()) {
          gimbal->fold_target_ = fold_target_suber.GetData();
          fold_target_suber.StartWaiting();
        }
        if (configuration_fold_suber && configuration_fold_suber->Available()) {
          gimbal->configuration_fold_ = configuration_fold_suber->GetData();
          configuration_fold_suber->StartWaiting();
        }
        if (big_yaw_euler_suber && big_yaw_euler_suber->Available()) {
          gimbal->big_yaw_euler_ = big_yaw_euler_suber->GetData();
          gimbal->big_yaw_euler_time_us_ = big_yaw_euler_suber->GetTimestamp();
          gimbal->big_yaw_euler_received_ = true;
          big_yaw_euler_suber->StartWaiting();
        }
        if (big_yaw_gyro_suber && big_yaw_gyro_suber->Available()) {
          gimbal->big_yaw_gyro_ = big_yaw_gyro_suber->GetData();
          // Read the timestamp before rearming: it belongs to this payload.
          gimbal->big_yaw_gyro_time_us_ = big_yaw_gyro_suber->GetTimestamp();
          gimbal->big_yaw_gyro_received_ = true;
          big_yaw_gyro_suber->StartWaiting();
        }
        gimbal->Update();
        gimbal->ParseCMD();
        gimbal->Control();
        uint8_t mode = static_cast<uint8_t>(gimbal->current_mode_);
        if (mode != last_mode) {
          gimbal->topic_mode_.Publish(mode);
          last_mode = mode;
        }
      }
      LibXR::Thread::SleepUntil(last_time, 1);
    }
  }

  void Update() {
    const bool yaw_online = motor_yaw_->Update() == LibXR::ErrorCode::OK;
    motor_pit_->Update();
    motor_syaw_->Update();
    fold_motor_online_ = motor_fold_->Update() == LibXR::ErrorCode::OK;
    motor_yaw_feedback_ = motor_yaw_->GetFeedback();
    motor_pit_feedback_ = motor_pit_->GetFeedback();
    motor_syaw_feedback_ = motor_syaw_->GetFeedback();
    fold_motor_feedback_ = motor_fold_->GetFeedback();

    auto now = LibXR::Timebase::GetMicroseconds();
    this->dt_ = (now - this->last_online_time_).ToSecondf();
    this->last_online_time_ = now;
    UpdateContinuousYaw(now);

    float big_yaw = motor_yaw_feedback_.abs_angle - PARAM.yaw_zero;
    pitch_relative_angle_ = motor_pit_feedback_.abs_angle - PARAM.pit_zero;
    small_yaw_relative_angle_ =
        motor_syaw_feedback_.abs_angle - PARAM.syaw_zero;
    UpdateParentAcceleration(yaw_parent_, PARAM.syaw_lqr, LqrFeedback(now),
                             motor_syaw_feedback_);
    UpdateParentAcceleration(pitch_parent_, PARAM.pitch_lqr,
                             LqrFeedback(now, true), motor_pit_feedback_);

    Pldx::LifterFeedback lifter_feedback;
    if (PARAM.fold_top_rad > PARAM.fold_bottom_rad && fold_motor_online_ &&
        fold_motor_feedback_.received_time_us != 0U) {
      const float angle = fold_motor_feedback_.position;
      if (std::fabs(angle - PARAM.fold_top_rad) <= PARAM.fold_tolerance_rad) {
        lifter_feedback.position = Pldx::LifterPosition::TOP;
      } else if (std::fabs(angle - PARAM.fold_bottom_rad) <=
                 PARAM.fold_tolerance_rad) {
        lifter_feedback.position = Pldx::LifterPosition::BOTTOM;
        lifter_feedback.transform_percent = 100.0f;
      } else {
        lifter_feedback.transform_percent =
            100.0f *
            std::clamp(1.0f - std::fabs(angle - PARAM.fold_bottom_rad) /
                                  (PARAM.fold_top_rad - PARAM.fold_bottom_rad),
                       0.0f, 1.0f);
      }
      lifter_feedback.is_transformable =
          fold_motor_feedback_.error_id == 0U &&
          lifter_feedback.position != Pldx::LifterPosition::MIDDLE;
    }
    fold_position_ = lifter_feedback.position;
    UpdateYawDisturbance();
    fold_feedback_topic_.Publish(lifter_feedback);
    if (PARAM.manual_configuration_interlock) {
      Pldx::ConfigurationFeedback feedback{
          .position = lifter_feedback.position,
          .yaw_rad = big_yaw,
          .fold_valid = FoldControlAvailable() && fold_motor_online_ &&
                        fold_motor_feedback_.state == 1U &&
                        fold_motor_feedback_.error_id == 0U &&
                        std::isfinite(fold_motor_feedback_.position) &&
                        std::isfinite(fold_motor_feedback_.omega),
          .yaw_valid = yaw_online && motor_yaw_feedback_.error_id == 0U &&
                       std::isfinite(big_yaw),
          .fold_sample_us = fold_motor_feedback_.received_time_us,
          .yaw_sample_us = motor_yaw_feedback_.received_time_us};
      configuration_feedback_topic_.Publish(feedback);
    }
    topic_yaw_angle_.Publish(big_yaw);
    topic_pit_angle_.Publish(pitch_relative_angle_);
    topic_syaw_angle_.Publish(small_yaw_relative_angle_);
    topic_yaw_omega_.Publish(motor_yaw_feedback_.omega);
    topic_pit_omega_.Publish(motor_pit_feedback_.omega);
    topic_syaw_omega_.Publish(motor_syaw_feedback_.omega);
    if (yaw_online && motor_yaw_feedback_.error_id == 0U &&
        motor_yaw_feedback_.received_time_us != 0U &&
        motor_yaw_feedback_.sequence != yaw_joint_sequence_ &&
        std::isfinite(big_yaw) && std::isfinite(motor_yaw_feedback_.omega)) {
      yaw_joint_sequence_ = motor_yaw_feedback_.sequence;
      YawJointFeedback yaw_joint{big_yaw, motor_yaw_feedback_.omega};
      // LibXR packet timestamps carry the low 48 bits of MCU Timebase us.
      constexpr uint64_t TIMESTAMP_MASK = (1ULL << 48U) - 1U;
      const uint64_t yaw_joint_us =
          motor_yaw_feedback_.received_time_us & TIMESTAMP_MASK;
      topic_yaw_joint_.Publish(yaw_joint,
                               LibXR::MicrosecondTimestamp(yaw_joint_us));
    }
  }

  void ParseCMD() {
    if (current_mode_ == GimbalEvent::SET_MODE_IDENTIFY) {
      ai_gimbal_reference_active_ = false;
      waiting_mode_event_ = false;
      target_yaw_rate_ref_ = target_yaw_accel_ref_ = 0.0f;
      return;
    }
    if (simulation_policy_.joint_reference &&
        current_mode_ != GimbalEvent::SET_MODE_RELAX) {
      // A simulation posture producer supplies joint-space references. Convert
      // them using the same measured encoders and IMUs, then retain the normal
      // limit, solver and motor submission path below.
      const auto& ref = *simulation_policy_.joint_reference;
      target_big_world_yaw_ = big_yaw_euler_.Yaw() + ref.big_yaw_rad -
                              (motor_yaw_feedback_.abs_angle - PARAM.yaw_zero);
      target_world_yaw_ = euler_.Yaw() + ref.small_yaw_rad - small_yaw_relative_angle_;
      target_world_pitch_ = euler_.Pitch() + ref.pitch_rad - pitch_relative_angle_;
      target_yaw_rate_ref_ = target_yaw_accel_ref_ = 0.0f;
      target_lqr_yaw_rate_ = target_lqr_yaw_accel_ = 0.0f;
      target_lqr_pitch_rate_ = target_lqr_pitch_accel_ = 0.0f;
      waiting_mode_event_ = ai_gimbal_reference_active_ = false;
      target_initialized_ = true;
      return;
    }
    const bool automatic = cmd_data_.control_mode == CMD::Mode::CMD_AUTO_CTRL;
    // A freshly published command can precede its switch event. Keep the
    // established position reference until SetMode applies that event.
    waiting_mode_event_ =
        (current_mode_ == GimbalEvent::SET_MODE_COMMON && automatic) ||
        ((current_mode_ == GimbalEvent::SET_VISION_AUTO_AIM ||
          current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL) &&
         !automatic);
    if (waiting_mode_event_) {
      lqr_status_.source = ReferenceSource::HOLD;
      target_lqr_yaw_rate_ = 0.0f;
      target_lqr_yaw_accel_ = 0.0f;
      target_lqr_yaw_time_us_ = last_online_time_;
      target_lqr_pitch_rate_ = target_lqr_pitch_accel_ = 0.0f;
      target_lqr_pitch_time_us_ = last_online_time_;
      target_yaw_rate_ref_ = 0.0f;
      target_yaw_accel_ref_ = 0.0f;
      return;
    }
    if (current_mode_ != GimbalEvent::SET_MODE_RELAX && !target_initialized_) {
      if (current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL &&
          (!euler_received_ || !gyro_received_ || !big_yaw_euler_received_ ||
           !big_yaw_gyro_received_)) {
        return;
      }
      if (!HoldCurrentPose()) return;
      if (current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL) {
        const float big_rate =
            static_cast<float>(LibXR::TWO_PI) / PARAM.patrol.big_yaw_period_s;
        const float joint_rate = 4.0f * PARAM.patrol.small_yaw_amplitude_rad /
                                 PARAM.patrol.small_yaw_period_s;
        patrol_sweep_rate_ =
            (joint_rate + std::hypot(joint_rate, 2.0f * big_rate)) / 2.0f;
        patrol_forward_time_s_ = PARAM.patrol.small_yaw_period_s *
                                 (1.0f + big_rate / patrol_sweep_rate_) / 2.0f;
        patrol_relative_ref_ = small_yaw_relative_angle_;
        patrol_yaw_phase_s_ =
            (patrol_relative_ref_ + PARAM.patrol.small_yaw_amplitude_rad) /
            (patrol_sweep_rate_ - big_rate);
        target_big_world_yaw_ = big_yaw_euler_.Yaw();
        target_yaw_rate_ref_ = patrol_yaw_phase_s_ < patrol_forward_time_s_
                                   ? patrol_sweep_rate_
                                   : -patrol_sweep_rate_;
        target_yaw_accel_ref_ = 0.0f;
        target_lqr_yaw_rate_ = target_yaw_rate_ref_;
        target_lqr_yaw_accel_ = 0.0f;
        const auto pitch_ref = EvaluatePatrolPitch(
            0.0f, PARAM.patrol.pitch_amplitude_rad, PARAM.patrol.pitch_period_s,
            PARAM.patrol.pitch_turn_fraction);
        target_world_pitch_ = pitch_ref.position_rad;
        target_lqr_pitch_rate_ = pitch_ref.velocity_rad_s;
        target_lqr_pitch_accel_ = pitch_ref.acceleration_rad_s2;
        lqr_status_.source = ReferenceSource::PATROL;
      }
      target_initialized_ = true;
      return;
    }
    const bool ai_active =
        automatic && cmd_data_.ai_online &&
        (current_mode_ == GimbalEvent::SET_VISION_AUTO_AIM ||
         current_mode_ == GimbalEvent::SET_VISION_SMALL_BUFF ||
         current_mode_ == GimbalEvent::SET_VISION_BIG_BUFF);
    if (ai_active != ai_gimbal_reference_active_) {
      ai_gimbal_reference_active_ = ai_active;
      auto& control = ai_active ? auto_aim_control_ : manual_control_;
      control.Reset();
      if (!HoldCurrentPose()) {
        target_initialized_ = false;
        return;
      }
      target_yaw_rate_ref_ = 0.0f;
      target_yaw_accel_ref_ = 0.0f;
      return;
    }
    if (ai_active) {
      // Wire-format vision remains a direction. Only a software producer
      // explicitly selecting CONTINUOUS supplies a multi-turn trajectory.
      target_lqr_yaw_ =
          cmd_data_.yaw_reference_kind == CMD::YawReferenceKind::CONTINUOUS
              ? cmd_data_.yaw
              : continuous_yaw_ +
                    ShortestYawDelta(cmd_data_.yaw, continuous_yaw_);
      target_lqr_yaw_rate_ = cmd_data_.yaw_dot;
      target_lqr_yaw_accel_ = cmd_data_.yaw_ddot;
      target_lqr_yaw_time_us_ = cmd_data_.yaw_source_time_us;
      target_lqr_pitch_rate_ = cmd_data_.pit_dot;
      target_lqr_pitch_accel_ = cmd_data_.pit_ddot;
      target_lqr_pitch_time_us_ = cmd_data_.pit_source_time_us;
      lqr_status_.source = ReferenceSource::VISION;
      target_world_yaw_ = cmd_data_.yaw;
      target_world_pitch_ = cmd_data_.pit;
      target_yaw_rate_ref_ = cmd_data_.yaw_dot;
      target_yaw_accel_ref_ = cmd_data_.yaw_ddot;
      return;
    }
    /* 巡逻由事件进入与退出，交接期间不推进相位。 */
    if (current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL) {
      if (!std::isfinite(dt_) || dt_ <= 0.0f) {
        return;
      }
      if (simulation_policy_.freeze_patrol) return;
      const float big_rate =
          static_cast<float>(LibXR::TWO_PI) / PARAM.patrol.big_yaw_period_s;
      patrol_yaw_phase_s_ =
          std::fmod(patrol_yaw_phase_s_ + dt_, PARAM.patrol.small_yaw_period_s);
      const bool forward = patrol_yaw_phase_s_ < patrol_forward_time_s_;
      const float relative_ref =
          forward ? -PARAM.patrol.small_yaw_amplitude_rad +
                        2.0f * PARAM.patrol.small_yaw_amplitude_rad *
                            patrol_yaw_phase_s_ / patrol_forward_time_s_
                  : PARAM.patrol.small_yaw_amplitude_rad -
                        2.0f * PARAM.patrol.small_yaw_amplitude_rad *
                            (patrol_yaw_phase_s_ - patrol_forward_time_s_) /
                            (PARAM.patrol.small_yaw_period_s -
                             patrol_forward_time_s_);
      // Integrate both world references from their own IMU origins. The
      // relative increment keeps the encoder-defined sweep independent of their
      // yaw zeros.
      target_big_world_yaw_ =
          LibXR::CycleValue<float>(target_big_world_yaw_ + big_rate * dt_);
      target_world_yaw_ =
          LibXR::CycleValue<float>(target_world_yaw_ + big_rate * dt_ +
                                   relative_ref - patrol_relative_ref_);
      target_lqr_yaw_ += big_rate * dt_ + relative_ref - patrol_relative_ref_;
      patrol_relative_ref_ = relative_ref;
      target_yaw_rate_ref_ = forward ? patrol_sweep_rate_ : -patrol_sweep_rate_;
      // Ideal velocity steps have no finite acceleration impulse feedforward.
      target_yaw_accel_ref_ = 0.0f;
      patrol_elapsed_s_ =
          std::fmod(patrol_elapsed_s_ + dt_, PARAM.patrol.pitch_period_s);
      const auto pitch_ref =
          EvaluatePatrolPitch(patrol_elapsed_s_,
                              PARAM.patrol.pitch_amplitude_rad,
                              PARAM.patrol.pitch_period_s,
                              PARAM.patrol.pitch_turn_fraction);
      target_world_pitch_ = pitch_ref.position_rad;
      target_lqr_yaw_rate_ = target_yaw_rate_ref_;
      target_lqr_yaw_accel_ = 0.0f;
      target_lqr_pitch_rate_ = pitch_ref.velocity_rad_s;
      target_lqr_pitch_accel_ = pitch_ref.acceleration_rad_s2;
      target_lqr_yaw_time_us_ = target_lqr_pitch_time_us_ = last_online_time_;
      lqr_status_.source = ReferenceSource::PATROL;
      return;
    }
    const float yaw_delta = cmd_data_.yaw * dt_ * GIMBAL_MAX_SPEED;
    target_world_yaw_ += yaw_delta;
    target_lqr_yaw_ += yaw_delta;
    target_lqr_yaw_rate_ = cmd_data_.yaw * GIMBAL_MAX_SPEED;
    target_lqr_yaw_accel_ = 0.0f;
    target_lqr_yaw_time_us_ = last_online_time_;
    target_lqr_pitch_rate_ = cmd_data_.pit * GIMBAL_MAX_SPEED;
    target_lqr_pitch_accel_ = 0.0f;
    target_lqr_pitch_time_us_ = last_online_time_;
    lqr_status_.source = ReferenceSource::MANUAL;
    target_world_pitch_ += cmd_data_.pit * dt_ * GIMBAL_MAX_SPEED;
    target_yaw_rate_ref_ = 0.0f;
    target_yaw_accel_ref_ = 0.0f;
  }

  void Control() {
    lqr_status_.small_yaw.submitted = false;
    lqr_status_.pitch.submitted = false;
    yaw_disturbance_.injecting = false;
    yaw_disturbance_.input_nm = 0.0f;
    yaw_disturbance_.command_nm = 0.0f;
    yaw_disturbance_.torque_sent = false;
    const float big_yaw_angle = motor_yaw_feedback_.abs_angle;
    const bool ordinary_auto_aim =
        current_mode_ == GimbalEvent::SET_VISION_AUTO_AIM &&
        cmd_data_.control_mode == CMD::Mode::CMD_AUTO_CTRL &&
        cmd_data_.ai_online;
    if (!waiting_mode_event_ && !ordinary_auto_aim) {
      auto_aim_yaw_ = {};
    }
    // During a command/event handoff keep the coordinate frame of the last
    // applied reference. A pending AUTO_AIM event does not change COMMON.
    const bool auto_aim_world =
        (ordinary_auto_aim && !waiting_mode_event_) ||
        auto_aim_yaw_.state != AutoAimYawState::INACTIVE;
    if (auto_aim_world && !waiting_mode_event_) {
      if (auto_aim_yaw_.state == AutoAimYawState::INACTIVE) {
        auto_aim_yaw_.state = AutoAimYawState::HOLD;
        auto_aim_yaw_.hold_world_yaw_rad = big_yaw_euler_.Yaw();
      }
      if (auto_aim_yaw_.state == AutoAimYawState::HOLD &&
          (small_yaw_relative_angle_ <
               PARAM.auto_aim_recenter_trigger_min_rad ||
           small_yaw_relative_angle_ >
               PARAM.auto_aim_recenter_trigger_max_rad)) {
        auto_aim_yaw_.state = AutoAimYawState::RECENTER;
      } else if (auto_aim_yaw_.state == AutoAimYawState::RECENTER &&
                 std::fabs(small_yaw_relative_angle_) <=
                     PARAM.yaw_follow_deadband_rad) {
        auto_aim_yaw_.state = AutoAimYawState::HOLD;
        auto_aim_yaw_.hold_world_yaw_rad = big_yaw_euler_.Yaw();
      }
    }
    topic_auto_aim_yaw_.Publish(auto_aim_yaw_);

    const auto motor_control = [this](Motor* motor,
                                      const Motor::Feedback& feedback,
                                      const Motor::MotorCmd& command) {
      bool submitted = false;
      if (feedback.state == 0) {
        motor->Enable();
      } else if (feedback.state != 1) {
        motor->ClearError();
      } else {
        motor->Control(command);
        submitted = true;
        if (motor == motor_syaw_) {
          yaw_disturbance_.torque_sent = true;
          yaw_disturbance_.last_sent_nm = command.torque;
          yaw_disturbance_.last_sent_time_us =
              LibXR::Timebase::GetMicroseconds();
        }
      }
      if (motor == motor_yaw_) {
        big_yaw_relaxed_ = false;
      }
      return submitted;
    };

    const auto selection = cmd_.GetControlSelection();
    const bool manual_fold_control =
        PARAM.manual_configuration_interlock &&
        selection.chassis_source == CMD::ControlSource::CTRL_SOURCE_RC;
    if (PARAM.manual_configuration_interlock &&
        selection.revision != last_fold_control_revision_) {
      last_fold_control_revision_ = selection.revision;
      fold_reference_rad_.reset();
      fold_hold_rad_.reset();
    }
    const auto fold_action =
        PARAM.manual_configuration_interlock && cmd_.ChassisRelaxRequested()
            ? Pldx::FoldAction::HOLD
            : SelectFoldAction(manual_fold_control, selection.revision);
    if (fold_action != last_fold_action_) {
      if (PARAM.manual_configuration_interlock) {
        fold_reference_rad_.reset();
        fold_hold_rad_.reset();
      }
      last_fold_action_ = fold_action;
    }
    const bool fold_feedback_usable =
        fold_motor_online_ && std::isfinite(fold_motor_feedback_.position) &&
        std::isfinite(fold_motor_feedback_.omega);
    if (fold_action != Pldx::FoldAction::RELEASE && FoldControlAvailable() &&
        (!manual_fold_control || fold_feedback_usable)) {
      if (!fold_motor_online_ ||
          !std::isfinite(fold_motor_feedback_.position)) {
        fold_reference_rad_.reset();
        fold_hold_rad_.reset();
      } else if (fold_motor_feedback_.state != 1U) {
        fold_reference_rad_.reset();
        fold_hold_rad_.reset();
        motor_control(motor_fold_, fold_motor_feedback_, {});
        fold_engaged_ = true;
      } else if (fold_motor_feedback_.received_time_us != 0U) {
        const float angle = fold_motor_feedback_.position;
        if (fold_action == Pldx::FoldAction::HOLD && !fold_hold_rad_) {
          fold_hold_rad_ = angle;
        }
        float target = PARAM.fold_bottom_rad;
        if (fold_hold_rad_) {
          target = *fold_hold_rad_;
        } else if (fold_action == Pldx::FoldAction::TOP) {
          target = PARAM.fold_top_rad;
        }
        if (simulation_policy_.joint_reference) {
          target = std::clamp(simulation_policy_.joint_reference->fold_rad,
                              PARAM.fold_bottom_rad, PARAM.fold_top_rad);
        }
        const float reference = fold_reference_rad_.value_or(angle);
        const float max_step = PARAM.fold_ramp_rad_s * dt_;
        const float step = std::clamp(target - reference, -max_step, max_step);
        fold_reference_rad_ = reference + step;
        const float smc_torque = fold_smc_.Calculate(
            {.theta_rad = *fold_reference_rad_,
             .omega_rad_s = dt_ > 0.0f ? step / dt_ : 0.0f},
            {.theta_rad = angle, .omega_rad_s = fold_motor_feedback_.omega},
            PARAM.j_fold);
        const float torque = simulation_policy_.fold_hold_kp_nm_rad > 0.0f
            ? std::clamp(simulation_policy_.fold_hold_kp_nm_rad * (*fold_reference_rad_ - angle) -
                         simulation_policy_.fold_hold_kd_nm_s_rad * fold_motor_feedback_.omega,
                         -PARAM.fold_torque_limit_nm, PARAM.fold_torque_limit_nm)
            : smc_torque;
        motor_control(
            motor_fold_, fold_motor_feedback_,
            {.mode = Motor::ControlMode::MODE_TORQUE, .torque = torque});
        fold_engaged_ = true;
      }
    } else if (fold_engaged_) {
      motor_fold_->Relax();
      fold_reference_rad_.reset();
      fold_hold_rad_.reset();
      fold_engaged_ = false;
    }

    switch (current_mode_) {
      case GimbalEvent::SET_MODE_RELAX:
        break;
      case GimbalEvent::SET_MODE_IDENTIFY:
        ControlIdentify(motor_control);
        return;
      default: {
        const bool patrol = current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL;
        if (patrol && !target_initialized_) {
          break;
        }
        float target_pit_angle = target_world_pitch_;
        if (simulation_policy_.pitch_limit)
          PitchLimit(target_pit_angle, euler_.Pitch(), pitch_relative_angle_,
                     PARAM.pitch_max_rad, PARAM.pitch_min_rad, 1.0f);
        float pit_output = 0.0f;
        float yaw_output = 0.0f;
        auto& selected =
            ai_gimbal_reference_active_ ? auto_aim_control_ : manual_control_;
        lqr_status_.small_yaw.algorithm = selected.syaw_algorithm;
        lqr_status_.pitch.algorithm = selected.pitch_algorithm;
        if (selected.syaw_algorithm == Algorithm::LEGACY)
          lqr_status_.small_yaw.phase = LqrPhase::INACTIVE;
        if (selected.pitch_algorithm == Algorithm::LEGACY)
          lqr_status_.pitch.phase = LqrPhase::INACTIVE;
        if ((selected.syaw_algorithm == Algorithm::LQR_ESO ||
             selected.pitch_algorithm == Algorithm::LQR_ESO) &&
            !PrepareLqr(selected, motor_control))
          return;
        if (!Solve(pit_output, yaw_output, target_pit_angle, target_world_yaw_,
                   dt_))
          return;

        auto& control =
            ai_gimbal_reference_active_ ? auto_aim_control_ : manual_control_;
        const bool imu_yaw_control =
            current_mode_ == GimbalEvent::SET_MODE_COMMON ||
            current_mode_ == GimbalEvent::SET_VISION_AUTO_AIM;
        // IMU follow uses the full joint offset. Recenter completion retains
        // its separate tolerance; other modes keep the legacy follow deadband.
        const float syaw_follow_error =
            imu_yaw_control ? small_yaw_relative_angle_
            : std::fabs(small_yaw_relative_angle_) <=
                    PARAM.yaw_follow_deadband_rad
                ? 0.0f
                : small_yaw_relative_angle_ -
                      std::copysign(PARAM.yaw_follow_deadband_rad,
                                    small_yaw_relative_angle_);
        const bool hold = auto_aim_yaw_.state == AutoAimYawState::HOLD;
        const bool world_yaw_feedback =
            patrol || auto_aim_world || imu_yaw_control;
        const float big_yaw_position =
            world_yaw_feedback ? big_yaw_euler_.Yaw() : big_yaw_angle;
        const float big_yaw_rate =
            world_yaw_feedback
                ? (big_yaw_gyro_.y() * std::sin(big_yaw_euler_.Roll()) +
                   big_yaw_gyro_.z() * std::cos(big_yaw_euler_.Roll())) /
                      std::cos(big_yaw_euler_.Pitch())
                : motor_yaw_feedback_.omega;
        // Keep the last applied position reference across the command/event
        // window, including RECENTER's feedback-derived follow target.
        if (!waiting_mode_event_ || !target_big_yaw_reference_rad_) {
          target_big_yaw_reference_rad_ =
              (patrol || simulation_policy_.joint_reference) ? target_big_world_yaw_
              : hold ? auto_aim_yaw_.hold_world_yaw_rad
                     : big_yaw_position + syaw_follow_error;
        }
        const float big_yaw_output = control.yaw_smc.Calculate(
            {.theta_rad = *target_big_yaw_reference_rad_,
             // Follow position with gyro damping; feeding the measured rate
             // back as a reference would cancel that damping.
             .omega_rad_s =
                 waiting_mode_event_ || hold || imu_yaw_control || simulation_policy_.joint_reference ? 0.0f
                 : patrol ? static_cast<float>(LibXR::TWO_PI) /
                                PARAM.patrol.big_yaw_period_s
                          : big_yaw_rate + (syaw_follow_error == 0.0f
                                                ? 0.0f
                                                : motor_syaw_feedback_.omega),
             .alpha_rad_s2 = 0.0f},
            {.theta_rad = big_yaw_position, .omega_rad_s = big_yaw_rate},
            PARAM.j_yaw);

        motor_control(motor_yaw_, motor_yaw_feedback_,
                      {.mode = Motor::ControlMode::MODE_TORQUE,
                       .torque = big_yaw_output});
        const bool syaw_submitted = motor_control(
            motor_syaw_, motor_syaw_feedback_,
            {.mode = Motor::ControlMode::MODE_TORQUE, .torque = yaw_output});
        if (selected.syaw_algorithm == Algorithm::LQR_ESO && syaw_submitted) {
          auto& status = lqr_status_.small_yaw;
          status.submitted = true;
          status.last_command_nm = yaw_output;
          status.last_command_time_us = last_online_time_;
          selected.previous_load_nm = status.current_load_nm;
        }
        const bool pitch_submitted = motor_control(
            motor_pit_, motor_pit_feedback_,
            {.mode = Motor::ControlMode::MODE_TORQUE,
             .torque = std::isfinite(pit_output) ? pit_output : 0.0f});
        if (selected.pitch_algorithm == Algorithm::LQR_ESO && pitch_submitted) {
          auto& status = lqr_status_.pitch;
          status.submitted = true;
          status.last_command_nm = pit_output;
          status.last_command_time_us = last_online_time_;
        }
        return;
      }
    }

    if (!big_yaw_relaxed_) {
      motor_yaw_->Relax();
      big_yaw_relaxed_ = true;
    }

    motor_pit_->Relax();
    motor_syaw_->Relax();
    manual_control_.Reset();
    auto_aim_control_.Reset();
  }

  LibXR::Event& GetEvent() { return gimbal_event_; }

  LqrStatus GetLqrStatus() {
    LqrStatus snapshot;
    CopyLqrStatus(snapshot);
    return snapshot;
  }

  void CopyLqrStatus(LqrStatus& snapshot) {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    snapshot = lqr_status_;
    snapshot.mode = current_mode_;
    snapshot.auto_aim = ai_gimbal_reference_active_;
  }

  bool AcknowledgeLqrFault() {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    if (current_mode_ != GimbalEvent::SET_MODE_RELAX ||
        system_identify_.IsActive())
      return false;
    for (const auto* control : {&manual_control_, &auto_aim_control_}) {
      if (control->syaw_algorithm == Algorithm::LEGACY &&
          control->pitch_algorithm == Algorithm::LEGACY)
        continue;
      if (!LqrConfigurationValid(*control) || !LqrInputsValid(*control, true))
        return false;
    }
    manual_control_.syaw_lqr.Reset();
    auto_aim_control_.syaw_lqr.Reset();
    manual_control_.pitch_lqr.Reset();
    auto_aim_control_.pitch_lqr.Reset();
    manual_control_.Reset();
    auto_aim_control_.Reset();
    continuous_yaw_initialized_ = continuous_yaw_lost_ = false;
    lqr_status_ = {};
    return true;
  }

  static void PrintLqrAxis(const char* name, const LqrAxisStatus& s) {
    LibXR::STDIO::Printf<
        "%s algorithm=%u phase=%u result=%s dt=%.6f prepare=%.6f "
        "source_us_hi:lo=%u:%08x ages=%.6f,%.6f\r\n">(
        name, static_cast<unsigned>(s.algorithm),
        static_cast<unsigned>(s.phase), LqrEso::StatusString(s.output.status),
        s.dt_s, s.prepare_elapsed_s,
        static_cast<unsigned>(s.reference_time_us >> 32U),
        static_cast<unsigned>(s.reference_time_us), s.reference.age_s,
        s.feedback.age_s);
    LibXR::STDIO::Printf<
        "%s requested=%.7f,%.7f,%.7f reference=%.7f,%.7f,%.7f "
        "feedback=%.7f,%.7f joint=%.7f,%.7f joint_ref=%.7f,%.7f\r\n">(
        name, s.requested.position_rad, s.requested.velocity_rad_s,
        s.requested.acceleration_rad_s2, s.reference.position_rad,
        s.reference.velocity_rad_s, s.reference.acceleration_rad_s2,
        s.feedback.position_rad, s.feedback.velocity_rad_s,
        s.measured_joint_rad, s.measured_joint_velocity_rad_s,
        s.joint_reference_rad, s.joint_velocity_rad_s);
    LibXR::STDIO::Printf<
        "%s limited=%u outward=%u hold=%u parent_valid=%u parent=%.7f,%.7f "
        "loads=%.7f,%.7f\r\n">(
        name, static_cast<unsigned>(s.position_limited),
        static_cast<unsigned>(s.outward_velocity_removed),
        static_cast<unsigned>(s.boundary_holding),
        static_cast<unsigned>(s.parent_acceleration_available),
        s.parent_rate_rad_s, s.parent_acceleration_rad_s2, s.current_load_nm,
        s.previous_load_nm);
    LibXR::STDIO::Printf<
        "%s ff=%.7f fb=%.7f integral=%.7f compensation=%.7f disturbance=%.7f "
        "raw=%.7f final=%.7f flags=%u submitted=%u last_command=%.7f "
        "last_us_hi:lo=%u:%08x\r\n">(
        name, s.output.feedforward_nm, s.output.feedback_nm,
        s.output.integral_nm, s.output.compensation_nm, s.output.disturbance_nm,
        s.output.unconstrained_torque_nm, s.output.torque_nm,
        static_cast<unsigned>(s.output.flags),
        static_cast<unsigned>(s.submitted), s.last_command_nm,
        static_cast<unsigned>(s.last_command_time_us >> 32U),
        static_cast<unsigned>(s.last_command_time_us));
  }

  static int LqrCommand(Gimbal* self, int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "ack") == 0) {
      const bool accepted = self->AcknowledgeLqrFault();
      LibXR::STDIO::Printf<"gimbal_lqr ack: %s\r\n">(
          accepted ? "accepted; RELAX" : "rejected");
      return accepted ? 0 : 1;
    }
    if (argc == 2 && std::strcmp(argv[1], "status") == 0) {
      auto snapshot = std::make_unique<LqrStatus>();
      self->CopyLqrStatus(*snapshot);
      const auto& s = *snapshot;
      LibXR::STDIO::Printf<
          "gimbal_lqr mode=%u auto=%u fault=%u reason=%u axis=%u "
          "status=%s\r\n">(static_cast<unsigned>(s.mode),
                           static_cast<unsigned>(s.auto_aim),
                           static_cast<unsigned>(s.fault.latched),
                           static_cast<unsigned>(s.fault.reason),
                           static_cast<unsigned>(s.fault.axis),
                           LqrEso::StatusString(s.fault.status));
      LibXR::STDIO::Printf<
          "source=%u torque=submitted_command_Nm "
          "measured_average_available=0\r\n">(static_cast<unsigned>(s.source));
      PrintLqrAxis("small_yaw", s.small_yaw);
      PrintLqrAxis("pitch", s.pitch);
      if (s.fault.latched) {
        LibXR::STDIO::Printf<
            "fault_time_us_hi:lo=%u:%08x fault_mode=%u fault_auto=%u\r\n">(
            static_cast<unsigned>(s.fault.time_us >> 32U),
            static_cast<unsigned>(s.fault.time_us),
            static_cast<unsigned>(s.fault.mode),
            static_cast<unsigned>(s.fault.auto_aim));
        PrintLqrAxis("fault_small_yaw", s.fault.small_yaw);
        PrintLqrAxis("fault_pitch", s.fault.pitch);
      }
      return 0;
    }
    LibXR::STDIO::Printf<"gimbal_lqr status; ack\r\n">();
    return 1;
  }

  bool StartIdentify(IdentifyAxis axes) {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    latest_cmd_.LoadLatest(cmd_data_);
    if (lqr_status_.fault.latched || system_identify_.IsActive() ||
        (current_mode_ != GimbalEvent::SET_MODE_RELAX &&
         current_mode_ != GimbalEvent::SET_MODE_COMMON))
      return false;
    identify_axes_ = axes;
    SetMode(GimbalEvent::SET_MODE_IDENTIFY);
    return current_mode_ == GimbalEvent::SET_MODE_IDENTIFY;
  }

  void AbortIdentify() {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    if (system_identify_.IsActive()) SetMode(GimbalEvent::SET_MODE_RELAX);
  }

  void GetIdentifyReport(SystemIdentify::Report& report) {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    system_identify_.CopyReport(report);
  }

  // The terminal owns allocation/formatting; the real-time task never prints.
  static int IdentifyCommand(Gimbal* self, int argc, char** argv) {
    if (argc == 3 && std::strcmp(argv[1], "start") == 0) {
      IdentifyAxis axes;
      if (std::strcmp(argv[2], "yaw") == 0)
        axes = IdentifyAxis::YAW_ONLY;
      else if (std::strcmp(argv[2], "pitch") == 0)
        axes = IdentifyAxis::PITCH_ONLY;
      else if (std::strcmp(argv[2], "both") == 0)
        axes = IdentifyAxis::BOTH;
      else
        return 1;
      const bool accepted = self->StartIdentify(axes);
      LibXR::STDIO::Printf<"gimbal_id start: %s\r\n">(
          accepted ? "accepted" : "rejected (busy, mode, feedback or config)");
      return accepted ? 0 : 1;
    }
    if (argc == 2 && std::strcmp(argv[1], "abort") == 0) {
      self->AbortIdentify();
      return 0;
    }
    if (argc == 2 && (std::strcmp(argv[1], "status") == 0 ||
                      std::strcmp(argv[1], "result") == 0)) {
      auto report = std::make_unique<SystemIdentify::Report>();
      self->GetIdentifyReport(*report);
      PrintIdentifyReport(*report, std::strcmp(argv[1], "result") == 0);
      return 0;
    }
    LibXR::STDIO::Printf<
        "gimbal_id start yaw|pitch|both; abort; status; result\r\n">();
    return 1;
  }

  // Debug/bench access uses the same lock as the control thread and mode
  // events.
  void SetYawDisturbanceEnabled(bool enabled) {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    yaw_disturbance_enabled_ = enabled;
  }

  YawDisturbanceStatus GetYawDisturbanceStatus() {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    return yaw_disturbance_;
  }

  struct SimulationJointReference {
    // Calibrated motor coordinates in radians, matching Update() feedback.
    float big_yaw_rad = 0.0f;
    float small_yaw_rad = 0.0f;
    float pitch_rad = 0.0f;
    float fold_rad = 0.0f;
  };
  struct SimulationPolicy {
    bool disturbance_during_patrol = false;
    float pitch_position_accel_limit_rad_s2 = 0.0f;
    float fold_hold_kp_nm_rad = 0.0f;
    float fold_hold_kd_nm_s_rad = 0.0f;
    bool freeze_patrol = false;
    bool pitch_limit = true;
    std::optional<SimulationJointReference> joint_reference;
  };
  void SetSimulationPolicy(const SimulationPolicy& policy) {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    simulation_policy_ = policy;
  }
  // Call between control periods with the task suspended; retains subscriptions
  // and its persistent stack. The next fresh sample initializes the planner.
  void ResetSimulationState() {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    if (system_identify_.IsActive()) system_identify_.Abort(IdentifyAbort::EXTERNAL_EVENT);
    std::destroy_at(&system_identify_);
    std::construct_at(&system_identify_, PARAM.system_identify);
    current_mode_ = GimbalEvent::SET_MODE_RELAX;
    manual_control_.syaw_lqr.Reset();auto_aim_control_.syaw_lqr.Reset();
    manual_control_.pitch_lqr.Reset();auto_aim_control_.pitch_lqr.Reset();
    manual_control_.Reset();auto_aim_control_.Reset();
    lqr_status_ = {};yaw_disturbance_ = {};yaw_parent_ = {};pitch_parent_ = {};
    waiting_mode_event_ = ai_gimbal_reference_active_ = target_initialized_ = false;
    continuous_yaw_initialized_ = continuous_yaw_lost_ = false;
    continuous_yaw_ = 0;continuous_yaw_time_us_ = 0;
    target_world_yaw_ = target_big_world_yaw_ = target_world_pitch_ = 0;
    target_lqr_yaw_ = 0;target_lqr_yaw_rate_ = target_lqr_yaw_accel_ = 0;
    target_lqr_pitch_rate_ = target_lqr_pitch_accel_ = 0;
    target_yaw_rate_ref_ = target_yaw_accel_ref_ = 0;
    target_big_yaw_reference_rad_.reset();auto_aim_yaw_ = {};
    euler_received_ = gyro_received_ = big_yaw_euler_received_ = big_yaw_gyro_received_ = false;
    euler_time_us_ = gyro_time_us_ = big_yaw_gyro_time_us_ = big_yaw_euler_time_us_ = 0;
    patrol_elapsed_s_ = patrol_yaw_phase_s_ = patrol_relative_ref_ = 0;
    fold_reference_rad_.reset();fold_hold_rad_.reset();fold_target_.reset();configuration_fold_.reset();
    fold_engaged_ = false;last_fold_action_ = Pldx::FoldAction::RELEASE;
    simulation_policy_.joint_reference.reset();
    yaw_joint_sequence_ = 0;last_fold_control_revision_ = 0;
    last_online_time_ = LibXR::Timebase::GetMicroseconds();dt_ = 0;
    for(auto* motor : {motor_yaw_,motor_syaw_,motor_pit_,motor_fold_}) {motor->Relax();motor->ClearError();}
  }
  struct TrackingStatus {
    float pitch_rad;
    float yaw_rad;
    float big_yaw_rad;
  };
  TrackingStatus GetTrackingStatus() {
    LibXR::Mutex::LockGuard guard(control_mutex_);
    float pitch = target_world_pitch_;
    if (simulation_policy_.pitch_limit)
      PitchLimit(pitch, euler_.Pitch(), pitch_relative_angle_,
                 PARAM.pitch_max_rad, PARAM.pitch_min_rad, 1.0f);
    return {pitch, target_world_yaw_, target_big_world_yaw_};
  }

 private:
  bool FoldControlAvailable() const {
    return PARAM.fold_torque_limit_nm > 0.0F &&
           PARAM.fold_top_rad > PARAM.fold_bottom_rad &&
           current_mode_ != GimbalEvent::SET_MODE_RELAX &&
           current_mode_ != GimbalEvent::SET_MODE_IDENTIFY;
  }

  Pldx::FoldAction SelectFoldAction(bool manual_fold_control,
                                    uint32_t control_revision) const {
    if (manual_fold_control) {
      const auto now_ms =
          static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
      if (!configuration_fold_ ||
          configuration_fold_->control_revision != control_revision ||
          now_ms - configuration_fold_->stamp_ms >
              Pldx::CONFIGURATION_COMMAND_TIMEOUT_MS) {
        return Pldx::FoldAction::HOLD;
      }
      return configuration_fold_->action;
    }
    if (!fold_target_) return Pldx::FoldAction::RELEASE;
    return *fold_target_ == Pldx::LifterPosition::TOP
               ? Pldx::FoldAction::TOP
               : Pldx::FoldAction::BOTTOM;
  }

  static LqrEso::Param MakeLqrParam(const LqrAxisParam& model,
                                    const LqrTuning& tuning, float inertia,
                                    float torque_limit) {
    return {.inertia_kg_m2 = inertia,
            .damping_nm_s_rad = model.damping_nm_s_rad,
            .k_position = tuning.k_position,
            .k_velocity = tuning.k_velocity,
            .k_integral = tuning.k_integral,
            .integral_limit_nm = tuning.integral_limit_nm,
            .antiwindup_rate_s = tuning.antiwindup_rate_s,
            .coulomb_nm = model.coulomb_nm,
            .coulomb_velocity_rad_s = model.coulomb_velocity_rad_s,
            .eso_bandwidth_rad_s = tuning.eso_bandwidth_rad_s,
            .eso_gain = tuning.eso_gain,
            .disturbance_limit_nm = tuning.disturbance_limit_nm,
            .compensation_limit_nm = tuning.compensation_limit_nm,
            .compensation_slew_nm_s = tuning.compensation_slew_nm_s,
            .torque_limit_nm = torque_limit,
            .torque_slew_nm_s = model.torque_slew_nm_s,
            .dt_min_s = model.dt_min_s,
            .dt_max_s = model.dt_max_s,
            .feedback_timeout_s = model.feedback_timeout_s,
            .reference_timeout_s = model.reference_timeout_s,
            .position_min_rad = model.position_min_rad,
            .position_max_rad = model.position_max_rad,
            .velocity_limit_rad_s = model.velocity_limit_rad_s,
            .tracking_error_limit_rad = model.tracking_error_limit_rad,
            .velocity_error_filter_tau_s = tuning.velocity_error_filter_tau_s};
  }

  struct ControlState {
    LqrPhase phase = LqrPhase::INACTIVE;
    uint64_t prepare_time_us = 0;
    uint64_t step_time_us = 0;
    float step_dt_s = 0.0f;
    float previous_load_nm = 0.0f;
    const Algorithm syaw_algorithm;
    const Algorithm pitch_algorithm;
    LqrEso syaw_lqr;
    PitchLqrEso pitch_lqr;
    LibXR::PID<float> pid_pit_angle;
    LibXR::PID<float> pid_pit_omega;
    YawSmc yaw_smc;
    YawSmc syaw_smc;
    float last_pitch_position_speed = 0.0f;
    bool pitch_reference_primed = false;

    ControlState(const ControlParam& param, const Param& limits)
        : syaw_algorithm(param.syaw_algorithm),
          pitch_algorithm(param.pitch_algorithm),
          pid_pit_angle(param.pid_pit_angle),
          pid_pit_omega(param.pid_pit_omega),
          yaw_smc(param.yaw_smc, limits.yaw_torque_limit_nm),
          syaw_smc(param.syaw_smc, limits.syaw_torque_limit_nm.value_or(
                                       limits.yaw_torque_limit_nm)) {
      if (syaw_algorithm == Algorithm::LQR_ESO)
        syaw_lqr.Configure(MakeLqrParam(
            limits.syaw_lqr, param.syaw_lqr, limits.j_syaw,
            limits.syaw_torque_limit_nm.value_or(limits.yaw_torque_limit_nm)));
      if (pitch_algorithm == Algorithm::LQR_ESO)
        pitch_lqr.Configure(
            {.control =
                 MakeLqrParam(limits.pitch_lqr, param.pitch_lqr, limits.j_pit,
                              limits.pitch_lqr_torque_limit_nm),
             .gravity_cos_nm = 0.0f,
             .gravity_sin_nm = 0.0f,
             .joint_min_rad = limits.pitch_min_rad,
             .joint_max_rad = limits.pitch_max_rad,
             .joint_margin_rad = limits.pitch_lqr.joint_margin_rad,
             .pitch_enabled = true});
    }

    void Reset() {
      phase = LqrPhase::INACTIVE;
      prepare_time_us = step_time_us = 0;
      step_dt_s = previous_load_nm = 0.0f;
      if (syaw_lqr.GetState().fault == LqrEso::Status::OK) syaw_lqr.Reset();
      if (pitch_lqr.GetState().core.fault == LqrEso::Status::OK)
        pitch_lqr.Reset();
      pid_pit_angle.Reset();
      pid_pit_omega.Reset();
      pid_pit_omega.SetFeedForward(0.0f);
      last_pitch_position_speed = 0.0f;
      pitch_reference_primed = false;
    }
  };

  struct ParentAcceleration {
    bool initialized = false;
    bool available = false;
    uint64_t sample_us = 0;
    float rate_rad_s = 0.0f;
    float acceleration_rad_s2 = 0.0f;
  };

  CMD::GimbalCMD cmd_data_{};
  GimbalEvent current_mode_ = GimbalEvent::SET_MODE_RELAX;
  bool waiting_mode_event_ = false; /* 新命令等待对应模式事件时保持目标 */
  LibXR::MicrosecondTimestamp last_online_time_{};
  float dt_ = 0.0f;
  // Volatile permits an Ozone memory write while the firmware is running.
  volatile bool yaw_disturbance_enabled_ = false;

  float target_world_yaw_ = 0.0f;
  double target_lqr_yaw_ = 0.0;
  float target_lqr_yaw_rate_ = 0.0f;
  float target_lqr_yaw_accel_ = 0.0f;
  uint64_t target_lqr_yaw_time_us_ = 0;
  double continuous_yaw_ = 0.0;
  float last_wrapped_yaw_ = 0.0f;
  uint64_t continuous_yaw_time_us_ = 0;
  bool continuous_yaw_initialized_ = false;
  bool continuous_yaw_lost_ = false;
  float target_big_world_yaw_ = 0.0f;
  std::optional<float> target_big_yaw_reference_rad_;
  float target_world_pitch_ = 0.0f;
  float target_lqr_pitch_rate_ = 0.0f;
  float target_lqr_pitch_accel_ = 0.0f;
  uint64_t target_lqr_pitch_time_us_ = 0;
  float target_yaw_rate_ref_ = 0.0f;
  float target_yaw_accel_ref_ = 0.0f;
  bool target_initialized_ = false;

  LibXR::EulerAngle<float> euler_;
  Eigen::Matrix<float, 3, 1> gyro_data_ = Eigen::Matrix<float, 3, 1>::Zero();
  bool euler_received_ = false;
  bool gyro_received_ = false;
  uint64_t euler_time_us_ = 0;
  uint64_t gyro_time_us_ = 0;
  LibXR::EulerAngle<float> big_yaw_euler_;
  Eigen::Matrix<float, 3, 1> big_yaw_gyro_ = Eigen::Matrix<float, 3, 1>::Zero();
  bool big_yaw_euler_received_ = false;
  bool big_yaw_gyro_received_ = false;
  uint64_t big_yaw_gyro_time_us_ = 0;
  uint64_t big_yaw_euler_time_us_ = 0;
  Pldx::LifterPosition fold_position_ = Pldx::LifterPosition::MIDDLE;

  float small_yaw_relative_angle_ = 0.0f;
  float pitch_relative_angle_ = 0.0f;
  Motor::Feedback motor_yaw_feedback_{};
  Motor::Feedback motor_syaw_feedback_{};
  Motor::Feedback motor_pit_feedback_{};
  ParentAcceleration yaw_parent_;
  ParentAcceleration pitch_parent_;

  YawDisturbanceStatus yaw_disturbance_;
  LqrStatus lqr_status_;

  bool big_yaw_relaxed_ = false;

  bool ai_gimbal_reference_active_ = false;
  AutoAimYawStatus auto_aim_yaw_;

  float patrol_elapsed_s_ = 0.0f;
  float patrol_yaw_phase_s_ = 0.0f;
  float patrol_relative_ref_ = 0.0f;
  float patrol_sweep_rate_ = 0.0f;
  float patrol_forward_time_s_ = 0.0f;

  IdentifyAxis identify_axes_ = IdentifyAxis::BOTH;

  std::optional<Pldx::LifterPosition> fold_target_;
  std::optional<Pldx::ConfigurationFoldCommand> configuration_fold_;
  uint32_t last_fold_control_revision_ = 0U;
  Motor::Feedback fold_motor_feedback_{};
  bool fold_motor_online_ = false;
  uint16_t yaw_joint_sequence_ = 0U;
  std::optional<float> fold_reference_rad_;
  std::optional<float> fold_hold_rad_;
  Pldx::FoldAction last_fold_action_ = Pldx::FoldAction::RELEASE;
  bool fold_engaged_ = false;

  SimulationPolicy simulation_policy_{};
  CMD& cmd_;
  const Param PARAM;
  ControlState manual_control_;
  ControlState auto_aim_control_;
  YawSmc fold_smc_;
  LibXR::Topic fold_feedback_topic_{
      LibXR::Topic::FindOrCreate<Pldx::LifterFeedback>(
          Pldx::LIFTER_FEEDBACK_TOPIC)};
  LibXR::Topic configuration_feedback_topic_{
      LibXR::Topic::FindOrCreate<Pldx::ConfigurationFeedback>(
          Pldx::CONFIGURATION_FEEDBACK_TOPIC)};

  Motor* motor_yaw_;
  Motor* motor_pit_;
  Motor* motor_syaw_;
  Motor* motor_fold_;
  SystemIdentify system_identify_;
  LibXR::RamFS::File identify_command_{
      LibXR::RamFS::CreateFile("gimbal_id", IdentifyCommand, this)};
  LibXR::RamFS::File lqr_command_{
      LibXR::RamFS::CreateFile("gimbal_lqr", LqrCommand, this)};

  static constexpr float GIMBAL_MAX_SPEED =
      static_cast<float>(LibXR::TWO_PI) * 2.0f;

  LibXR::Event gimbal_event_;
  LibXR::Topic topic_yaw_angle_ =
      LibXR::Topic::CreateTopic<float>("yawmotor_angle");
  LibXR::Topic topic_pit_angle_ =
      LibXR::Topic::CreateTopic<float>("pitchmotor_angle");
  LibXR::Topic topic_syaw_angle_ =
      LibXR::Topic::CreateTopic<float>("syawmotor_angle");
  LibXR::Topic topic_yaw_omega_ =
      LibXR::Topic::CreateTopic<float>("yawmotor_omega");
  LibXR::Topic topic_pit_omega_ =
      LibXR::Topic::CreateTopic<float>("pitchmotor_omega");
  LibXR::Topic topic_syaw_omega_ =
      LibXR::Topic::CreateTopic<float>("syawmotor_omega");
  LibXR::Topic topic_yaw_joint_ =
      LibXR::Topic::CreateTopic<YawJointFeedback>(YAW_JOINT_FEEDBACK_TOPIC);
  LibXR::Topic topic_mode_ = LibXR::Topic::CreateTopic<uint8_t>("gimbal_mode");
  LibXR::Topic topic_vision_task_ =
      LibXR::Topic::CreateTopic<uint8_t>("vision_task");
  LibXR::Topic topic_auto_aim_yaw_ =
      LibXR::Topic::CreateTopic<AutoAimYawStatus>("gimbal_auto_aim_yaw",
                                                  nullptr, true);
  LibXR::Mutex control_mutex_; /* 模式进入动作与控制计算互斥 */
  LibXR::LatestSnapshot<CMD::GimbalCMD> latest_cmd_{CMD::GimbalCMD{}};
  LibXR::Thread thread_;

  struct PatrolPitchReference {
    float position_rad = 0.0f;
    float velocity_rad_s = 0.0f;
    float acceleration_rad_s2 = 0.0f;
  };

  // Rounded-triangle (trapezoidal-velocity) patrol Pitch profile: constant
  // sweep speed across the central elevation band with parabolic turnarounds at
  // +/-amplitude. turn_fraction of each cycle is spent in turnarounds.
  static PatrolPitchReference EvaluatePatrolPitch(float elapsed_s,
                                                 float amplitude_rad,
                                                 float period_s,
                                                 float turn_fraction) {
    const float quarter = 0.25f * period_s;
    const float blend = turn_fraction * quarter;
    const float cruise_rate = amplitude_rad / (quarter - 0.5f * blend);
    const float turn_accel = cruise_rate / blend;
    float phase = std::fmod(elapsed_s, period_s);
    if (phase < 0.0f) phase += period_s;
    if (phase < quarter - blend) {
      return {cruise_rate * phase, cruise_rate, 0.0f};
    }
    if (phase < quarter + blend) {
      const float s = phase - quarter;
      return {amplitude_rad - 0.5f * turn_accel * s * s, -turn_accel * s,
              -turn_accel};
    }
    if (phase < 3.0f * quarter - blend) {
      return {cruise_rate * (2.0f * quarter - phase), -cruise_rate, 0.0f};
    }
    if (phase < 3.0f * quarter + blend) {
      const float s = phase - 3.0f * quarter;
      return {-amplitude_rad + 0.5f * turn_accel * s * s, turn_accel * s,
              turn_accel};
    }
    return {cruise_rate * (phase - period_s), cruise_rate, 0.0f};
  }

  bool HoldCurrentPose() {
    const auto& control =
        ai_gimbal_reference_active_ ? auto_aim_control_ : manual_control_;
    if ((control.syaw_algorithm == Algorithm::LQR_ESO ||
         control.pitch_algorithm == Algorithm::LQR_ESO) &&
        !LqrInputsValid(control, true))
      return false;
    target_world_yaw_ = euler_.Yaw();
    target_world_pitch_ = euler_.Pitch();
    target_lqr_yaw_ = continuous_yaw_;
    target_lqr_yaw_rate_ = target_lqr_yaw_accel_ = 0.0f;
    target_lqr_yaw_time_us_ = last_online_time_;
    target_lqr_pitch_rate_ = target_lqr_pitch_accel_ = 0.0f;
    target_lqr_pitch_time_us_ = last_online_time_;
    lqr_status_.source = ReferenceSource::HOLD;
    return true;
  }

  static float SourceAge(uint64_t now, std::initializer_list<uint64_t> stamps) {
    uint64_t oldest = now;
    for (uint64_t stamp : stamps) {
      if (stamp == 0U || stamp > now)
        return std::numeric_limits<float>::quiet_NaN();
      oldest = std::min(oldest, stamp);
    }
    return static_cast<float>(now - oldest) * 1e-6f;
  }

  static double ShortestYawDelta(double target, double current) {
    double delta = std::remainder(target - current, LibXR::TWO_PI);
    // Match upstream gimbal_angle_near: an exact half-turn chooses positive.
    // A float approximation to pi is not an exact half-turn.
    if (delta <= -LibXR::PI) delta += LibXR::TWO_PI;
    return delta;
  }

  void UpdateContinuousYaw(uint64_t now) {
    if (PARAM.manual.syaw_algorithm != Algorithm::LQR_ESO &&
        PARAM.auto_aim.syaw_algorithm != Algorithm::LQR_ESO)
      return;
    if (!euler_received_ || continuous_yaw_lost_) return;
    const float wrapped = euler_.Yaw();
    if (!std::isfinite(wrapped) || euler_time_us_ == 0U ||
        euler_time_us_ > now ||
        (continuous_yaw_initialized_ &&
         euler_time_us_ < continuous_yaw_time_us_)) {
      if (continuous_yaw_initialized_) continuous_yaw_lost_ = true;
      return;
    }
    if (continuous_yaw_initialized_ &&
        euler_time_us_ == continuous_yaw_time_us_)
      return;
    if (!continuous_yaw_initialized_) {
      const float age = SourceAge(now, {euler_time_us_});
      if (!std::isfinite(age) || age > PARAM.syaw_lqr.feedback_timeout_s)
        return;
      continuous_yaw_ = wrapped;
      target_lqr_yaw_ = continuous_yaw_;
      continuous_yaw_initialized_ = true;
    } else {
      const float age =
          static_cast<float>(euler_time_us_ - continuous_yaw_time_us_) * 1e-6f;
      if (age > PARAM.syaw_lqr.feedback_timeout_s) {
        continuous_yaw_lost_ = true;
        return;
      }
      continuous_yaw_ += ShortestYawDelta(wrapped, last_wrapped_yaw_);
    }
    last_wrapped_yaw_ = wrapped;
    continuous_yaw_time_us_ = euler_time_us_;
  }

  LqrEso::Feedback LqrFeedback(uint64_t now, bool pitch = false) const {
    const auto& motor = pitch ? motor_pit_feedback_ : motor_syaw_feedback_;
    return {
        .position_rad = pitch ? static_cast<float>(euler_.Pitch())
                              : static_cast<float>(continuous_yaw_),
        .velocity_rad_s = pitch ? gyro_data_.y() * std::cos(euler_.Roll()) +
                                      gyro_data_.z() * std::sin(euler_.Roll())
                                : (-gyro_data_.y() * std::sin(euler_.Roll()) +
                                   gyro_data_.z() * std::cos(euler_.Roll())) /
                                      std::cos(euler_.Pitch()),
        .age_s = SourceAge(
            now, {euler_time_us_, gyro_time_us_, motor.received_time_us}),
        .applied_torque_nm = 0.0f,
        .valid =
            euler_received_ && gyro_received_ &&
            (pitch || (continuous_yaw_initialized_ && !continuous_yaw_lost_)) &&
            (pitch ? motor_pit_ : motor_syaw_)->IsOnline() &&
            motor.error_id == 0U,
        .applied_torque_valid = false};
  }

  LqrEso::Feedback LqrYawFeedback(uint64_t now) const {
    auto feedback = LqrFeedback(now);
    if (YawDisturbanceInjecting())
      feedback.age_s =
          SourceAge(now, {euler_time_us_, gyro_time_us_,
                          motor_syaw_feedback_.received_time_us,
                          big_yaw_euler_time_us_, big_yaw_gyro_time_us_});
    return feedback;
  }

  static bool ProjectLqrReference(LqrAxisStatus& status,
                                  const LqrEso::Param& config, float joint_min,
                                  float joint_max, float margin, float joint,
                                  float joint_rate) {
    PitchLqrEso::Param geometry{.control = config,
                                .gravity_cos_nm = 0.0f,
                                .gravity_sin_nm = 0.0f,
                                .joint_min_rad = joint_min,
                                .joint_max_rad = joint_max,
                                .joint_margin_rad = margin,
                                .pitch_enabled = true};
    float low, high;
    if (!PitchLqrEso::ReferenceBounds(geometry, low, high)) return false;
    auto& r = status.reference;
    const auto& f = status.feedback;
    status.measured_joint_rad = joint;
    status.measured_joint_velocity_rad_s = joint_rate;
    status.position_limited = status.outward_velocity_removed =
        status.boundary_holding = false;
    if (!std::isfinite(joint) || !std::isfinite(joint_rate)) {
      status.feedback.valid = false;
      return true;
    }
    if (joint < joint_min || joint > joint_max) return false;
    // Primary invalid inputs are diagnosed by the core, before any transform.
    if (!std::isfinite(r.position_rad) || !std::isfinite(f.position_rad) ||
        !std::isfinite(r.velocity_rad_s) || !std::isfinite(f.velocity_rad_s))
      return true;
    const double origin = static_cast<double>(f.position_rad) - joint;
    float world_low = static_cast<float>(origin + low);
    float world_high = static_cast<float>(origin + high);
    if (static_cast<double>(joint) + world_low - f.position_rad < low)
      world_low =
          std::nextafter(world_low, std::numeric_limits<float>::infinity());
    if (static_cast<double>(joint) + world_high - f.position_rad > high)
      world_high =
          std::nextafter(world_high, -std::numeric_limits<float>::infinity());
    if (world_low > world_high) return false;
    const float requested = r.position_rad;
    r.position_rad = std::clamp(requested, world_low, world_high);
    const double q =
        static_cast<double>(joint) + r.position_rad - f.position_rad;
    const double q_rate =
        static_cast<double>(joint_rate) + r.velocity_rad_s - f.velocity_rad_s;
    status.position_limited = requested != r.position_rad;
    const bool lower = r.position_rad == world_low;
    const bool upper = r.position_rad == world_high;
    if ((lower && q_rate < 0.0) || (upper && q_rate > 0.0)) {
      r.velocity_rad_s = static_cast<float>(
          static_cast<double>(f.velocity_rad_s) - joint_rate);
      const double residual =
          static_cast<double>(joint_rate) + r.velocity_rad_s - f.velocity_rad_s;
      if ((lower && residual < 0.0) || (upper && residual > 0.0))
        r.velocity_rad_s = std::nextafter(
            r.velocity_rad_s, lower ? std::numeric_limits<float>::infinity()
                                    : -std::numeric_limits<float>::infinity());
      status.outward_velocity_removed = true;
    }
    status.boundary_holding =
        (lower && q_rate <= 0.0) || (upper && q_rate >= 0.0);
    if (status.boundary_holding) r.acceleration_rad_s2 = 0.0f;
    status.joint_reference_rad = static_cast<float>(q);
    status.joint_velocity_rad_s = static_cast<float>(
        static_cast<double>(joint_rate) + r.velocity_rad_s - f.velocity_rad_s);
    return q >= low && q <= high;
  }

  void UpdateParentAcceleration(ParentAcceleration& estimate,
                                const LqrAxisParam& model,
                                const LqrEso::Feedback& world,
                                const Motor::Feedback& joint) {
    const float rate = world.velocity_rad_s - joint.omega;
    const uint64_t stamp =
        std::min({euler_time_us_, gyro_time_us_, joint.received_time_us});
    if (!world.valid || !std::isfinite(rate) || !std::isfinite(world.age_s) ||
        world.age_s > model.feedback_timeout_s ||
        !std::isfinite(model.parent_acceleration_filter_tau_s) ||
        model.parent_acceleration_filter_tau_s < 0.0f) {
      estimate = {};
      return;
    }
    if (estimate.initialized && stamp == estimate.sample_us) return;
    if (estimate.initialized && stamp > estimate.sample_us) {
      const float elapsed =
          static_cast<float>(stamp - estimate.sample_us) * 1e-6f;
      if (elapsed <= model.feedback_timeout_s) {
        const float raw = (rate - estimate.rate_rad_s) / elapsed;
        const float gain =
            elapsed / (model.parent_acceleration_filter_tau_s + elapsed);
        estimate.acceleration_rad_s2 +=
            gain * (raw - estimate.acceleration_rad_s2);
        estimate.available = std::isfinite(estimate.acceleration_rad_s2);
      } else {
        estimate.available = false;
        estimate.acceleration_rad_s2 = 0.0f;
      }
    } else {
      estimate.available = false;
      estimate.acceleration_rad_s2 = 0.0f;
    }
    estimate.sample_us = stamp;
    estimate.rate_rad_s = rate;
    estimate.initialized = true;
  }

  static void ApplyParentAcceleration(LqrAxisStatus& status,
                                      const ParentAcceleration& estimate) {
    status.parent_acceleration_available = estimate.available;
    status.parent_rate_rad_s = estimate.rate_rad_s;
    status.parent_acceleration_rad_s2 = estimate.acceleration_rad_s2;
    if (status.boundary_holding)
      status.reference.acceleration_rad_s2 =
          estimate.available ? estimate.acceleration_rad_s2 : 0.0f;
  }

  bool LqrConfigurationValid(const ControlState& control) const {
    if (!std::isfinite(PARAM.lqr_prepare_timeout_s) ||
        PARAM.lqr_prepare_timeout_s <= 0.0f)
      return false;
    if (control.syaw_algorithm == Algorithm::LQR_ESO) {
      if (!std::isfinite(PARAM.syaw_lqr.parent_acceleration_filter_tau_s) ||
          PARAM.syaw_lqr.parent_acceleration_filter_tau_s < 0.0f)
        return false;
      PitchLqrEso::Param geometry{
          .control = control.syaw_lqr.GetParam(),
          .gravity_cos_nm = 0.0f,
          .gravity_sin_nm = 0.0f,
          .joint_min_rad = PARAM.small_yaw_min_rad,
          .joint_max_rad = PARAM.small_yaw_max_rad,
          .joint_margin_rad = PARAM.syaw_lqr.joint_margin_rad,
          .pitch_enabled = true};
      if (!control.syaw_lqr.GetState().initialized ||
          !PitchLqrEso::Validate(geometry))
        return false;
    }
    if (control.pitch_algorithm == Algorithm::LQR_ESO &&
        (!control.pitch_lqr.GetState().initialized ||
         !std::isfinite(PARAM.pitch_lqr.parent_acceleration_filter_tau_s) ||
         PARAM.pitch_lqr.parent_acceleration_filter_tau_s < 0.0f))
      return false;
    return true;
  }

  bool LqrInputsValid(const ControlState& control, bool measured_hold) const {
    if (!motor_yaw_->IsOnline() || motor_yaw_feedback_.error_id != 0U)
      return false;
    const uint64_t now = LibXR::Timebase::GetMicroseconds();
    if (control.syaw_algorithm == Algorithm::LQR_ESO) {
      LqrEso probe(control.syaw_lqr.GetParam());
      LqrAxisStatus check{};
      check.feedback = LqrYawFeedback(now);
      if (measured_hold) {
        // Explicit measured_holdment may establish a new continuous origin.
        check.feedback.position_rad = euler_.Yaw();
        check.feedback.valid = euler_received_ && gyro_received_ &&
                               motor_syaw_->IsOnline() &&
                               motor_syaw_feedback_.error_id == 0U;
      }
      check.reference =
          measured_hold ? LqrEso::Reference{check.feedback.position_rad,
                                            check.feedback.velocity_rad_s, 0.0f,
                                            0.0f, true}
                        : LqrEso::Reference{
                              static_cast<float>(target_lqr_yaw_),
                              target_lqr_yaw_rate_, target_lqr_yaw_accel_,
                              SourceAge(now, {target_lqr_yaw_time_us_}), true};
      if (!ProjectLqrReference(
              check, probe.GetParam(), PARAM.small_yaw_min_rad,
              PARAM.small_yaw_max_rad, PARAM.syaw_lqr.joint_margin_rad,
              small_yaw_relative_angle_, motor_syaw_feedback_.omega) ||
          probe.CalculateWithLoad(
                   check.reference, check.feedback, probe.GetParam().dt_min_s,
                   YawDisturbanceInjecting() ? yaw_disturbance_.candidate_nm
                                             : 0.0f,
                   0.0f)
                  .status != LqrEso::Status::WARMUP)
        return false;
    }
    if (control.pitch_algorithm == Algorithm::LQR_ESO) {
      PitchLqrEso probe(control.pitch_lqr.GetParam());
      LqrAxisStatus check{};
      check.feedback = LqrFeedback(now, true);
      check.reference =
          measured_hold
              ? LqrEso::Reference{check.feedback.position_rad,
                                  check.feedback.velocity_rad_s, 0.0f, 0.0f,
                                  true}
              : LqrEso::Reference{target_world_pitch_, target_lqr_pitch_rate_,
                                  target_lqr_pitch_accel_,
                                  SourceAge(now, {target_lqr_pitch_time_us_}),
                                  true};
      const PitchLqrEso::Pose pose{pitch_relative_angle_,
                                   motor_pit_feedback_.omega, euler_.Pitch(),
                                   check.feedback.age_s, true};
      if (!ProjectLqrReference(
              check, probe.GetParam().control, PARAM.pitch_min_rad,
              PARAM.pitch_max_rad, PARAM.pitch_lqr.joint_margin_rad,
              pitch_relative_angle_, motor_pit_feedback_.omega) ||
          probe.CalculateWithGravity(
                   check.reference, check.feedback, pose,
                   probe.GetParam().control.dt_min_s,
                   -PARAM.pit_lc * std::sin(euler_.Pitch() + PARAM.pit_theta))
                  .control.status != LqrEso::Status::WARMUP)
        return false;
    }
    return true;
  }

  void LatchLqrFault(FaultAxis axis, FaultReason reason,
                     LqrEso::Status status) {
    if (!lqr_status_.fault.latched) {
      lqr_status_.fault = {true,
                           axis,
                           reason,
                           status,
                           last_online_time_,
                           current_mode_,
                           ai_gimbal_reference_active_,
                           lqr_status_.small_yaw,
                           lqr_status_.pitch};
    }
    SetMode(GimbalEvent::SET_MODE_RELAX);
  }

  bool PrepareLqr(ControlState& control, const auto& motor_control) {
    const uint64_t now = last_online_time_;
    const auto active_axis = control.syaw_algorithm == Algorithm::LQR_ESO
                                 ? FaultAxis::SMALL_YAW
                                 : FaultAxis::PITCH;
    if (control.phase == LqrPhase::INACTIVE &&
        !LqrConfigurationValid(control)) {
      const auto invalid_axis =
          control.pitch_algorithm == Algorithm::LQR_ESO &&
                  !control.pitch_lqr.GetState().initialized
              ? FaultAxis::PITCH
              : active_axis;
      LatchLqrFault(invalid_axis, FaultReason::CONFIGURATION,
                    LqrEso::Status::BAD_CONFIG);
      return false;
    }
    if (control.phase == LqrPhase::INACTIVE) {
      control.phase = LqrPhase::PREPARING;
      control.prepare_time_us = now;
    }
    const float elapsed =
        now >= control.prepare_time_us
            ? static_cast<float>(now - control.prepare_time_us) * 1e-6f
            : -1.0f;
    lqr_status_.small_yaw.prepare_elapsed_s =
        lqr_status_.pitch.prepare_elapsed_s = elapsed;
    const bool ready =
        motor_yaw_->IsOnline() && motor_syaw_->IsOnline() &&
        motor_pit_->IsOnline() && motor_yaw_feedback_.state == 1U &&
        motor_yaw_feedback_.error_id == 0U &&
        motor_syaw_feedback_.state == 1U &&
        motor_syaw_feedback_.error_id == 0U &&
        motor_pit_feedback_.state == 1U && motor_pit_feedback_.error_id == 0U;
    if (!ready && control.phase != LqrPhase::PREPARING) {
      LatchLqrFault(active_axis, FaultReason::DRIVE_NOT_READY,
                    LqrEso::Status::BAD_FEEDBACK);
      return false;
    }
    if (control.phase == LqrPhase::PREPARING &&
        control.syaw_algorithm == Algorithm::LQR_ESO && continuous_yaw_lost_) {
      LatchLqrFault(FaultAxis::SMALL_YAW, FaultReason::CONTROLLER,
                    LqrEso::Status::BAD_FEEDBACK);
      return false;
    }
    // A temporary core validates the complete startup snapshot without
    // advancing the real controller or consuming its zero-torque warmup.
    const bool inputs_valid = control.phase != LqrPhase::PREPARING ||
                              (ready && LqrInputsValid(control, false));
    if (control.phase == LqrPhase::PREPARING &&
        (elapsed < 0.0f || elapsed > PARAM.lqr_prepare_timeout_s)) {
      LatchLqrFault(active_axis, FaultReason::PREPARE_TIMEOUT,
                    LqrEso::Status::BAD_TIMING);
      return false;
    }
    if (control.phase == LqrPhase::PREPARING && (!ready || !inputs_valid)) {
      if (motor_yaw_feedback_.state != 1U)
        motor_control(motor_yaw_, motor_yaw_feedback_, {});
      if (motor_syaw_feedback_.state != 1U)
        motor_control(motor_syaw_, motor_syaw_feedback_, {});
      if (motor_pit_feedback_.state != 1U)
        motor_control(motor_pit_, motor_pit_feedback_, {});
      if (control.syaw_algorithm == Algorithm::LQR_ESO)
        lqr_status_.small_yaw.phase = control.phase;
      if (control.pitch_algorithm == Algorithm::LQR_ESO)
        lqr_status_.pitch.phase = control.phase;
      return false;
    }
    if (control.phase == LqrPhase::PREPARING) {
      control.phase = LqrPhase::TIMING;
      control.step_time_us = now;
      if (control.syaw_algorithm == Algorithm::LQR_ESO)
        lqr_status_.small_yaw.phase = control.phase;
      if (control.pitch_algorithm == Algorithm::LQR_ESO)
        lqr_status_.pitch.phase = control.phase;
      return false;
    }
    control.step_dt_s =
        now >= control.step_time_us
            ? static_cast<float>(now - control.step_time_us) * 1e-6f
            : -1.0f;
    control.step_time_us = now;
    return true;
  }

  void PitchLimit(float& target_pit, float now_eulr_angle,
                  float now_motor_angle, float motor_max, float motor_min,
                  float sign) {
    if (motor_max == 0.0f && motor_min == 0.0f) {
      return;
    }
    const LibXR::CycleValue<float> cycle_motor_min(motor_min);
    const LibXR::CycleValue<float> cycle_motor_max(motor_max);
    const float pitch_bound_0 =
        now_eulr_angle + (cycle_motor_min - now_motor_angle) / sign;
    const float pitch_bound_1 =
        now_eulr_angle + (cycle_motor_max - now_motor_angle) / sign;
    target_pit = std::clamp(target_pit, std::min(pitch_bound_0, pitch_bound_1),
                            std::max(pitch_bound_0, pitch_bound_1));
  }

  void UpdateYawDisturbance() {
    auto& estimate = yaw_disturbance_;
    const auto& config = PARAM.yaw_disturbance;
    if (big_yaw_gyro_received_ && big_yaw_euler_received_ &&
        (!estimate.sample_initialized ||
         big_yaw_gyro_time_us_ > estimate.sample_time_us)) {
      const float omega =
          (big_yaw_gyro_.y() * std::sin(big_yaw_euler_.Roll()) +
           big_yaw_gyro_.z() * std::cos(big_yaw_euler_.Roll())) /
          std::cos(big_yaw_euler_.Pitch());
      if (estimate.sample_initialized) {
        estimate.sample_dt_s =
            (LibXR::MicrosecondTimestamp(big_yaw_gyro_time_us_) -
             LibXR::MicrosecondTimestamp(estimate.sample_time_us))
                .ToSecondf();
        estimate.previous_omega_rad_s = estimate.omega_rad_s;
        estimate.alpha_raw_rad_s2 =
            (omega - estimate.previous_omega_rad_s) / estimate.sample_dt_s;
        const float gain =
            estimate.sample_dt_s /
            (config.filter_time_constant_s + estimate.sample_dt_s);
        estimate.alpha_filtered_rad_s2 +=
            gain * (estimate.alpha_raw_rad_s2 - estimate.alpha_filtered_rad_s2);
        estimate.acceleration_ready = true;
      }
      estimate.omega_rad_s = omega;
      estimate.sample_time_us = big_yaw_gyro_time_us_;
      estimate.sample_initialized = true;
    }
    estimate.cad_angle_rad = config.small_yaw_sign * small_yaw_relative_angle_ +
                             config.small_yaw_offset_rad;
    const float sin_q = std::sin(estimate.cad_angle_rad);
    const float cos_q = std::cos(estimate.cad_angle_rad);
    estimate.tau_alpha_nm = (config.a_kg_m2 * cos_q - config.b_kg_m2 * sin_q) *
                            estimate.alpha_filtered_rad_s2;
    estimate.tau_omega_nm = (config.a_kg_m2 * sin_q + config.b_kg_m2 * cos_q) *
                            estimate.omega_rad_s * estimate.omega_rad_s;
    estimate.candidate_nm =
        config.small_yaw_sign * (estimate.tau_alpha_nm + estimate.tau_omega_nm);
  }

  bool Solve(float& pit_output, float& yaw_output, float target_pit_angle,
             const LibXR::CycleValue<float>& target_yaw_angle, float dt) {
    auto& control =
        ai_gimbal_reference_active_ ? auto_aim_control_ : manual_control_;
    if (control.pitch_algorithm == Algorithm::LQR_ESO) {
      auto& status = lqr_status_.pitch;
      status.dt_s = control.step_dt_s;
      status.reference_time_us = target_lqr_pitch_time_us_;
      status.feedback = LqrFeedback(last_online_time_, true);
      status.requested = {
          target_world_pitch_, target_lqr_pitch_rate_, target_lqr_pitch_accel_,
          SourceAge(last_online_time_, {target_lqr_pitch_time_us_}), true};
      status.reference = status.requested;
      status.previous_load_nm = control.pitch_lqr.GetState().last_gravity_nm;
      status.current_load_nm =
          -PARAM.pit_lc * std::sin(euler_.Pitch() + PARAM.pit_theta);
      if (!ProjectLqrReference(
              status, control.pitch_lqr.GetParam().control, PARAM.pitch_min_rad,
              PARAM.pitch_max_rad, PARAM.pitch_lqr.joint_margin_rad,
              pitch_relative_angle_, motor_pit_feedback_.omega)) {
        status.output = {};
        status.output.status = LqrEso::Status::POSITION_LIMIT;
      } else {
        ApplyParentAcceleration(status, pitch_parent_);
        const PitchLqrEso::Pose pose{pitch_relative_angle_,
                                     motor_pit_feedback_.omega, euler_.Pitch(),
                                     status.feedback.age_s, true};
        status.output =
            control.pitch_lqr
                .CalculateWithGravity(status.reference, status.feedback, pose,
                                      status.dt_s, status.current_load_nm)
                .control;
      }
      if (status.output.status != LqrEso::Status::OK &&
          status.output.status != LqrEso::Status::WARMUP) {
        LatchLqrFault(FaultAxis::PITCH, FaultReason::CONTROLLER,
                      status.output.status);
        return false;
      }
      status.phase = status.output.status == LqrEso::Status::WARMUP
                         ? LqrPhase::WARMUP
                         : LqrPhase::RUNNING;
      control.phase = status.phase;
      pit_output = status.output.torque_nm;
    } else {
      pit_output = SolveLegacyPitch(control, target_pit_angle, dt);
    }
    if (control.syaw_algorithm == Algorithm::LQR_ESO) {
      auto& status = lqr_status_.small_yaw;
      status.dt_s = control.step_dt_s;
      status.reference_time_us = target_lqr_yaw_time_us_;
      status.feedback = LqrYawFeedback(last_online_time_);
      status.requested = {
          static_cast<float>(target_lqr_yaw_), target_lqr_yaw_rate_,
          target_lqr_yaw_accel_,
          SourceAge(last_online_time_, {target_lqr_yaw_time_us_}), true};
      status.reference = status.requested;
      status.current_load_nm = YawDisturbanceLoad();
      status.previous_load_nm = control.previous_load_nm;

      if (!ProjectLqrReference(
              status, control.syaw_lqr.GetParam(), PARAM.small_yaw_min_rad,
              PARAM.small_yaw_max_rad, PARAM.syaw_lqr.joint_margin_rad,
              small_yaw_relative_angle_, motor_syaw_feedback_.omega)) {
        status.output =
            control.syaw_lqr.LatchFault(LqrEso::Status::POSITION_LIMIT);
      } else {
        ApplyParentAcceleration(status, yaw_parent_);
        status.output = control.syaw_lqr.CalculateWithLoad(
            status.reference, status.feedback, status.dt_s,
            status.current_load_nm, status.previous_load_nm);
      }
      if (status.output.status != LqrEso::Status::OK &&
          status.output.status != LqrEso::Status::WARMUP) {
        LatchLqrFault(FaultAxis::SMALL_YAW, FaultReason::CONTROLLER,
                      status.output.status);
        return false;
      }
      status.phase = status.output.status == LqrEso::Status::WARMUP
                         ? LqrPhase::WARMUP
                         : LqrPhase::RUNNING;
      control.phase = status.phase;
      yaw_output = status.output.torque_nm;
      yaw_disturbance_.command_nm = yaw_output;
    } else {
      yaw_output = SolveLegacyYaw(control, target_yaw_angle);
    }
    return true;
  }

  float SolveLegacyPitch(ControlState& control, float target_pit_angle,
                         float dt) {
    const float measured_pitch_rate = gyro_data_.y();
    const bool pitch_feedforward_active =
        !waiting_mode_event_ && target_pit_angle == target_world_pitch_ &&
        (ai_gimbal_reference_active_ ||
         current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL);
    const float pitch_rate_feedforward =
        pitch_feedforward_active
            ? (ai_gimbal_reference_active_ ? cmd_data_.pit_dot
                                           : target_lqr_pitch_rate_)
            : 0.0f;
    const float pitch_position_speed = control.pid_pit_angle.Calculate(
        target_pit_angle, euler_.Pitch(), measured_pitch_rate, dt);
    const float pitch_speed_ref = pitch_position_speed + pitch_rate_feedforward;
    float pitch_position_accel =
        control.pitch_reference_primed
            ? (pitch_position_speed - control.last_pitch_position_speed) / dt
            : 0.0f;
    if (simulation_policy_.pitch_position_accel_limit_rad_s2 > 0.0f)
      pitch_position_accel = std::clamp(pitch_position_accel,
          -simulation_policy_.pitch_position_accel_limit_rad_s2, simulation_policy_.pitch_position_accel_limit_rad_s2);
    const float pitch_accel_ref =
        pitch_position_accel +
        (pitch_feedforward_active
             ? (ai_gimbal_reference_active_ ? cmd_data_.pit_ddot
                                            : target_lqr_pitch_accel_)
             : 0.0f);
    control.pid_pit_omega.SetFeedForward(
        PARAM.j_pit * pitch_accel_ref -
        PARAM.pit_lc * std::sin(euler_.Pitch() + PARAM.pit_theta));
    const float output = control.pid_pit_omega.Calculate(
        pitch_speed_ref, measured_pitch_rate, dt);
    control.last_pitch_position_speed = pitch_position_speed;
    control.pitch_reference_primed = true;
    return output;
  }

  bool YawDisturbanceInjecting() const {
    return yaw_disturbance_enabled_ && yaw_disturbance_.acceleration_ready &&
           fold_position_ == Pldx::LifterPosition::TOP &&
           (current_mode_ == GimbalEvent::SET_MODE_COMMON ||
            current_mode_ == GimbalEvent::SET_VISION_AUTO_AIM ||
            (simulation_policy_.disturbance_during_patrol &&
             current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL));
  }

  float YawDisturbanceLoad() {
    yaw_disturbance_.injecting = YawDisturbanceInjecting();
    yaw_disturbance_.input_nm =
        yaw_disturbance_.injecting ? yaw_disturbance_.candidate_nm : 0.0f;
    return yaw_disturbance_.input_nm;
  }

  float SolveLegacyYaw(ControlState& control,
                       const LibXR::CycleValue<float>& target_yaw_angle) {
    YawDisturbanceLoad();
    const float output = control.syaw_smc.Calculate(
        {.theta_rad = target_yaw_angle,
         .omega_rad_s = target_yaw_rate_ref_,
         .alpha_rad_s2 = target_yaw_accel_ref_},
        {.theta_rad = euler_.Yaw(),
         // ThreadFunc reverses application Pitch and gyro.y. Undo the latter
         // for the ZYX yaw derivative; gyro.z alone loses yaw rate when
         // pitched.
         .omega_rad_s = current_mode_ == GimbalEvent::SET_MODE_AUTOPATROL
                            ? (-gyro_data_.y() * std::sin(euler_.Roll()) +
                               gyro_data_.z() * std::cos(euler_.Roll())) /
                                  std::cos(euler_.Pitch())
                            : gyro_data_.z()},
        PARAM.j_syaw, yaw_disturbance_.input_nm);
    yaw_disturbance_.command_nm = output;
    return output;
  }

  SystemIdentify::Sensors IdentifySensors() const {
    const uint64_t now = LibXR::Timebase::GetMicroseconds();
    const float max_age_us = PARAM.system_identify.max_step_s * 1e6f;
    const auto fresh = [now, max_age_us](uint64_t stamp) {
      return std::isfinite(max_age_us) && max_age_us > 0.0f && now >= stamp &&
             static_cast<double>(now - stamp) <= max_age_us;
    };
    return {.yaw_omega_rad_s = gyro_data_.z(),
            .pit_omega_rad_s = gyro_data_.y(),
            .yaw_angle_rad = small_yaw_relative_angle_,
            .pit_angle_rad = pitch_relative_angle_,
            .yaw_world_rad = euler_.Yaw(),
            .pit_world_rad = euler_.Pitch(),
            .roll_rad = euler_.Roll(),
            .yaw_motor_online = motor_syaw_->IsOnline(),
            .pit_motor_online = motor_pit_->IsOnline(),
            .yaw_motor_ready = motor_syaw_feedback_.state == 1U &&
                               motor_syaw_feedback_.error_id == 0U,
            .pit_motor_ready = motor_pit_feedback_.state == 1U &&
                               motor_pit_feedback_.error_id == 0U,
            .feedback_valid = euler_received_ && gyro_received_ &&
                              gyro_data_.allFinite() && fresh(euler_time_us_) &&
                              fresh(gyro_time_us_) &&
                              fresh(motor_syaw_feedback_.received_time_us) &&
                              fresh(motor_pit_feedback_.received_time_us),
            .rc_online = cmd_.Online()};
  }

  void ControlIdentify(const auto& motor_control) {
    const auto sensors = IdentifySensors();
    system_identify_.Update(sensors, dt_);
    if (!system_identify_.IsActive()) {
      SetMode(GimbalEvent::SET_MODE_RELAX);
      return;
    }
    float pitch = 0.0f, yaw = 0.0f;
    float target_pitch = target_world_pitch_;
    PitchLimit(target_pitch, euler_.Pitch(), pitch_relative_angle_,
               PARAM.pitch_max_rad, PARAM.pitch_min_rad, 1.0f);
    // Identification always uses the original holding controllers. Runtime
    // algorithm selection must never put PRBS excitation into LQR history.
    pitch = SolveLegacyPitch(manual_control_, target_pitch, dt_);
    yaw = SolveLegacyYaw(manual_control_, target_world_yaw_);
    const auto axis = system_identify_.GetActiveAxis();
    const float yaw_limit =
        PARAM.syaw_torque_limit_nm.value_or(PARAM.yaw_torque_limit_nm);
    const float pitch_limit = PARAM.manual.pid_pit_omega.out_limit;
    if (axis == SystemIdentify::ActiveAxis::YAW)
      yaw = system_identify_.Apply(yaw, 0.0f, sensors);
    else if (axis == SystemIdentify::ActiveAxis::PITCH)
      pitch = system_identify_.Apply(
          pitch, -PARAM.pit_lc * std::sin(euler_.Pitch() + PARAM.pit_theta),
          sensors);
    if (!std::isfinite(yaw) || !std::isfinite(pitch)) {
      system_identify_.Abort(IdentifyAbort::INVALID_FEEDBACK);
    }
    if (!system_identify_.IsActive()) {
      SetMode(GimbalEvent::SET_MODE_RELAX);
      return;
    }
    yaw = std::clamp(yaw, -yaw_limit, yaw_limit);
    pitch = std::clamp(pitch, -pitch_limit, pitch_limit);
    yaw_disturbance_.command_nm = yaw;
    if (!big_yaw_relaxed_) {
      motor_yaw_->Relax();
      big_yaw_relaxed_ = true;
    }
    const bool yaw_submitted =
        motor_control(motor_syaw_, motor_syaw_feedback_,
                      Motor::MotorCmd{.mode = Motor::ControlMode::MODE_TORQUE,
                                      .torque = yaw});
    const bool pitch_submitted =
        motor_control(motor_pit_, motor_pit_feedback_,
                      Motor::MotorCmd{.mode = Motor::ControlMode::MODE_TORQUE,
                                      .torque = pitch});
    if (axis == SystemIdentify::ActiveAxis::YAW)
      system_identify_.RecordCommand(yaw, yaw_submitted);
    else if (axis == SystemIdentify::ActiveAxis::PITCH)
      system_identify_.RecordCommand(pitch, pitch_submitted);
  }

  static void PrintIdentifyReport(const SystemIdentify::Report& r,
                                  bool details) {
    LibXR::STDIO::Printf<
        "gimbal_id schema=1 source=d056b38b1ba081f670e4613a33d6e598510e2b24 "
        "torque=submitted_command_Nm\r\n">();
    LibXR::STDIO::Printf<
        "run=%u axes=%u state=%u abort=%u elapsed_s=%.6f "
        "reference_yaw_rad=%.6f reference_pitch_rad=%.6f\r\n">(
        r.run_id, static_cast<unsigned>(r.axes), static_cast<unsigned>(r.state),
        static_cast<unsigned>(r.abort_reason), r.elapsed_s, r.yaw_reference_rad,
        r.pit_reference_rad);
    if (!details) return;
    LibXR::STDIO::Printf<
        "pose roll_rad=%.6f yaw_encoder_rad=%.6f pitch_encoder_rad=%.6f\r\n">(
        r.roll_rad, r.yaw_encoder_rad, r.pit_encoder_rad);
    LibXR::STDIO::Printf<
        "config window_s=%.6f cycles=%u ramp=%u arm_cycles=%u arm_rate=%.6f "
        "max_step_s=%.6f delay_s=%.6f settle_s=%.6f timeout_s=%.6f\r\n">(
        r.config.window_s, r.config.prbs_cycles, r.config.ramp_clocks,
        r.config.arm_hold_cycles, r.config.arm_rate_max_rad_s,
        r.config.max_step_s, r.config.arming_delay_s, r.config.settle_time_s,
        r.config.axis_timeout_s);
    LibXR::STDIO::Printf<
        "config amp_min_nm=%.6f amp_yaw_nm=%.6f amp_pitch_nm=%.6f "
        "reserve_nm=%.6f omega_yaw=%.6f omega_pitch=%.6f pitch_margin_rad=%.6f "
        "sign_eps=%.6f\r\n">(
        r.config.prbs_amp_min_nm, r.config.prbs_amp_yaw_nm,
        r.config.prbs_amp_pit_nm, r.config.loop_reaction_reserve_nm,
        r.config.omega_abort_yaw, r.config.omega_abort_pit,
        r.config.pit_angle_margin_rad, r.config.sign_eps_rad_s);
    LibXR::STDIO::Printf<
        "gates J=(%.6f,%.6f) B=(%.6f,%.6f) coherence=%.6f VAF=%.6f "
        "sat_frac=%.6f windows=%u\r\n">(
        r.config.j_min_kg_m2, r.config.j_max_kg_m2, r.config.b_min_nm_s_rad,
        r.config.b_max_nm_s_rad, r.config.coherence_min,
        r.config.vaf_min_percent, r.config.sat_frac_max,
        r.config.min_fit_windows);
    LibXR::STDIO::Printf<
        "limits yaw_nm=%.6f pitch_nm=%.6f yaw_rad=(%.6f,%.6f) "
        "pitch_rad=(%.6f,%.6f)\r\n">(
        r.limits.yaw_torque_nm, r.limits.pit_torque_nm, r.limits.yaw_min_rad,
        r.limits.yaw_max_rad, r.limits.pit_min_rad, r.limits.pit_max_rad);
    const auto print_axis = [](const char* name,
                               const SystemIdentify::AxisResult& a) {
      LibXR::STDIO::Printf<
          "axis=%s attempted=%u completed=%u valid=%u fail=%u J=%.9f B=%.9f "
          "bias_Nm=%.9f C_reference_Nm=%.9f\r\n">(
          name, static_cast<unsigned>(a.attempted),
          static_cast<unsigned>(a.completed), static_cast<unsigned>(a.valid),
          a.fail_reason, a.j, a.b, a.bias_nm, a.coulomb_reference_nm);
      LibXR::STDIO::Printf<
          "fit_candidate J=%.9f B=%.9f bias_Nm=%.9f start_deg=(%.6f,%.6f) "
          "abort_deg=(%.6f,%.6f) yaw_travel_deg=%.6f\r\n">(
          a.j_candidate, a.b_candidate, a.bias_candidate_nm,
          a.config.start_min_deg, a.config.start_max_deg,
          a.config.abort_min_deg, a.config.abort_max_deg,
          a.config.yaw_travel_max_deg);
      LibXR::STDIO::Printf<
          "VAF=%.6f VAF4=%.6f frf_error_pct=%.6f coherence=%.6f "
          "gyro_scale=%.6f gyro_corr=%.6f windows=%u sat_pct=%u segments=%u "
          "peak_lag=%u\r\n">(a.vaf_percent, a.vaf_c4_percent,
                             a.frf_match_error_pct, a.coherence_mean,
                             a.gyro_scale, a.gyro_corr, a.fit_windows,
                             a.saturation_percent, a.segments, a.peak_lag);
      LibXR::STDIO::Printf<"windows total=%u saturated=%u\r\n">(
          a.all_windows, a.saturated_windows);
      LibXR::STDIO::Printf<
          "PRBS amplitude_Nm=%.6f mean_Nm=%.6f rms_Nm=%.6f nonparam_J=%.9f "
          "nonparam_B=%.9f\r\n">(a.prbs_amplitude_nm, a.prbs_mean_nm,
                                 a.prbs_rms_nm, a.nonparam_j, a.nonparam_b);
      LibXR::STDIO::Printf<
          "FRF,Hz,real,imag,magnitude,phase_deg,coherence\r\n">();
      for (size_t i = 0; i < NONPARAM_NUM_FREQS; ++i)
        LibXR::STDIO::Printf<"FRF,%.6f,%.9f,%.9f,%.9f,%.6f,%.6f\r\n">(
            a.frequency_hz[i], a.frf_real[i], a.frf_imag[i], a.frf_magnitude[i],
            a.frf_phase_deg[i], a.coherence[i]);
      for (size_t i = 0; i < NONPARAM_MAX_LAG; ++i)
        LibXR::STDIO::Printf<"IR,%u,%.9f\r\n">(static_cast<unsigned>(i),
                                               a.impulse_response[i]);
    };
    print_axis("small_yaw", r.yaw);
    print_axis("pitch", r.pitch);
  }

  void SetMode(GimbalEvent event) {
    if (lqr_status_.fault.latched && event != GimbalEvent::SET_MODE_RELAX)
      return;
    if (event == GimbalEvent::SET_MODE_AUTOPATROL &&
        (cmd_data_.control_mode != CMD::Mode::CMD_AUTO_CTRL ||
         !PARAM.patrol.big_yaw_euler_topic_name ||
         !PARAM.patrol.big_yaw_gyro_topic_name ||
         !std::isfinite(PARAM.patrol.big_yaw_period_s) ||
         PARAM.patrol.big_yaw_period_s <= 0.0f ||
         !std::isfinite(PARAM.patrol.small_yaw_amplitude_rad) ||
         PARAM.patrol.small_yaw_amplitude_rad <= 0.0f ||
         !std::isfinite(PARAM.patrol.small_yaw_period_s) ||
         PARAM.patrol.small_yaw_period_s <= 0.0f ||
         !std::isfinite(PARAM.patrol.pitch_amplitude_rad) ||
         !std::isfinite(PARAM.patrol.pitch_period_s) ||
         PARAM.patrol.pitch_period_s <= 0.0f ||
         !std::isfinite(PARAM.patrol.pitch_turn_fraction) ||
         PARAM.patrol.pitch_turn_fraction <= 0.0f ||
         PARAM.patrol.pitch_turn_fraction > 1.0f)) {
      return;
    }
    if (current_mode_ == GimbalEvent::SET_MODE_IDENTIFY &&
        event != GimbalEvent::SET_MODE_IDENTIFY &&
        system_identify_.IsActive()) {
      system_identify_.Abort(IdentifyAbort::EXTERNAL_EVENT);
      event = GimbalEvent::SET_MODE_RELAX;
    }
    if (event == current_mode_) return;
    if (event == GimbalEvent::SET_MODE_IDENTIFY) {
      const SystemIdentify::Limits limits{
          .yaw_torque_nm =
              PARAM.syaw_torque_limit_nm.value_or(PARAM.yaw_torque_limit_nm),
          .pit_torque_nm = PARAM.manual.pid_pit_omega.out_limit,
          .yaw_min_rad = PARAM.small_yaw_min_rad,
          .yaw_max_rad = PARAM.small_yaw_max_rad,
          .pit_min_rad = PARAM.pitch_min_rad,
          .pit_max_rad = PARAM.pitch_max_rad};
      if (!system_identify_.Begin(limits, identify_axes_, IdentifySensors()))
        return;
    }
    current_mode_ = event;
    lqr_status_.small_yaw.phase = lqr_status_.pitch.phase = LqrPhase::INACTIVE;
    target_big_yaw_reference_rad_.reset();
    auto_aim_yaw_ = {};
    topic_auto_aim_yaw_.Publish(auto_aim_yaw_);

    uint8_t vision_task = 0U;
    switch (event) {
      case GimbalEvent::SET_MODE_RELAX:
        if (!big_yaw_relaxed_) {
          motor_yaw_->Disable();
          big_yaw_relaxed_ = true;
        }
        motor_pit_->Disable();
        motor_syaw_->Disable();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_world_pitch_ = 0.0f;
        target_world_yaw_ = 0.0f;
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        target_initialized_ = false;
        break;
      case GimbalEvent::SET_MODE_COMMON:
      case GimbalEvent::SET_VISION_IDLE:
      default:
        target_world_pitch_ = euler_.Pitch();
        target_world_yaw_ = euler_.Yaw();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        target_initialized_ = false;
        break;
      case GimbalEvent::SET_MODE_AUTOPATROL:
        patrol_elapsed_s_ = 0.0f;
        ai_gimbal_reference_active_ = false;
        target_world_pitch_ = 0.0f;
        target_world_yaw_ = euler_.Yaw();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        target_initialized_ = false;
        break;
      case GimbalEvent::SET_MODE_IDENTIFY:
        target_world_pitch_ = euler_.Pitch();
        target_world_yaw_ = euler_.Yaw();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        ai_gimbal_reference_active_ = false;
        waiting_mode_event_ = false;
        target_initialized_ = true;
        break;
      case GimbalEvent::SET_VISION_AUTO_AIM:
        target_world_pitch_ = euler_.Pitch();
        target_world_yaw_ = euler_.Yaw();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        target_initialized_ = false;
        vision_task = 1U;
        break;
      case GimbalEvent::SET_VISION_SMALL_BUFF:
        target_world_pitch_ = euler_.Pitch();
        target_world_yaw_ = euler_.Yaw();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        target_initialized_ = false;
        vision_task = 2U;
        break;
      case GimbalEvent::SET_VISION_BIG_BUFF:
        target_world_pitch_ = euler_.Pitch();
        target_world_yaw_ = euler_.Yaw();
        manual_control_.Reset();
        auto_aim_control_.Reset();
        target_yaw_rate_ref_ = 0.0f;
        target_yaw_accel_ref_ = 0.0f;
        target_initialized_ = false;
        vision_task = 3U;
        break;
    }
    topic_vision_task_.Publish(vision_task);
  }
};
