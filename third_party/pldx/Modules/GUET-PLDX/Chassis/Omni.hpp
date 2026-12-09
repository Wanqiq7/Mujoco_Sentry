#pragma once

// clang-format off
/* MODULE MANIFEST */
// clang-format on

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>

#include "CMD.hpp"
#include "Motor.hpp"
#include "PowerControl.hpp"
#include "Referee.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "timebase.hpp"
#include "transform.hpp"

namespace Pldx::ChassisControl {
// Shape the world-frame translation request with a vector acceleration bound.
// Kept with the shared motion code so host adapters do not grow a second policy.
inline std::array<double, 2> ShapeTranslation(std::array<double, 2> current,
    std::array<double, 2> target, double acceleration, double deceleration, double dt) {
  const double dx=target[0]-current[0], dy=target[1]-current[1];
  const double distance=std::hypot(dx,dy);
  if(distance<=1e-12)return target;
  const bool accelerating=target[0]*current[0]+target[1]*current[1]>=0 &&
      std::hypot(target[0],target[1])>=std::hypot(current[0],current[1]);
  const double step=(accelerating?acceleration:deceleration)*dt;
  const double scale=std::min(1.,step/distance);
  return {current[0]+dx*scale,current[1]+dy*scale};
}

enum class Mode : uint8_t {
  RELAX = 0U,
  INDEPENDENT = 1U,
  ROTOR = 2U,
  FOLLOW = 3U,
  NAVIGATION = 4U,
  ROTOR_VARIABLE = 5U,
  NAVIGATION_ROTOR = 6U,
  HOLE = 7U,
};

/** 完整控制快照中的运动请求到本地底盘模式的映射。 */
inline Mode MotionMode(CMD::ChassisMotion motion) {
  switch (motion) {
    case CMD::ChassisMotion::FOLLOW:
      return Mode::FOLLOW;
    case CMD::ChassisMotion::ROTOR:
      return Mode::ROTOR;
    case CMD::ChassisMotion::NAVIGATION:
      return Mode::NAVIGATION;
    case CMD::ChassisMotion::NAVIGATION_ROTOR:
      return Mode::NAVIGATION_ROTOR;
    default:
      return Mode::RELAX;
  }
}

struct ConfigurationInput {
  Mode request = Mode::RELAX;
  Mode actual_mode = Mode::RELAX;
  LifterPosition position = LifterPosition::MIDDLE;
  float yaw_rad = 0.0F;
  bool feedback_valid = false;
  uint64_t yaw_sample_us = 0U;
  bool folded_request = false;
};

struct ConfigurationOutput {
  Mode mode = Mode::RELAX;
  FoldAction fold = FoldAction::HOLD;
  bool folded = false;
};

class ConfigurationControl {
 public:
  ConfigurationOutput Step(const ConfigurationInput& input) {
    const bool supported_request = input.request == Mode::FOLLOW ||
                                   input.request == Mode::ROTOR ||
                                   input.request == Mode::ROTOR_VARIABLE;
    if (!input.feedback_valid || !std::isfinite(input.yaw_rad) ||
        input.yaw_sample_us == 0U || !supported_request) {
      Reset();
      return {};
    }

    if (input.folded_request || input.position != LifterPosition::TOP) {
      rotor_allowed_ = false;
      const bool aligned = IsSettled(input, Mode::HOLE, HOLE_ANGLE_RAD);
      if (input.folded_request) {
        return {Mode::HOLE, aligned ? FoldAction::BOTTOM : FoldAction::HOLD,
                aligned && input.position == LifterPosition::BOTTOM};
      }
      return {Mode::HOLE, aligned ? FoldAction::TOP : FoldAction::HOLD};
    }

    if (input.request == Mode::FOLLOW || !rotor_allowed_) {
      rotor_allowed_ = IsSettled(input, Mode::FOLLOW, 0.0F);
    }
    return {rotor_allowed_ ? input.request : Mode::FOLLOW, FoldAction::TOP};
  }

  void Reset() { *this = {}; }

 private:
  static constexpr float HOLE_ANGLE_RAD = std::numbers::pi_v<float> / 4.0F;
  static constexpr float ALIGNMENT_TOLERANCE_RAD = 0.05F;
  static constexpr uint64_t ALIGNMENT_SETTLE_US = 50'000U;

  bool IsSettled(const ConfigurationInput& input, Mode mode, float target_rad) {
    const float error = std::remainder(input.yaw_rad - target_rad,
                                       2.0F * std::numbers::pi_v<float>);
    if (input.actual_mode != mode ||
        std::abs(error) > ALIGNMENT_TOLERANCE_RAD) {
      alignment_mode_ = Mode::RELAX;
      return false;
    }
    if (alignment_mode_ != mode || input.yaw_sample_us < last_yaw_sample_us_ ||
        input.yaw_sample_us - last_yaw_sample_us_ > ALIGNMENT_SETTLE_US) {
      alignment_mode_ = mode;
      alignment_since_us_ = input.yaw_sample_us;
    }
    last_yaw_sample_us_ = input.yaw_sample_us;
    return input.yaw_sample_us - alignment_since_us_ >= ALIGNMENT_SETTLE_US;
  }

  Mode alignment_mode_ = Mode::RELAX;
  uint64_t alignment_since_us_ = 0U;
  uint64_t last_yaw_sample_us_ = 0U;
  bool rotor_allowed_ = false;
};

inline void MapManualHoleVelocity(CMD::ChassisCMD& command,
                                  float max_speed_mps) {
  constexpr float COS_45 = std::numbers::sqrt2_v<float> / 2.0F;
  const float SCALE = max_speed_mps * COS_45;
  const float RIGHT = command.vx;
  const float FORWARD = command.vy;
  command.vx = SCALE * (RIGHT + FORWARD);
  command.vy = SCALE * (FORWARD - RIGHT);
  command.wz = 0.0F;
}

enum class ChassisMotionMode : uint8_t { NON_ROTOR, ROTOR };

struct ChassisMotionState {
  float yaw_rate_rad_s = 0.0F;
  bool yaw_rate_valid = false;
  bool online = false;
  ChassisMotionMode mode = ChassisMotionMode::NON_ROTOR;
};

struct VariableRotorConfig {
  float omega_min_rad_s = 5.0F;
  float omega_max_rad_s = 11.0F;
  float min_step_rad_s = 2.5F;
  float max_accel_rad_s2 = 8.0F;
  float dwell_min_s = 0.25F;
  float dwell_max_s = 0.85F;
  float direction = -1.0F;
};

/**
 * @brief 同向非周期变速小陀螺角速度发生器。
 * @details 采用随机目标角速度、随机驻留时长与半余弦 C1 平滑过渡，
 *          使过渡段起止角加速度为零且峰值角加速度受 max_accel_rad_s2 约束。
 */
class VariableRotorProfile {
 public:
  void Reset(float measured_wz_rad_s, uint32_t seed,
             const VariableRotorConfig& raw_config, float max_yaw_rate) {
    const auto cfg = Sanitize(raw_config, max_yaw_rate);
    rng_state_ = MixSeed(seed);
    const float signed_measured =
        std::isfinite(measured_wz_rad_s) ? measured_wz_rad_s * cfg.sign : 0.0F;
    current_mag_ = std::clamp(signed_measured, 0.0F, cfg.omega_max);
    active_ = true;
    StartTransition(PickNextTarget(current_mag_, cfg), cfg);
  }

  void Deactivate() { active_ = false; }

  bool IsActive() const { return active_; }

  float Step(float dt_s, const VariableRotorConfig& raw_config,
             float max_yaw_rate) {
    const auto cfg = Sanitize(raw_config, max_yaw_rate);
    if (!active_) {
      Reset(0.0F, rng_state_, raw_config, max_yaw_rate);
    }
    if (!std::isfinite(dt_s) || dt_s <= 0.0F) {
      return cfg.sign * std::clamp(current_mag_, 0.0F, cfg.omega_max);
    }

    float remaining_dt = dt_s;
    for (int iter = 0; iter < 8 && remaining_dt > 0.0F; ++iter) {
      if (transitioning_) {
        transition_elapsed_s_ += remaining_dt;
        if (transition_elapsed_s_ >= transition_duration_s_) {
          remaining_dt = transition_elapsed_s_ - transition_duration_s_;
          current_mag_ = target_mag_;
          transitioning_ = false;
          dwell_remaining_s_ = SampleDwell(cfg);
          if (dwell_remaining_s_ <= 0.0F && cfg.max_accel <= 0.0F) {
            break;
          }
        } else {
          const float u = transition_elapsed_s_ / transition_duration_s_;
          current_mag_ =
              start_mag_ +
              (target_mag_ - start_mag_) * 0.5F *
                  (1.0F - std::cos(std::numbers::pi_v<float> * u));
          remaining_dt = 0.0F;
        }
      } else {
        if (remaining_dt >= dwell_remaining_s_) {
          remaining_dt -= dwell_remaining_s_;
          dwell_remaining_s_ = 0.0F;
          StartTransition(PickNextTarget(current_mag_, cfg), cfg);
          if (!transitioning_ && dwell_remaining_s_ <= 0.0F) {
            break;
          }
        } else {
          dwell_remaining_s_ -= remaining_dt;
          remaining_dt = 0.0F;
        }
      }
    }
    current_mag_ = std::clamp(current_mag_, 0.0F, cfg.omega_max);
    return cfg.sign * current_mag_;
  }

  bool IsTransitioning() const { return transitioning_; }
  float TransitionProgress() const { return transition_duration_s_ > 0.0f ? std::clamp(transition_elapsed_s_ / transition_duration_s_, 0.0f, 1.0f) : 1.0f; }

 private:
  struct SanitizedConfig {
    float omega_min = 0.0F;
    float omega_max = 0.0F;
    float min_step = 0.0F;
    float max_accel = 0.0F;
    float dwell_min = 0.0F;
    float dwell_max = 0.0F;
    float sign = -1.0F;
  };

  static float FinitePositiveOrZero(float v) {
    return (std::isfinite(v) && v > 0.0F) ? v : 0.0F;
  }

  static SanitizedConfig Sanitize(const VariableRotorConfig& raw,
                                  float max_yaw_rate) {
    const float limit = FinitePositiveOrZero(max_yaw_rate);
    const float omega_min =
        std::clamp(FinitePositiveOrZero(raw.omega_min_rad_s), 0.0F, limit);
    const float omega_max =
        std::clamp(FinitePositiveOrZero(raw.omega_max_rad_s), omega_min, limit);
    const float span = omega_max - omega_min;
    const float min_step =
        std::clamp(FinitePositiveOrZero(raw.min_step_rad_s), 0.0F, 0.5F * span);
    const float max_accel = FinitePositiveOrZero(raw.max_accel_rad_s2);
    const float dwell_min = FinitePositiveOrZero(raw.dwell_min_s);
    const float dwell_max =
        std::max(dwell_min, FinitePositiveOrZero(raw.dwell_max_s));
    const float sign =
        (std::isfinite(raw.direction) && raw.direction >= 0.0F) ? 1.0F : -1.0F;
    return {omega_min, omega_max, min_step, max_accel,
            dwell_min, dwell_max, sign};
  }

  static uint32_t MixSeed(uint32_t seed) {
    uint32_t x = seed ^ 0x9E3779B9U;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    return x != 0U ? x : 0x6D2B79F5U;
  }

  float NextUnitFloat() {
    uint32_t x = rng_state_ != 0U ? rng_state_ : 0x6D2B79F5U;
    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    rng_state_ = x;
    return static_cast<float>(x >> 8U) * (1.0F / 16777216.0F);
  }

  float PickNextTarget(float from, const SanitizedConfig& cfg) {
    if (cfg.omega_max <= cfg.omega_min) {
      return cfg.omega_min;
    }
    const float low_end = std::min(cfg.omega_max, from - cfg.min_step);
    const float low_len = std::max(0.0F, low_end - cfg.omega_min);
    const float high_start = std::max(cfg.omega_min, from + cfg.min_step);
    const float high_len = std::max(0.0F, cfg.omega_max - high_start);
    const float total_len = low_len + high_len;
    if (total_len <= 1e-6F) {
      return cfg.omega_min + NextUnitFloat() * (cfg.omega_max - cfg.omega_min);
    }
    const float sample = NextUnitFloat() * total_len;
    if (sample < low_len) {
      return cfg.omega_min + sample;
    }
    return high_start + (sample - low_len);
  }

  float SampleDwell(const SanitizedConfig& cfg) {
    return cfg.dwell_min + NextUnitFloat() * (cfg.dwell_max - cfg.dwell_min);
  }

  void StartTransition(float next_target, const SanitizedConfig& cfg) {
    start_mag_ = current_mag_;
    target_mag_ = std::clamp(next_target, cfg.omega_min, cfg.omega_max);
    const float delta = std::fabs(target_mag_ - start_mag_);
    transition_elapsed_s_ = 0.0F;
    if (cfg.max_accel > 0.0F && delta > 1e-6F) {
      transition_duration_s_ =
          (std::numbers::pi_v<float> * delta) / (2.0F * cfg.max_accel);
      transitioning_ = true;
    } else {
      current_mag_ = target_mag_;
      transition_duration_s_ = 0.0F;
      transitioning_ = false;
      dwell_remaining_s_ = SampleDwell(cfg);
    }
  }

  uint32_t rng_state_ = 0x6D2B79F5U;
  float current_mag_ = 0.0F;
  float start_mag_ = 0.0F;
  float target_mag_ = 0.0F;
  float transition_elapsed_s_ = 0.0F;
  float transition_duration_s_ = 0.0F;
  float dwell_remaining_s_ = 0.0F;
  bool active_ = false;
  bool transitioning_ = false;
};

}  // namespace Pldx::ChassisControl

#define M3508_NM_TO_LSB_RATIO 52437.5f /* 3508 转子扭矩到电机控制值的比例 */

#define OMNI_MOTOR_MAX_OMEGA 52 /* 全向轮输出轴最大角速度 rad/s */

#define OMNI_CHASSIS_MAX_POWER 100 /* 裁判系统离线时的默认功率上限 W */

template <typename ChassisType>
class Chassis;

class Omni {
 public:
  struct ChassisParam {
    float wheel_radius = 0.0f;
    float wheel_to_center = 0.0f;
    float reduction_ratio = 0.0f;
    float wheel_resistance = 0.0f; /* Wheel-side resistance torque, N*m. */
    float error_compensation =
        0.0f; /* Full-compensation wheel speed, rad/s; zero disables ramping. */
    float mass_kg = 0.0f;
    float length = 0.0f;
    float width = 0.0f;
    float rotor_speed_scale =
        1.0f; /* 旋转模式转速缩放比例，降低可给平移留出更多功率 */
    float rotor_omega_min_scale = 0.55f; /* 功率受限时旋转最小转速比例 */
    float rotor_buffer_low_j = 35.0f;   /* 缓冲能量低阈值 J */
    float rotor_buffer_high_j = 70.0f;  /* 缓冲能量高阈值 J */
    float rotor_scale_lpf_alpha = 0.2f; /* 动态缩放一阶低通系数 */
    /* 底盘前馈限幅；0 关闭对应分量。 */
    float ff_max_force_n = 0.0f;
    float ff_max_torque_nm = 0.0f;
    /* 变速小陀螺参数（仅 ROTOR_VARIABLE 使用） */
    float variable_rotor_omega_min_rad_s = 5.0f;
    float variable_rotor_omega_max_rad_s = 11.0f;
    float variable_rotor_min_step_rad_s = 2.5f;
    float variable_rotor_max_accel_rad_s2 = 8.0f;
    float variable_rotor_dwell_min_s = 0.25f;
    float variable_rotor_dwell_max_s = 0.85f;
    float variable_rotor_direction = -1.0f;
  };

  struct ChassisVelocity {
    float vx_mps;
    float vy_mps;
    float wz_rad_s;
  };

  using ChassisMode = Pldx::ChassisControl::Mode;

  /**
   * @brief 构造函数，初始化全向轮底盘控制对象
   * @param cmd 控制命令引用
   * @param motor_wheel_0 第0个驱动轮电机指针
   * @param motor_wheel_1 第1个驱动轮电机指针
   * @param motor_wheel_2 第2个驱动轮电机指针
   * @param motor_wheel_3 第3个驱动轮电机指针
   * @param motor_steer_0 第0个舵向电机指针（本底盘未使用）
   * @param motor_steer_1 第1个舵向电机指针（本底盘未使用）
   * @param motor_steer_2 第2个舵向电机指针（本底盘未使用）
   * @param motor_steer_3 第3个舵向电机指针（本底盘未使用）
   * @param task_stack_depth 控制线程栈深度
   * @param chassis_param 全向轮底盘参数
   * @param pid_follow 跟随控制PID参数
   * @param pid_velocity_x X方向速度PID参数
   * @param pid_velocity_y Y方向速度PID参数
   * @param pid_omega 角速度PID参数
   * @param pid_wheel_omega_0 轮子0角速度PID参数
   * @param pid_wheel_omega_1 轮子1角速度PID参数
   * @param pid_wheel_omega_2 轮子2角速度PID参数
   * @param pid_wheel_omega_3 轮子3角速度PID参数
   * @param pid_steer_angle_0 舵机0角度PID参数（本底盘未使用）
   * @param pid_steer_angle_1 舵机1角度PID参数（本底盘未使用）
   * @param pid_steer_angle_2 舵机2角度PID参数（本底盘未使用）
   * @param pid_steer_angle_3 舵机3角度PID参数（本底盘未使用）
   */
  Omni(Motor* motor_wheel_0, Motor* motor_wheel_1, Motor* motor_wheel_2,
       Motor* motor_wheel_3, Motor* motor_steer_0, Motor* motor_steer_1,
       Motor* motor_steer_2, Motor* motor_steer_3, CMD* cmd,
       PowerControl* power_control, Referee* referee, uint32_t task_stack_depth,
       ChassisParam chassis_param, LibXR::PID<float>::Param pid_follow,
       LibXR::PID<float>::Param pid_velocity_x,
       LibXR::PID<float>::Param pid_velocity_y,
       LibXR::PID<float>::Param pid_omega,
       LibXR::PID<float>::Param pid_wheel_speed_0,
       LibXR::PID<float>::Param pid_wheel_speed_1,
       LibXR::PID<float>::Param pid_wheel_speed_2,
       LibXR::PID<float>::Param pid_wheel_speed_3,
       LibXR::PID<float>::Param pid_steer_angle_0,
       LibXR::PID<float>::Param pid_steer_angle_1,
       LibXR::PID<float>::Param pid_steer_angle_2,
       LibXR::PID<float>::Param pid_steer_angle_3,
       LibXR::PID<float>::Param pid_steer_speed_0,
       LibXR::PID<float>::Param pid_steer_speed_1,
       LibXR::PID<float>::Param pid_steer_speed_2,
       LibXR::PID<float>::Param pid_steer_speed_3,
       LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH,
       ChassisTopicNames topic_names = {})
      : PARAM(chassis_param),
        /* 电机布局：
         *  wheel0   ▲ y  wheel3
         *      ↙    │     ↖
         *           │
         *  ─────────┼────────▶x
         *           │
         *      ↘    │     ↗
         *  wheel1   │    wheel2 */
        wheel_{.motor = {motor_wheel_0, motor_wheel_1, motor_wheel_2,
                         motor_wheel_3}},
        pid_follow_(pid_follow),
        pid_velocity_x_(pid_velocity_x),
        pid_velocity_y_(pid_velocity_y),
        pid_omega_(pid_omega),
        pid_wheel_speed_{pid_wheel_speed_0, pid_wheel_speed_1,
                         pid_wheel_speed_2, pid_wheel_speed_3},
        power_control_(power_control),
        referee_suber_(LibXR::Topic::FindOrCreate<Referee::ChassisPack>(
            topic_names.chassis_ref)),
        chassis_euler_suber_(
            LibXR::Topic::FindOrCreate<LibXR::EulerAngle<float>>(
                topic_names.gimbal_euler)),
        chassis_quaternion_suber_(
            LibXR::Topic::FindOrCreate<LibXR::Quaternion<float>>(
                topic_names.chassis_quaternion)) {
    UNUSED(motor_steer_0);
    UNUSED(cmd);
    UNUSED(motor_steer_1);
    UNUSED(motor_steer_2);
    UNUSED(motor_steer_3);
    UNUSED(pid_steer_speed_0);
    UNUSED(pid_steer_speed_1);
    UNUSED(pid_steer_speed_2);
    UNUSED(pid_steer_speed_3);
    UNUSED(pid_steer_angle_0);
    UNUSED(pid_steer_angle_1);
    UNUSED(pid_steer_angle_2);
    UNUSED(pid_steer_angle_3);

    for (int i = 0; i < 4; i++) {
      wheel_.command[i].mode = Motor::ControlMode::MODE_TORQUE;
      wheel_.command[i].reduction_ratio = chassis_param.reduction_ratio;
      wheel_.command[i].torque = 0.0f;
      wheel_.command[i].position = 0.0f;
      wheel_.command[i].velocity = 0.0f;
      wheel_.command[i].kp = 0.0f;
      wheel_.command[i].kd = 0.0f;
    }

    auto control_topic =
        LibXR::Topic::FindOrCreate<CMD::ChassisControl>("control_state");
    auto control_callback = LibXR::Topic::Callback::Create(
        [](bool, Omni* self, const CMD::ChassisControl& control) {
          LibXR::Mutex::LockGuard guard(self->mutex_);
          if (self->local_control_.control_revision !=
              control.control_revision) {
            self->configuration_control_.Reset();
          }
          self->local_control_ = control;
          self->last_cmd_time_ = LibXR::Timebase::GetMicroseconds();
          if (!control.rc_online) {
            self->configuration_control_.Reset();
            self->cmd_data_ = {};
            self->SetModeLocked(ChassisMode::RELAX);
          }
        },
        this);
    LibXR::Topic(control_topic).RegisterCallback(control_callback);
    referee_suber_.StartWaiting();
    chassis_euler_suber_.StartWaiting();
    chassis_quaternion_suber_.StartWaiting();
    yawmotor_angle_suber_.StartWaiting();
    gyro_suber_.StartWaiting();
    fold_suber_.StartWaiting();
    thread_.Create(this, ThreadFunction, "OmniChassisThread", task_stack_depth,
                   thread_priority);
    UNUSED(referee);
  }

  /**
   * @brief 全向轮底盘控制线程函数
   * @param omni Omni对象指针
   * @details 控制线程主循环，负责接收控制指令、执行运动学解算和动力学控制输出
   */
  static void ThreadFunction(Omni* omni) {
    omni->mutex_.Lock();

    omni->last_online_time_ = LibXR::Timebase::GetMicroseconds();
    auto last_time = LibXR::Timebase::GetMilliseconds();
    omni->mutex_.Unlock();

    while (true) {
      const auto cycle_start = LibXR::Timebase::GetMicroseconds();
      /* 取数只碰订阅者私有数据，放在锁外，避免与 topic 内部同步形成嵌套锁 */
      if (omni->gyro_suber_.Available()) {
        omni->chassis_gyro_ = omni->gyro_suber_.GetData();
        omni->gyro_time_us_ = uint64_t(omni->gyro_suber_.GetTimestamp());
        omni->gyro_suber_.StartWaiting();
      }
      if (omni->fold_suber_.Available()) {
        omni->configuration_feedback_ = omni->fold_suber_.GetData();
        omni->configuration_time_us_ =
            uint64_t(omni->fold_suber_.GetTimestamp());
        omni->fold_suber_.StartWaiting();
      }

      if (omni->referee_suber_.Available()) {
        omni->referee_chassis_pack_ = omni->referee_suber_.GetData();
        omni->referee_suber_.StartWaiting();
      }

      if (omni->chassis_euler_suber_.Available()) {
        omni->motion_.euler = omni->chassis_euler_suber_.GetData();
        omni->euler_time_us_ =
            uint64_t(omni->chassis_euler_suber_.GetTimestamp());
        omni->chassis_euler_suber_.StartWaiting();
      }

      if (omni->chassis_quaternion_suber_.Available()) {
        omni->motion_.quaternion = omni->chassis_quaternion_suber_.GetData();
        omni->quaternion_time_us_ =
            uint64_t(omni->chassis_quaternion_suber_.GetTimestamp());
        omni->chassis_quaternion_suber_.StartWaiting();
      }

      if (omni->yawmotor_angle_suber_.Available()) {
        omni->motion_.yawmotor_angle = omni->yawmotor_angle_suber_.GetData();
        omni->yawmotor_angle_suber_.StartWaiting();
      }

      /* 锁只保护与其他上下文共享的状态机与 PID：算完即解锁 */
      omni->mutex_.Lock();
      omni->Update();
      // A publisher can run after cycle_start but before this lock is taken.
      omni->ProcessLocalControl(uint64_t(LibXR::Timebase::GetMicroseconds()));
      omni->UpdateCMD();
      omni->SelfResolution();
      omni->InverseKinematicsSolution();
      omni->DynamicInverseSolution();
      omni->CalculateMotorCurrent();
      omni->PowerControlUpdate();
      omni->OutputToDynamics();
      auto fold_command = omni->fold_command_;
      bool folded = omni->configuration_folded_;
      uint32_t mode = static_cast<uint32_t>(omni->chassis_event_);
      omni->mutex_.Unlock();
      omni->fold_command_topic_.Publish(fold_command);
      omni->folded_topic_.Publish(folded);
      omni->mode_topic_.Publish(mode);
      omni->PublishFeedback(uint64_t(LibXR::Timebase::GetMicroseconds()));

      omni->timing_.cycle_time_us =
          (LibXR::Timebase::GetMicroseconds() - cycle_start).ToMicrosecond();
      omni->timing_.max_cycle_time_us = std::max(
          omni->timing_.max_cycle_time_us, omni->timing_.cycle_time_us);
      const auto now = LibXR::Timebase::GetMilliseconds();
      const uint32_t elapsed_ms = (now - last_time).ToMillisecond();
      if (elapsed_ms >= CONTROL_PERIOD_MS &&
          elapsed_ms < std::numeric_limits<uint32_t>::max() / 2U) {
        ++omni->timing_.overrun_count;
        omni->timing_.missed_periods += elapsed_ms / CONTROL_PERIOD_MS;
        last_time = now;
      }
      omni->thread_.SleepUntil(last_time, CONTROL_PERIOD_MS);
    }
  }

  /**
   * @brief 更新电机状态
   * @details 获取当前时间戳并更新所有驱动轮电机的状态
   */
  void Update() {
    auto now = LibXR::Timebase::GetMicroseconds();
    dt_ = (now - last_online_time_).ToSecondf();
    last_online_time_ = now;

    for (int i = 0; i < 4; i++) {
      const bool WHEEL_UPDATE_OK =
          wheel_.motor[i]->Update() == LibXR::ErrorCode::OK;
      wheel_.feedback[i] = wheel_.motor[i]->GetFeedback();
      wheel_.online[i] = WHEEL_UPDATE_OK && wheel_.feedback[i].state != 0U;
    }
  }

  /** @brief 在互斥保护下读取实际模式。 */
  ChassisMode GetMode() {
    LibXR::Mutex::LockGuard lock(mutex_);
    return chassis_event_;
  }

  /** @brief 轮速正解算的车体系实测速度快照（与 setpoint
   * 同轴同号），供本地反馈发布。 */
  struct MeasuredState {
    ChassisVelocity velocity{};
    bool wheel_online[4]{};
    ChassisMode mode = ChassisMode::RELAX;
    CMD::ChassisCMD command{};
    LibXR::MicrosecondTimestamp sample_time_us = 0; /* 0 表示尚未解算 */
  };

  MeasuredState GetMeasuredState() {
    LibXR::Mutex::LockGuard lock(mutex_);
    MeasuredState state{};
    state.velocity = motion_.measured;
    for (int i = 0; i < 4; i++) {
      state.wheel_online[i] = wheel_.online[i];
    }
    state.mode = chassis_event_;
    state.command = cmd_data_;
    state.sample_time_us = measured_time_us_;
    return state;
  }

  // Explicit host/bench policy; absent on production instances. Commands still
  // pass through CMD freshness/online arbitration and all motor output stages.
  struct SimulationPolicy {
    bool enabled = false;
    bool power_clipping = false;
    bool slope_compensation = true;
    float torque_limit_nm = 4.93f;
    float force_limit_n = 0;
    float yaw_torque_limit_nm = 0;
    float derate_start_rad_s = 45.0f;
    float speed_limit_rad_s = 52.0f;
    uint32_t rotor_seed = 1U;
    bool variable_rotor = false;
  };
  void SetSimulationPolicy(const SimulationPolicy& policy) {
    LibXR::Mutex::LockGuard lock(mutex_);
    simulation_policy_ = policy;
  }

  struct Diagnostics {
    ChassisVelocity setpoint{};
    std::array<float,4> force{},omega{},torque{};
    std::array<float,2> slope_force{};
    std::array<float,4> slope_torque{};
    float slope_gain = 0;
    bool rotor_transition = false;
    float rotor_progress = 0;
    bool power_limited = false;
    bool force_saturated = false, yaw_torque_saturated = false;
  };
  Diagnostics GetDiagnostics() {
    LibXR::Mutex::LockGuard lock(mutex_);
    Diagnostics result;result.setpoint=motion_.setpoint;
    for(int i=0;i<4;++i){result.force[i]=output_.force_setpoint[i];result.omega[i]=output_.omega_setpoint[i];result.torque[i]=output_.torque_output[i];}
    result.slope_force=FeedForward();
    const float forward=result.slope_force[0], left=result.slope_force[1];
    const float fx=-left;
    const float fy=forward;
    result.slope_torque={(-SQRT2*fx-SQRT2*fy)*PARAM.wheel_radius/4,
      (SQRT2*fx-SQRT2*fy)*PARAM.wheel_radius/4,
      (SQRT2*fx+SQRT2*fy)*PARAM.wheel_radius/4,
      (-SQRT2*fx+SQRT2*fy)*PARAM.wheel_radius/4};
    const Eigen::Vector3f up=motion_.quaternion.normalized().conjugate()*Eigen::Vector3f::UnitZ();
    const float gravity=PARAM.mass_kg*9.81f*up.head<2>().norm();
    result.slope_gain=gravity>1e-8f?std::hypot(forward,left)/gravity:0;
    result.rotor_transition=variable_rotor_.IsTransitioning();
    result.rotor_progress=variable_rotor_.TransitionProgress();result.power_limited=power_.limited.is_power_limited;
    result.force_saturated=output_.force_saturated;
    result.yaw_torque_saturated=output_.yaw_torque_saturated;
    return result;
  }
  void ResetSimulationState() {
    LibXR::Mutex::LockGuard lock(mutex_);
    cmd_data_={};local_control_={};motion_={};output_={};power_={};
    configuration_feedback_={};configuration_control_.Reset();variable_rotor_={};
    gyro_time_us_=euler_time_us_=quaternion_time_us_=configuration_time_us_=last_feedback_us_=0;
    fold_command_={};configuration_folded_=false;timing_={};
    measured_time_us_=last_cmd_time_=0;dt_=0;
    last_online_time_=LibXR::Timebase::GetMicroseconds();
    SetModeLocked(ChassisMode::RELAX);LostCtrl();
  }

  /**
   * @brief 设置底盘瞬时模式；下一控制周期仍以完整 CMD 快照为准。
   * @param mode 要设置的新模式
   */
  void SetMode(uint32_t mode) {
    LibXR::Mutex::LockGuard lock(mutex_);
    SetModeLocked(static_cast<ChassisMode>(mode));
  }

 private:
  void ProcessLocalControl(uint64_t now_us) {
    using namespace Pldx::ChassisControl;
    const auto& control = local_control_;
    const bool fresh = control.rc_online && uint64_t(last_cmd_time_) != 0U &&
                       now_us >= uint64_t(last_cmd_time_) &&
                       now_us - uint64_t(last_cmd_time_) <= COMMAND_TIMEOUT_US;
    const bool navigation =
        control.source == CMD::ControlSource::CTRL_SOURCE_AI;
    const auto motion =
        navigation ? control.navigation_motion : control.remote_motion;
    const bool valid_motion =
        navigation ? (motion == CMD::ChassisMotion::NAVIGATION ||
                      motion == CMD::ChassisMotion::NAVIGATION_ROTOR)
                   : (control.source == CMD::ControlSource::CTRL_SOURCE_RC &&
                      (motion == CMD::ChassisMotion::RELAX ||
                       motion == CMD::ChassisMotion::FOLLOW ||
                       motion == CMD::ChassisMotion::ROTOR));
    auto mode = fresh && valid_motion &&
                        control.remote_motion != CMD::ChassisMotion::RELAX
                    ? MotionMode(motion)
                    : Mode::RELAX;
    if (fresh && navigation && mode != Mode::RELAX &&
        simulation_policy_.enabled && simulation_policy_.variable_rotor)
      mode = Mode::ROTOR_VARIABLE;
    fold_command_ = {.action = Pldx::FoldAction::HOLD,
                     .stamp_ms = static_cast<uint32_t>(now_us / 1000U),
                     .control_revision = control.control_revision};
    configuration_folded_ = false;
    if (fresh && !navigation) {
      const auto& feedback = configuration_feedback_;
      const bool valid =
          feedback.fold_valid && feedback.yaw_valid &&
          feedback.fold_sample_us != 0U && feedback.yaw_sample_us != 0U &&
          configuration_time_us_ != 0U && now_us >= configuration_time_us_ &&
          now_us - configuration_time_us_ <= COMMAND_TIMEOUT_US &&
          uint64_t(measured_time_us_) != 0U &&
          now_us >= uint64_t(measured_time_us_) &&
          now_us - uint64_t(measured_time_us_) <= COMMAND_TIMEOUT_US;
      const auto output = configuration_control_.Step(
          {.request = mode,
           .actual_mode = chassis_event_,
           .position = feedback.position,
           .yaw_rad = feedback.yaw_rad,
           .feedback_valid = valid,
           .yaw_sample_us = feedback.yaw_sample_us,
           .folded_request = control.folded_request});
      mode = output.mode;
      fold_command_.action = output.fold;
      configuration_folded_ = output.folded;
    } else {
      configuration_control_.Reset();
    }
    cmd_data_ = control.command;
    if (mode == Mode::HOLE) {
      MapManualHoleVelocity(cmd_data_,
                            PARAM.wheel_radius * OMNI_MOTOR_MAX_OMEGA);
    }
    if (mode == Mode::RELAX) cmd_data_ = {};
    if (chassis_event_ != mode) SetModeLocked(mode);
  }

  void PublishFeedback(uint64_t now_us) {
    using namespace Pldx::ChassisControl;
    if (now_us - last_feedback_us_ < FEEDBACK_PERIOD_US) return;
    last_feedback_us_ = now_us;
    const auto state = GetMeasuredState();
    const auto sample_us = uint64_t(state.sample_time_us);
    const bool valid = sample_us != 0U && now_us >= sample_us &&
                       now_us - sample_us <= MEASUREMENT_TIMEOUT_US;
    const bool gyro_valid = gyro_time_us_ != 0U && now_us >= gyro_time_us_ &&
                            now_us - gyro_time_us_ <= COMMAND_TIMEOUT_US &&
                            std::isfinite(chassis_gyro_.z());
    ChassisMotionState motion_state{
        .yaw_rate_rad_s = gyro_valid ? chassis_gyro_.z() : 0.0F,
        .yaw_rate_valid = gyro_valid,
        .online = valid,
        .mode = state.mode == Mode::ROTOR ||
                        state.mode == Mode::ROTOR_VARIABLE ||
                        state.mode == Mode::NAVIGATION_ROTOR
                    ? ChassisMotionMode::ROTOR
                    : ChassisMotionMode::NON_ROTOR};
    motion_state_topic_.Publish(motion_state);
    bool yaw_valid = euler_time_us_ != 0U && now_us >= euler_time_us_ &&
                     now_us - euler_time_us_ <= COMMAND_TIMEOUT_US &&
                     std::isfinite(motion_.euler.Yaw());
    float yaw = yaw_valid ? motion_.euler.Yaw() : 0.0F;
    yaw_topic_.Publish(yaw);
    yaw_valid_topic_.Publish(yaw_valid);
    const auto power = power_control_ ? power_control_->GetPowerControlData()
                                      : PowerControlData{};
    bool capacitor_valid =
        power.supercap_online && std::isfinite(power.cap_energy_normalized);
    uint8_t capacity =
        capacitor_valid
            ? static_cast<uint8_t>(std::lround(
                  std::clamp(power.cap_energy_normalized, 0.0F, 1.0F) * 100.0F))
            : 255U;
    capacitor_topic_.Publish(capacity);
    capacitor_valid_topic_.Publish(capacitor_valid);
  }

  void SetModeLocked(ChassisMode mode) {
    const ChassisMode previous = chassis_event_;
    chassis_event_ = mode;
    if (mode == ChassisMode::ROTOR_VARIABLE) {
      if (previous != ChassisMode::ROTOR_VARIABLE ||
          !variable_rotor_.IsActive()) {
        const float max_yaw_rate =
            PARAM.wheel_to_center > 0.0f
                ? (PARAM.wheel_radius * static_cast<float>(OMNI_MOTOR_MAX_OMEGA) /
                   PARAM.wheel_to_center)
                : 0.0f;
        const auto now_us = uint64_t(LibXR::Timebase::GetMicroseconds());
        const uint32_t seed =
            simulation_policy_.enabled ? simulation_policy_.rotor_seed :
            static_cast<uint32_t>(now_us ^ (now_us >> 32U));
        variable_rotor_.Reset(motion_.measured.wz_rad_s, seed,
                              MakeVariableRotorConfig(), max_yaw_rate);
      }
    } else {
      variable_rotor_.Deactivate();
    }
    pid_omega_.Reset();
    pid_velocity_x_.Reset();
    pid_velocity_y_.Reset();
    pid_follow_.Reset();
    for (int i = 0; i < 4; i++) {
      pid_wheel_speed_[i].Reset();
    }
  }

  Pldx::ChassisControl::VariableRotorConfig MakeVariableRotorConfig() const {
    return {
        .omega_min_rad_s = PARAM.variable_rotor_omega_min_rad_s,
        .omega_max_rad_s = PARAM.variable_rotor_omega_max_rad_s,
        .min_step_rad_s = PARAM.variable_rotor_min_step_rad_s,
        .max_accel_rad_s2 = PARAM.variable_rotor_max_accel_rad_s2,
        .dwell_min_s = PARAM.variable_rotor_dwell_min_s,
        .dwell_max_s = PARAM.variable_rotor_dwell_max_s,
        .direction = PARAM.variable_rotor_direction,
    };
  }

 public:
  /**
   * @brief 更新底盘控制指令状态
   * @details 从CMD获取底盘控制指令，并转换为目标速度
   */
  void UpdateCMD() {
    const float max_v =
        PARAM.wheel_radius * static_cast<float>(OMNI_MOTOR_MAX_OMEGA);

    /* 先生成目标角速度 */
    switch (chassis_event_) {
      case ChassisMode::RELAX:
        motion_.setpoint.wz_rad_s = 0.0f;
        break;

      case ChassisMode::INDEPENDENT:
        motion_.setpoint.wz_rad_s =
            max_v * cmd_data_.wz / PARAM.wheel_to_center;
        break;

      case ChassisMode::ROTOR:
        motion_.setpoint.wz_rad_s =
            -static_cast<float>(max_v / PARAM.wheel_to_center);
        break;

      case ChassisMode::ROTOR_VARIABLE: {
        const float max_yaw_rate =
            PARAM.wheel_to_center > 0.0f ? (max_v / PARAM.wheel_to_center)
                                         : 0.0f;
        motion_.setpoint.wz_rad_s =
            variable_rotor_.Step(dt_, MakeVariableRotorConfig(), max_yaw_rate);
      } break;

      case ChassisMode::NAVIGATION_ROTOR: {
        const float max_yaw_rate = max_v / PARAM.wheel_to_center;
        motion_.setpoint.wz_rad_s =
            std::clamp(cmd_data_.wz, -max_yaw_rate, max_yaw_rate);
      } break;

        /* 正方向跟随云台 */
      case ChassisMode::FOLLOW:
      case ChassisMode::HOLE:
        motion_.setpoint.wz_rad_s =
            -pid_follow_.Calculate(chassis_event_ == ChassisMode::HOLE
                                       ? static_cast<float>(LibXR::PI) / 4.0f
                                       : 0.0f,
                                   motion_.yawmotor_angle, dt_);
        break;

      case ChassisMode::NAVIGATION:
        motion_.setpoint.wz_rad_s = cmd_data_.wz;
        break;

      default:
        break;
    }

    /* 再生成目标平移速度 */
    switch (chassis_event_) {
      case ChassisMode::RELAX:
        motion_.setpoint.vx_mps = 0.0f;
        motion_.setpoint.vy_mps = 0.0f;
        break;
      case ChassisMode::ROTOR:
      case ChassisMode::ROTOR_VARIABLE:
      case ChassisMode::FOLLOW: {
        if (simulation_policy_.enabled && chassis_event_ == ChassisMode::ROTOR_VARIABLE) {
          motion_.setpoint.vx_mps = cmd_data_.vx;
          motion_.setpoint.vy_mps = cmd_data_.vy;
          break;
        }
        float beta = motion_.yawmotor_angle;
        float cos_beta = cosf(beta);
        float sin_beta = sinf(beta);
        motion_.setpoint.vx_mps =
            (cos_beta * cmd_data_.vx * max_v - sin_beta * cmd_data_.vy * max_v);
        motion_.setpoint.vy_mps =
            (sin_beta * cmd_data_.vx * max_v + cos_beta * cmd_data_.vy * max_v);
      } break;
      case ChassisMode::INDEPENDENT: {
        /* 独立模式用菱形限幅适配摇杆边界 */
        float s = fabsf(cmd_data_.vx) + fabsf(cmd_data_.vy);
        float k = (s <= 1.0f) ? max_v : (max_v / s);
        motion_.setpoint.vx_mps = SQRT2 * k * cmd_data_.vx;
        motion_.setpoint.vy_mps = SQRT2 * k * cmd_data_.vy;
      } break;
      case ChassisMode::NAVIGATION:
      case ChassisMode::NAVIGATION_ROTOR:
      case ChassisMode::HOLE:
        motion_.setpoint.vx_mps = cmd_data_.vx;
        motion_.setpoint.vy_mps = cmd_data_.vy;
        break;
      default:
        break;
    }

    /* 旋转模式按平移输入和功率状态动态压低转速 */
    float rotor_translation_scale = 1.0f;
    if (chassis_event_ == ChassisMode::ROTOR ||
        chassis_event_ == ChassisMode::ROTOR_VARIABLE ||
        chassis_event_ == ChassisMode::NAVIGATION_ROTOR) {
      float translation_magnitude =
          sqrtf(motion_.setpoint.vx_mps * motion_.setpoint.vx_mps +
                motion_.setpoint.vy_mps * motion_.setpoint.vy_mps);
      float translation_ratio = 0.0f;
      if (max_v > 1e-3f) {
        translation_ratio =
            std::clamp(translation_magnitude / max_v, 0.0f, 1.0f);
      }
      rotor_translation_scale =
          1.0f - (1.0f - PARAM.rotor_speed_scale) * translation_ratio;
      motion_.setpoint.wz_rad_s *=
          rotor_translation_scale * motion_.rotor_dynamic_scale;
    }
  }

  /**
   * @brief 按平面重力投影的模长平滑启用，两轴共用同一个增益。
   * @param tilt_sine 平面重力投影的模长，等于底盘倾角正弦的绝对值
   * @param full_compensation 达到完整补偿的正弦阈值，须为正数
   * @return 0..1 的平滑增益；保持投影方向，零点和阈值处一阶连续
   */
  static float SmoothSlopeGain(float tilt_sine, float full_compensation) {
    const float U = std::clamp(tilt_sine / full_compensation, 0.0f, 1.0f);
    return U * U * (3.0f - 2.0f * U);
  }

  /* Calculate wheel-side resistance compensation torque in N*m. */
  float ResistanceTorque(float target_omega) const {
    constexpr float RESISTANCE_EPSILON = 1e-6f;
    if (PARAM.wheel_resistance <= RESISTANCE_EPSILON ||
        fabsf(target_omega) <= RESISTANCE_EPSILON) {
      return 0.0f;
    }

    if (PARAM.error_compensation > RESISTANCE_EPSILON) {
      return PARAM.wheel_resistance *
             std::clamp(target_omega / PARAM.error_compensation, -1.0f, 1.0f);
    }

    return copysignf(PARAM.wheel_resistance, target_omega);
  }

  /**
   * @brief 计算车体系坡度补偿合力 {Fx, Fy}，单位 N。
   * @details q_WB 已由 ImuLink 应用安装旋转；返回 REP 103 的前向、左向力。
   * 世界系重力 g_W=(0,0,-g)，故抗重力单位向量为 q_WB.conjugate()*Z。
   * 按其 XY 模长在零倾角至 PI/50 内平滑启用，两个分量共用增益，保持
   * 补偿方向。由 DynamicInverseSolution 以零附加偏航力矩分配。
   * @warning 实车须标定 ImuLink 的安装旋转。本函数不重复施加安装旋转。
   */
  std::array<float, 2> FeedForward() {
    if (simulation_policy_.enabled && !simulation_policy_.slope_compensation) return {};
    const float GRAVITY = PARAM.mass_kg * 9.81f;
    auto attitude = motion_.quaternion;
    const float NORM_SQUARED = attitude.squaredNorm();
    if (!std::isfinite(GRAVITY) || GRAVITY <= 0.0f ||
        quaternion_time_us_ == 0U || !std::isfinite(NORM_SQUARED) ||
        NORM_SQUARED <= 1.0e-12f) {
      return {};
    }
    attitude.normalize();
    const Eigen::Vector3f UP_BODY =
        attitude.conjugate() * Eigen::Vector3f::UnitZ();
    const float TILT_SINE = UP_BODY.head<2>().norm();
    const float K = static_cast<float>(LibXR::PI / 50.0);
    const float FORCE_SCALE = GRAVITY * SmoothSlopeGain(TILT_SINE, sinf(K));
    return {FORCE_SCALE * UP_BODY.x(), FORCE_SCALE * UP_BODY.y()};
  }

  /**
   * @brief 全向轮底盘正运动学解算
   * @details 根据四个全向轮的角速度，解算出底盘当前的运动状态
   */
  void SelfResolution() {
    motion_.measured.vx_mps =
        -(wheel_.feedback[0].omega / PARAM.reduction_ratio -
          wheel_.feedback[1].omega / PARAM.reduction_ratio -
          wheel_.feedback[2].omega / PARAM.reduction_ratio +
          wheel_.feedback[3].omega / PARAM.reduction_ratio) *
        SQRT2 * PARAM.wheel_radius / 4.0f;

    motion_.measured.vy_mps =
        -(wheel_.feedback[0].omega / PARAM.reduction_ratio +
          wheel_.feedback[1].omega / PARAM.reduction_ratio -
          wheel_.feedback[2].omega / PARAM.reduction_ratio -
          wheel_.feedback[3].omega / PARAM.reduction_ratio) *
        SQRT2 * PARAM.wheel_radius / 4.0f;

    motion_.measured.wz_rad_s =
        (wheel_.feedback[0].omega / PARAM.reduction_ratio +
         wheel_.feedback[1].omega / PARAM.reduction_ratio +
         wheel_.feedback[2].omega / PARAM.reduction_ratio +
         wheel_.feedback[3].omega / PARAM.reduction_ratio) *
        PARAM.wheel_radius / (4.0f * PARAM.wheel_to_center);
    measured_time_us_ = last_online_time_;
  }

  /**
   * @brief 全向轮底盘逆运动学解算
   * @details 根据目标底盘速度（vx, vy, ω），计算四个全向轮的目标角速度
   */
  void InverseKinematicsSolution() {
    const float VX = motion_.setpoint.vx_mps;
    const float VY = motion_.setpoint.vy_mps;
    const float WZ = motion_.setpoint.wz_rad_s;
    output_.omega_setpoint[0] =
        (-INV_SQRT2 * VX - INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
    output_.omega_setpoint[1] =
        (INV_SQRT2 * VX - INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
    output_.omega_setpoint[2] =
        (INV_SQRT2 * VX + INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
    output_.omega_setpoint[3] =
        (-INV_SQRT2 * VX + INV_SQRT2 * VY + WZ * PARAM.wheel_to_center) /
        PARAM.wheel_radius;
  }

  /**
   * @brief 计算 PID 输出电流
   */
  void CalculateMotorCurrent() {
    if (chassis_event_ == ChassisMode::RELAX) {
      LostCtrl();
    } else {
      /* 轮速 PID 输出（仅本函数写读，局部化，不入实例） */
      float speed_pid_output[4];
      for (int i = 0; i < 4; i++) {
        speed_pid_output[i] = pid_wheel_speed_[i].Calculate(
            output_.omega_setpoint[i],
            wheel_.feedback[i].omega / PARAM.reduction_ratio, dt_);
      }

      /* 合成轮侧动力学扭矩、轮速反馈和阻力补偿 */
      for (int i = 0; i < 4; i++) {
        output_.torque_output[i] =
            output_.force_setpoint[i] * PARAM.wheel_radius +
            speed_pid_output[i] + ResistanceTorque(output_.omega_setpoint[i]);
      }
    }
  }

  /**
   * @brief 功率控制更新
   */
  void PowerControlUpdate() {
    for (int i = 0; i < 4; i++) {
      power_.motor_data_.rotorspeed_rpm_3508[i] = wheel_.feedback[i].velocity;
      power_.motor_data_.output_current_3508[i] =
          wheel_.feedback[i].torque * M3508_NM_TO_LSB_RATIO;
    }

    power_control_->SetMotorFeedback3508(power_.motor_data_.output_current_3508,
                                         power_.motor_data_.rotorspeed_rpm_3508,
                                         4, wheel_.online);

    float wheel_speed_error[4];
    for (int i = 0; i < 4; i++) {
      wheel_speed_error[i] = output_.omega_setpoint[i] -
                             wheel_.feedback[i].omega / PARAM.reduction_ratio;
      power_.motor_data_.output_current_3508[i] =
          std::clamp(output_.torque_output[i] * M3508_NM_TO_LSB_RATIO /
                         PARAM.reduction_ratio,
                     -16384.0f, 16384.0f);
    }

    power_control_->SetMotorData3508(power_.motor_data_.output_current_3508,
                                     power_.motor_data_.rotorspeed_rpm_3508,
                                     wheel_speed_error, 4, wheel_.online);

    power_control_->SetBoostRequested(cmd_data_.self_define ==
                                      CMD::ChasStat::BOOST);
    power_control_->OutputLimit();
    power_.limited = power_control_->GetPowerControlData();

    if (simulation_policy_.enabled && !simulation_policy_.power_clipping) {
      motion_.rotor_dynamic_scale = 1.0f;
      return;
    }
    float req_current_abs_sum = 0.0f;
    float lim_current_abs_sum = 0.0f;
    for (int i = 0; i < 4; i++) {
      float req_current_abs = fabsf(power_.motor_data_.output_current_3508[i]);
      float lim_current_abs =
          power_.limited.is_power_limited
              ? fabsf(power_.limited.new_output_current_3508[i])
              : req_current_abs;
      req_current_abs_sum += req_current_abs;
      lim_current_abs_sum += lim_current_abs;
    }

    float power_limit_ratio = 1.0f;
    if (req_current_abs_sum > 1e-3f) {
      power_limit_ratio =
          std::clamp(lim_current_abs_sum / req_current_abs_sum, 0.0f, 1.0f);
    }

    float buffer_scale = 1.0f;
    if (power_.limited.referee_energy_buffer_online) {
      float buffer_range =
          std::max(PARAM.rotor_buffer_high_j - PARAM.rotor_buffer_low_j, 1.0f);
      float referee_buffer_j =
          static_cast<float>(referee_chassis_pack_.power_buffer);
      float buffer_norm = std::clamp(
          (referee_buffer_j - PARAM.rotor_buffer_low_j) / buffer_range, 0.0f,
          1.0f);
      buffer_scale = PARAM.rotor_omega_min_scale +
                     (1.0f - PARAM.rotor_omega_min_scale) * buffer_norm;
    }

    float limit_scale =
        power_.limited.is_power_limited
            ? std::clamp(power_limit_ratio, PARAM.rotor_omega_min_scale, 1.0f)
            : 1.0f;
    float target_dynamic_scale = std::clamp(buffer_scale * limit_scale,
                                            PARAM.rotor_omega_min_scale, 1.0f);
    float lpf_alpha = std::clamp(PARAM.rotor_scale_lpf_alpha, 0.0f, 1.0f);
    motion_.rotor_dynamic_scale +=
        (target_dynamic_scale - motion_.rotor_dynamic_scale) * lpf_alpha;
    motion_.rotor_dynamic_scale = std::clamp(motion_.rotor_dynamic_scale,
                                             PARAM.rotor_omega_min_scale, 1.0f);

    if (chassis_event_ != ChassisMode::ROTOR &&
        chassis_event_ != ChassisMode::ROTOR_VARIABLE &&
        chassis_event_ != ChassisMode::NAVIGATION_ROTOR) {
      motion_.rotor_dynamic_scale = 1.0f;
    }
  }

  /** @brief 合成本地速度反馈或导航驱动力，再分配四轮驱动力。 */
  void DynamicInverseSolution() {
    const auto FF = ActiveFeedforward();
    const auto [FORWARD_COMP, LEFT_COMP] = FeedForward();
    // The existing wheel allocation uses rightward/forward force channels.
    // Convert REP 103 gravity forces at this boundary: right = -left.
    float FX = FF.fx_n +
                     pid_velocity_x_.Calculate(motion_.setpoint.vx_mps,
                                               motion_.measured.vx_mps, dt_);
    float FY = FF.fy_n +
                     pid_velocity_y_.Calculate(motion_.setpoint.vy_mps,
                                               motion_.measured.vy_mps, dt_);
    const float omega_output = pid_omega_.Calculate(motion_.setpoint.wz_rad_s,
                                                   motion_.measured.wz_rad_s, dt_);
    float yaw_torque = FF.mz_nm + PARAM.wheel_to_center * omega_output;
    output_.force_saturated = output_.yaw_torque_saturated = false;
    if (simulation_policy_.enabled) {
      const float norm = std::hypot(FX, FY);
      const float limit = simulation_policy_.force_limit_n;
      if (limit > 0 && norm > limit) {
        FX *= limit / norm; FY *= limit / norm;
        output_.force_saturated = true;
      }
      const float yaw_limit = simulation_policy_.yaw_torque_limit_nm;
      if (yaw_limit > 0 && std::abs(yaw_torque) > yaw_limit) {
        yaw_torque = std::clamp(yaw_torque, -yaw_limit, yaw_limit);
        output_.yaw_torque_saturated = true;
      }
    }
    // Preserve the pre-migration REP 103 correction (baseline 8bf9b0a).
    FX -= LEFT_COMP; FY += FORWARD_COMP;
    const float force_z = simulation_policy_.enabled
        ? yaw_torque / PARAM.wheel_to_center
        : FF.mz_nm / PARAM.wheel_to_center + omega_output;

    /* 按全向轮受力方向分配前馈力 */
    output_.force_setpoint[0] = (-SQRT2 * FX - SQRT2 * FY + force_z) / 4;
    output_.force_setpoint[1] = (SQRT2 * FX - SQRT2 * FY + force_z) / 4;
    output_.force_setpoint[2] = (SQRT2 * FX + SQRT2 * FY + force_z) / 4;
    output_.force_setpoint[3] = (-SQRT2 * FX + SQRT2 * FY + force_z) / 4;
  }

  /**
   * @brief 当前生效的导航力前馈（已限幅）
   * @details 30 ms 内收到有效值时生效，否则为零；RELAX 时执行端失能。
   */
  CMD::ChassisCMD ActiveFeedforward() const {
    CMD::ChassisCMD ff{};
    const auto NOW = LibXR::Timebase::GetMicroseconds();
    const bool FRESH =
        cmd_data_.ff_valid && NOW - last_cmd_time_ <= COMMAND_FF_TIMEOUT_US;
    if (!FRESH) {
      return ff;
    }
    float fx = std::isfinite(cmd_data_.fx_n) ? cmd_data_.fx_n : 0.0f;
    float fy = std::isfinite(cmd_data_.fy_n) ? cmd_data_.fy_n : 0.0f;
    const float NORM = sqrtf(fx * fx + fy * fy);
    if (NORM > PARAM.ff_max_force_n) {
      const float SCALE = NORM > 0.0f ? PARAM.ff_max_force_n / NORM : 0.0f;
      fx *= SCALE;
      fy *= SCALE;
    }
    ff.fx_n = fx;
    ff.fy_n = fy;
    if (std::isfinite(cmd_data_.mz_nm)) {
      ff.mz_nm = std::clamp(cmd_data_.mz_nm, -PARAM.ff_max_torque_nm,
                            PARAM.ff_max_torque_nm);
    }
    ff.ff_valid = true;
    return ff;
  }

  /**
   * @brief 全向轮底盘动力学输出
   * @details 限幅并输出四个全向轮的电流控制指令
   */
  void OutputToDynamics() {
    const float LIMIT = simulation_policy_.enabled
        ? simulation_policy_.torque_limit_nm : 6.0f;
    for (int i = 0; i < 4; i++) {
      const float REQUEST = simulation_policy_.enabled && !simulation_policy_.power_clipping
          ? output_.torque_output[i]
          : power_.limited.new_output_current_3508[i] /
                M3508_NM_TO_LSB_RATIO * PARAM.reduction_ratio;
      float torque = std::clamp(REQUEST, -LIMIT, LIMIT);
      if (simulation_policy_.enabled && torque * wheel_.feedback[i].omega > 0.0f) {
        const float SPEED = std::fabs(wheel_.feedback[i].omega / PARAM.reduction_ratio);
        const float SPAN = std::max(0.001f, simulation_policy_.speed_limit_rad_s -
                                            simulation_policy_.derate_start_rad_s);
        torque *= std::clamp((simulation_policy_.speed_limit_rad_s - SPEED) / SPAN, 0.0f, 1.0f);
      }
      output_.torque_output[i] = torque;
    }
    if (chassis_event_ == ChassisMode::RELAX) {
      LostCtrl();
      return;
    } else {
      for (int i = 0; i < 4; i++) {
        wheel_.command[i].torque =
            std::clamp(output_.torque_output[i], -LIMIT, LIMIT);
      }
      for (int i = 0; i < 4; i++) {
        wheel_.motor[i]->Control(wheel_.command[i]);
      }
    }
  }
  /**
   * @brief 失去控制时的处理
   *
   */
  void LostCtrl() {
    for (int i = 0; i < 4; i++) {
      wheel_.motor[i]->Relax();
    }
  }

 private:
  /* === 状态分层（对齐 Gimbal 范式）===
   * 指令、模式与时序 → 运动目标和反馈 → 输出与功率遥测
   * → 配置、轮组、PID 和框架句柄。
   * 调试：watch `chassis.chassis_` 按声明顺序展开以上节点。 */

  /* 几何/运动学常量（来自 <numbers>，与旧字面量逐位一致）。
     注意：本工具链 libc++ 无 std::numbers::inv_sqrt2，用精确的 /2 派生。 */
  static constexpr float SQRT2 = static_cast<float>(std::numbers::sqrt2);
  static constexpr float INV_SQRT2 = SQRT2 / 2.0f;
  static constexpr uint32_t CONTROL_PERIOD_MS = 1U;
  static constexpr uint64_t COMMAND_TIMEOUT_US = 100000U;
  static constexpr uint64_t MEASUREMENT_TIMEOUT_US = 10000U;
  static constexpr uint64_t FEEDBACK_PERIOD_US = 4000U;

  CMD::ChassisCMD cmd_data_{};
  CMD::ChassisControl local_control_{};
  ChassisMode chassis_event_ = ChassisMode::RELAX;
  float dt_ = 0;
  LibXR::MicrosecondTimestamp last_online_time_ = 0;
  LibXR::MicrosecondTimestamp measured_time_us_ =
      0; /* 最近一次正解算的采样时刻 */
  LibXR::MicrosecondTimestamp last_cmd_time_ = 0;

  /* 车体系运动状态（m/s、rad/s）。setpoint 由 UpdateCMD() 解析，
   * measured 由 SelfResolution() 正解；quaternion 为底盘独立 IMU 的 q_WB，
   * 用于重力投影；euler 来自 chassis_euler，用于航向反馈。yawmotor_angle 仅用于
   * FOLLOW/ROTOR 的指令旋转变换，勿动其 wrap/zero 语义。 */
  struct MotionState {
    ChassisVelocity setpoint{};
    ChassisVelocity measured{};
    LibXR::EulerAngle<float> euler{};
    LibXR::Quaternion<float> quaternion{};
    float yawmotor_angle = 0.0f;
    float rotor_dynamic_scale = 1.0f; /* 功率相关动态缩放 */
  };
  MotionState motion_;

  Referee::ChassisPack referee_chassis_pack_{};
  Pldx::ConfigurationFeedback configuration_feedback_{};
  Eigen::Matrix<float, 3, 1> chassis_gyro_ = Eigen::Matrix<float, 3, 1>::Zero();
  uint64_t configuration_time_us_ = 0U;
  uint64_t gyro_time_us_ = 0U;
  uint64_t euler_time_us_ = 0U;
  uint64_t quaternion_time_us_ = 0U;
  uint64_t last_feedback_us_ = 0U;
  Pldx::ConfigurationFoldCommand fold_command_{};
  bool configuration_folded_ = false;

  /* 输出链：每周期依序经 InverseKinematicsSolution() →
   * DynamicInverseSolution() → CalculateMotorCurrent() →
   * PowerControlUpdate() → OutputToDynamics() 各级生产/消费，
   * 跨函数因此保留为成员；同函数生灭的中间量一律局部化。 */
  struct OutputStage {
    float omega_setpoint[4]{};
    float force_setpoint[4]{};
    bool force_saturated = false, yaw_torque_saturated = false;
    float torque_output[4]{};
  };
  OutputStage output_;

  /* 功率遥测：motor_data_ 为送入 PowerControl 的电机数据往返，
   * limited 为限幅后的输出快照。 */
  struct PowerStage {
    MotorData motor_data_{};
    PowerControlData limited{};
  };
  PowerStage power_;

  struct ControlTiming {
    uint64_t cycle_time_us = 0;
    uint64_t max_cycle_time_us = 0;
    uint32_t overrun_count = 0;
    uint32_t missed_periods = 0;
  };
  ControlTiming timing_;

  SimulationPolicy simulation_policy_{};
  const ChassisParam PARAM;

  /* 执行器层。电机布局：
   *  wheel0   ▲ y  wheel3
   *      ↙    │     ↖
   *           │
   *  ─────────┼────────▶x
   *           │
   *      ↘    │     ↗
   *  wheel1   │    wheel2 */
  struct Wheels {
    Motor* motor[4]{};
    Motor::Feedback feedback[4]{};
    Motor::MotorCmd command[4]{}; /* 恒 MODE_TORQUE，构造期置参 */
    bool online[4]{};
  };
  Wheels wheel_;

  LibXR::PID<float> pid_follow_;
  LibXR::PID<float> pid_velocity_x_;
  LibXR::PID<float> pid_velocity_y_;
  LibXR::PID<float> pid_omega_;

  LibXR::PID<float> pid_wheel_speed_[4] = {
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param())};

  static constexpr uint64_t COMMAND_FF_TIMEOUT_US =
      30000; /* 力前馈源命令有效期，微秒 */
  PowerControl* power_control_;
  Pldx::ChassisControl::ConfigurationControl configuration_control_;
  Pldx::ChassisControl::VariableRotorProfile variable_rotor_;
  LibXR::Topic fold_command_topic_{
      LibXR::Topic::FindOrCreate<Pldx::ConfigurationFoldCommand>(
          Pldx::CONFIGURATION_FOLD_COMMAND_TOPIC)};
  LibXR::Topic folded_topic_{
      LibXR::Topic::FindOrCreate<bool>("configuration_folded")};
  LibXR::Topic mode_topic_{
      LibXR::Topic::FindOrCreate<uint32_t>("dualboard_chassis_mode")};
  LibXR::Topic yaw_topic_{LibXR::Topic::FindOrCreate<float>("chassis_imu_yaw")};
  LibXR::Topic yaw_valid_topic_{
      LibXR::Topic::FindOrCreate<bool>("chassis_imu_yaw_valid")};
  LibXR::Topic capacitor_topic_{
      LibXR::Topic::FindOrCreate<uint8_t>("chassis_capacitor_capacity")};
  LibXR::Topic capacitor_valid_topic_{
      LibXR::Topic::FindOrCreate<bool>("chassis_capacitor_valid")};
  LibXR::Topic motion_state_topic_{
      LibXR::Topic::FindOrCreate<Pldx::ChassisControl::ChassisMotionState>(
          "chassis_motion_state")};
  LibXR::Topic::ASyncSubscriber<Referee::ChassisPack> referee_suber_;
  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> chassis_euler_suber_;
  LibXR::Topic::ASyncSubscriber<LibXR::Quaternion<float>>
      chassis_quaternion_suber_;
  LibXR::Topic::ASyncSubscriber<float> yawmotor_angle_suber_{
      LibXR::Topic::FindOrCreate<float>("yawmotor_angle")};
  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_suber_{
      LibXR::Topic::FindOrCreate<Eigen::Matrix<float, 3, 1>>("chassis_gyro")};
  LibXR::Topic::ASyncSubscriber<Pldx::ConfigurationFeedback> fold_suber_{
      LibXR::Topic::FindOrCreate<Pldx::ConfigurationFeedback>(
          Pldx::CONFIGURATION_FEEDBACK_TOPIC)};
  LibXR::Thread thread_;
  LibXR::Mutex mutex_;
};
