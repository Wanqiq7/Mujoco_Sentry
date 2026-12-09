#pragma once

// clang-format off
/* MODULE MANIFEST */
// clang-format on

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <numbers>

#include "CMD.hpp"
#include "Chassis.hpp"
#include "Motor.hpp"
#include "PowerControl.hpp"
#include "RMMotor.hpp"
#include "Referee.hpp"
#include "cycle_value.hpp"
#include "event.hpp"
#include "libxr.hpp"
#include "libxr_def.hpp"
#include "libxr_rw.hpp"
#include "libxr_time.hpp"
#include "pid.hpp"
#include "timebase.hpp"

#define M3508_NM_TO_LSB_RATIO \
  52437.5f /* 3508转子扭矩转化为电机控制单位的比例 */
#define GM6020_NM_TO_LSB_RATIO \
  7370.0f /* 6020转子扭矩转化为电机控制单位的比例 */

#define HELM_CHASSIS_MAX_POWER 100

template <typename ChassisType>
class Chassis;
class Helm {
 public:
  struct ChassisParam {
    float wheel_radius = 0.0f;
    float wheel_to_center = 0.0f;
    float reduction_ratio = 0.0f;
    float wheel_resistance = 0.0f;
    float error_compensation = 0.0f;
    float mass_kg = 0.0f;
    float length = 0.0f;
    float width = 0.0f;
    float rotor_speed_scale = 1.0f;      /* 平移输入下的小陀螺缩放 */
    float rotor_omega_min_scale = 0.55f; /* 动态缩放下限 */
    float rotor_buffer_low_j = 35.0f;    /* 缓冲能量低阈值 */
    float rotor_buffer_high_j = 70.0f;   /* 缓冲能量高阈值 */
    float rotor_scale_lpf_alpha = 0.2f;  /* 动态缩放低通系数 */
  };
  enum class ChassisMode : uint8_t {
    RELAX,
    INDEPENDENT,
    ROTOR,
    FOLLOW,
  };

  /**
   * @brief 构造函数，初始化舵轮底盘控制对象
   * @param cmd 控制命令引用
   * @param motor_wheel_0 第0个驱动轮电机指针
   * @param motor_wheel_1 第1个驱动轮电机指针
   * @param motor_wheel_2 第2个驱动轮电机指针
   * @param motor_wheel_3 第3个驱动轮电机指针
   * @param motor_steer_0 第0个舵向电机指针
   * @param motor_steer_1 第1个舵向电机指针
   * @param motor_steer_2 第2个舵向电机指针
   * @param motor_steer_3 第3个舵向电机指针
   * @param task_stack_depth 控制线程栈深度
   * @param chassis_param 舵轮底盘参数
   * @param pid_follow 跟随云台角度PID参数
   * @param pid_velocity_x X方向速度PID参数
   * @param pid_velocity_y Y方向速度PID参数
   * @param pid_omega 角速度PID参数
   * @param pid_wheel_omega_0 轮子0角速度PID参数
   * @param pid_wheel_omega_1 轮子1角速度PID参数
   * @param pid_wheel_omega_2 轮子2角速度PID参数
   * @param pid_wheel_omega_3 轮子3角速度PID参数
   * @param pid_steer_angle_0 舵机0角度PID参数
   * @param pid_steer_angle_1 舵机1角度PID参数
   * @param pid_steer_angle_2 舵机2角度PID参数
   * @param pid_steer_angle_3 舵机3角度PID参数
   */
  Helm(Motor* motor_wheel_0, Motor* motor_wheel_1, Motor* motor_wheel_2,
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
        motor_wheel_0_(motor_wheel_0),
        motor_wheel_1_(motor_wheel_1),
        motor_wheel_2_(motor_wheel_2),
        motor_wheel_3_(motor_wheel_3),
        motor_steer_0_(motor_steer_0),   /* wheel3   ▲ y  wheel2 */
        motor_steer_1_(motor_steer_1),   /*     ↑    │     ↑     */
        motor_steer_2_(motor_steer_2),   /*          │           */
        motor_steer_3_(motor_steer_3),   /* ─────────┼────────▶x */
        pid_follow_(pid_follow),         /*          │           */
        pid_velocity_x_(pid_velocity_x), /*     ↑    │     ↑     */
        pid_velocity_y_(pid_velocity_y), /* wheel0   │    wheel1 */
        pid_omega_(pid_omega),
        pid_wheel_speed_{pid_wheel_speed_0, pid_wheel_speed_1,
                         pid_wheel_speed_2, pid_wheel_speed_3},
        pid_steer_angle_{
            pid_steer_angle_0,
            pid_steer_angle_1,
            pid_steer_angle_2,
            pid_steer_angle_3,
        },
        pid_steer_speed_{pid_steer_speed_0, pid_steer_speed_1,
                         pid_steer_speed_2, pid_steer_speed_3},
        cmd_(cmd),
        power_control_(power_control) {
    UNUSED(referee);

    for (int i = 0; i < 4; i++) {
      motor_wheel_cmd_[i].mode = Motor::ControlMode::MODE_TORQUE;
      motor_wheel_cmd_[i].reduction_ratio = chassis_param.reduction_ratio;
      motor_wheel_cmd_[i].torque = 0.0f;
      motor_wheel_cmd_[i].position = 0.0f;
      motor_wheel_cmd_[i].velocity = 0.0f;
      motor_wheel_cmd_[i].kp = 0.0f;
      motor_wheel_cmd_[i].kd = 0.0f;
    }
    for (int i = 0; i < 4; i++) {
      motor_steer_cmd_[i].mode = Motor::ControlMode::MODE_TORQUE;
      motor_steer_cmd_[i].reduction_ratio = 1.0f;
      motor_steer_cmd_[i].torque = 0.0f;
      motor_steer_cmd_[i].position = 0.0f;
      motor_steer_cmd_[i].velocity = 0.0f;
      motor_steer_cmd_[i].kp = 0.0f;
      motor_steer_cmd_[i].kd = 0.0f;
    }

    topic_names_ = topic_names;
    thread_.Create(this, ThreadFunction, "HelmChassisThread", task_stack_depth,
                   thread_priority);
    auto lost_ctrl_callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, Helm* helm, uint32_t event_id) {
          ASSERT(!in_isr);
          if (in_isr) return;
          UNUSED(event_id);
          helm->mutex_.Lock();
          helm->chassis_event_ = ChassisMode::RELAX;
          helm->LostCtrl();
          helm->mutex_.Unlock();
        },
        this);
    cmd_->GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_ctrl_callback);
  }

  /**
   * @brief 舵轮底盘控制线程函数
   * @param helm Helm对象指针
   * @details 控制线程主循环，负责接收控制指令、执行运动学解算和动力学控制输出
   */
  static void ThreadFunction(Helm* helm) {
    helm->mutex_.Lock();

    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> cmd_suber(
        helm->topic_names_.chassis_cmd);
    LibXR::Topic::ASyncSubscriber<Referee::ChassisPack> referee_suber(
        helm->topic_names_.chassis_ref);
    LibXR::Topic::ASyncSubscriber<float> yawmotor_angle_suber("yawmotor_angle");

    cmd_suber.StartWaiting();
    referee_suber.StartWaiting();
    yawmotor_angle_suber.StartWaiting();

    helm->last_online_time_ = LibXR::Timebase::GetMicroseconds();
    auto last_time = LibXR::Timebase::GetMilliseconds();

    helm->mutex_.Unlock();
    while (true) {
      /* 取数只碰订阅者私有数据，放在锁外，避免与 topic 内部同步形成嵌套锁 */
      if (cmd_suber.Available()) {
        helm->cmd_data_ = cmd_suber.GetData();
        cmd_suber.StartWaiting();
      }

      if (referee_suber.Available()) {
        helm->referee_chassis_pack_ = referee_suber.GetData();
        referee_suber.StartWaiting();
      }

      if (yawmotor_angle_suber.Available()) {
        helm->current_yaw_ =
            LibXR::CycleValue<float>(yawmotor_angle_suber.GetData());
        helm->delta_yaw_ = -helm->current_yaw_;
        yawmotor_angle_suber.StartWaiting();
      }

      /* 锁只保护与其他上下文共享的状态机与 PID：算完即解锁 */
      helm->mutex_.Lock();
      helm->Update();
      helm->UpdateCMD();
      helm->Helmcontrol();
      helm->PowerControlUpdate();
      helm->mutex_.Unlock();

      /* 驱动 I/O 与反馈发布留在锁外，不拖延模式切换与遥测 */
      helm->Output();
      helm->topic_delta_yaw_.Publish(helm->delta_yaw_);
      helm->thread_.SleepUntil(last_time, 2);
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
          motor_wheel_[i]->Update() == LibXR::ErrorCode::OK;
      const bool STEER_UPDATE_OK =
          motor_steer_[i]->Update() == LibXR::ErrorCode::OK;
      motor_wheel_feedback_[i] = motor_wheel_[i]->GetFeedback();
      motor_steer_feedback_[i] = motor_steer_[i]->GetFeedback();
      motor_online_3508_[i] =
          WHEEL_UPDATE_OK && motor_wheel_feedback_[i].state != 0U;
      motor_online_6020_[i] =
          STEER_UPDATE_OK && motor_steer_feedback_[i].state != 0U;
    }
  }

  /**
   * @brief 失去控制处理
   *
   */
  void LostCtrl() {
    for (int i = 0; i < 4; i++) {
      motor_wheel_[i]->Relax();
      motor_steer_[i]->Relax();
    }
  }

  /**
   * @brief 设置底盘模式 (由 Chassis 外壳调用)
   * @param mode 要设置的新模式
   */
  void SetMode(uint32_t mode) {
    mutex_.Lock();
    chassis_event_ = static_cast<ChassisMode>(mode);
    pid_omega_.Reset();
    pid_velocity_x_.Reset();
    pid_velocity_y_.Reset();
    for (int i = 0; i < 4; i++) {
      pid_wheel_speed_[i].Reset();
      pid_steer_angle_[i].Reset();
      pid_steer_speed_[i].Reset();
    }
    mutex_.Unlock();
  }

  /**
   * @brief 更新底盘控制指令状态
   * @details 从CMD获取底盘控制指令,速控底盘
   */
  void UpdateCMD() {
    target_vx_ = cmd_data_.vx;
    target_vy_ = cmd_data_.vy;
    target_omega_ = cmd_data_.wz;
  }

  /**
   * @brief 功率控制更新
   *
   */
  void PowerControlUpdate() {
    for (int i = 0; i < 4; i++) {
      motor_data_.rotorspeed_rpm_3508[i] = motor_wheel_feedback_[i].velocity;
      motor_data_.output_current_3508[i] =
          motor_wheel_feedback_[i].torque * M3508_NM_TO_LSB_RATIO;

      motor_data_.rotorspeed_rpm_6020[i] = motor_steer_feedback_[i].velocity;
      motor_data_.output_current_6020[i] =
          motor_steer_feedback_[i].torque * GM6020_NM_TO_LSB_RATIO;
    }

    /* 第一次设置: 反馈数据用于 RLS 参数估计 */
    power_control_->SetMotorFeedback3508(motor_data_.output_current_3508,
                                         motor_data_.rotorspeed_rpm_3508, 4,
                                         motor_online_3508_);

    power_control_->SetMotorFeedback6020(motor_data_.output_current_6020,
                                         motor_data_.rotorspeed_rpm_6020, 4,
                                         motor_online_6020_);

    /* 计算 3508 速度跟踪误差 */
    float speed_error_3508[4];
    for (int i = 0; i < 4; i++) {
      float actual_speed = motor_reverse_[i]
                               ? -motor_wheel_feedback_[i].velocity
                               : motor_wheel_feedback_[i].velocity;
      speed_error_3508[i] = (target_speed_[i] - actual_speed) *
                            static_cast<float>(LibXR::TWO_PI) / 60.0f;

      motor_data_.output_current_3508[i] = std::clamp(
          wheel_out_[i] * M3508_NM_TO_LSB_RATIO / PARAM.reduction_ratio,
          -16384.0f, 16384.0f);
      motor_data_.output_current_6020[i] = std::clamp(
          steer_out_[i] * GM6020_NM_TO_LSB_RATIO, -16384.0f, 16384.0f);
    }

    /* 计算 6020 舵向速度跟踪误差 */
    float speed_error_6020[4];
    for (int i = 0; i < 4; i++) {
      speed_error_6020[i] =
          steer_angle_[i] - motor_steer_feedback_[i].velocity *
                                static_cast<float>(LibXR::TWO_PI) / 60.0f;
    }

    power_control_->SetMotorData3508(motor_data_.output_current_3508,
                                     motor_data_.rotorspeed_rpm_3508,
                                     speed_error_3508, 4, motor_online_3508_);
    power_control_->SetMotorData6020(motor_data_.output_current_6020,
                                     motor_data_.rotorspeed_rpm_6020,
                                     speed_error_6020, 4, motor_online_6020_);

    power_control_->SetBoostRequested(cmd_data_.self_define ==
                                      CMD::ChasStat::BOOST);
    power_control_->OutputLimit();
    power_control_data_ = power_control_->GetPowerControlData();
  }

  /**
   * @brief 速控底盘控制
   * @details 多模式控制底盘
   */
  void Helmcontrol() {
    /* 计算目标平移速度 */
    switch (chassis_event_) {
      case (ChassisMode::RELAX):
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        break;
      case (ChassisMode::INDEPENDENT): {
        target_vx_ = cmd_data_.vx;
        target_vy_ = cmd_data_.vy;
      } break;
      case (ChassisMode::FOLLOW):
      case (ChassisMode::ROTOR): {
        float beta = current_yaw_;
        float cos_beta = cosf(beta);
        float sin_beta = sinf(beta);
        target_vx_ = cos_beta * cmd_data_.vx - sin_beta * cmd_data_.vy;
        target_vy_ = sin_beta * cmd_data_.vx + cos_beta * cmd_data_.vy;
      } break;

      default:
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        break;
    }

    /* 计算 wz */
    switch (chassis_event_) {
      case (ChassisMode::RELAX):
        target_omega_ = 0.0f;
        break;
      case (ChassisMode::INDEPENDENT):
        /* 独立模式每个轮子的方向相同，wz当作轮子转向角速度 */
        target_omega_ = -cmd_data_.wz;
        break;
      case (ChassisMode::FOLLOW):
        target_omega_ = pid_follow_.Calculate(0.0f, current_yaw_, dt_);
        break;
      case (ChassisMode::ROTOR):
        /* 陀螺模式底盘以一定速度旋转 */
        target_omega_ = -cmd_data_.wz;
        break;
      default:
        target_omega_ = 0.0f;
        break;
    }
    switch (chassis_event_) {
      case (ChassisMode::RELAX):
        for (int i = 0; i < 4; i++) {
          target_speed_[i] = 0.0f;
          target_angle_[i] = 0.0;
        }
        break;
      case (ChassisMode::INDEPENDENT):
      case (ChassisMode::FOLLOW):
      case (ChassisMode::ROTOR): {
        float x = 0, y = 0, wheel_pos = 0;
        for (int i = 0; i < 4; i++) {
          wheel_pos =
              -static_cast<float>(i) * static_cast<float>(LibXR::PI / 2.0) +
              static_cast<float>(LibXR::PI) / 4.0f * 3.0f;
          x = -sinf(wheel_pos) * target_omega_ * SQRT2 + target_vx_;
          y = -cosf(wheel_pos) * target_omega_ * SQRT2 + target_vy_;

          if (fabsf(x) < 0.05f && fabsf(y) < 0.05f) {
            target_angle_[i] = wheel_pos;
            target_speed_[i] = 0.0f;
          } else {
            target_angle_[i] =
                static_cast<float>(LibXR::PI / 2.0) - atan2f(y, x);
            target_speed_[i] = motor_max_speed_ * (fmaxf(fabsf(x), fabsf(y)));
          }
        }
      } break;
      default:
        for (int i = 0; i < 4; i++) {
          target_speed_[i] = 0.0f;
          target_angle_[i] = 0.0;
        }
        break;
    }

    /* 舵向差超过 90 度时反转轮电机, 减少舵向转动 */
    for (int i = 0; i < 4; i++) {
      if (fabs(
              LibXR::CycleValue(motor_steer_feedback_[i].abs_angle - zero_[i]) -
              target_angle_[i]) > static_cast<float>(LibXR::PI / 2.0)) {
        motor_reverse_[i] = true;
      } else {
        motor_reverse_[i] = false;
      }
    }

    /* 根据反转状态计算轮电机和舵向电机输出 */
    for (int i = 0; i < 4; i++) {
      if (motor_reverse_[i]) {
        wheel_out_[i] = pid_wheel_speed_[i].Calculate(
            -target_speed_[i], motor_wheel_feedback_[i].velocity, dt_);

        steer_angle_[i] = pid_steer_angle_[i].Calculate(
            LibXR::CycleValue<float>(target_angle_[i] +
                                     static_cast<float>(LibXR::PI) + zero_[i]),
            motor_steer_feedback_[i].abs_angle, dt_);
        steer_out_[i] = pid_steer_speed_[i].Calculate(
            steer_angle_[i],
            motor_steer_feedback_[i].velocity *
                static_cast<float>(LibXR::TWO_PI) / 60.0f,
            dt_);
      } else {
        wheel_out_[i] = pid_wheel_speed_[i].Calculate(
            target_speed_[i], motor_wheel_feedback_[i].velocity, dt_);
        steer_angle_[i] = pid_steer_angle_[i].Calculate(
            target_angle_[i] + zero_[i], motor_steer_feedback_[i].abs_angle,
            dt_);
        steer_out_[i] = pid_steer_speed_[i].Calculate(
            steer_angle_[i],
            motor_steer_feedback_[i].velocity *
                static_cast<float>(LibXR::TWO_PI) / 60.0f,
            dt_);
      }
    }
  }

  /**
   * @brief 输出控制命令到电机
   *
   */
  void Output() {
    for (int i = 0; i < 4; i++) {
      wheel_out_[i] =
          std::clamp(power_control_data_.new_output_current_3508[i] /
                         M3508_NM_TO_LSB_RATIO * PARAM.reduction_ratio,
                     -4.4f, 4.4f);
      steer_out_[i] = static_cast<float>(
          std ::clamp(power_control_data_.new_output_current_6020[i] /
                          GM6020_NM_TO_LSB_RATIO * 1.0,
                      -2.5, 2.5));
    }

    if (chassis_event_ == (ChassisMode::RELAX)) {
      LostCtrl();
    } else {
      for (int i = 0; i < 4; i++) {
        motor_wheel_cmd_[i].torque = std::clamp(wheel_out_[i], -4.4f, 4.4f);
        motor_steer_cmd_[i].torque = std::clamp(steer_out_[i], -2.5f, 2.5f);
      }
      for (int i = 0; i < 4; i++) {
        motor_wheel_[i]->Control(motor_wheel_cmd_[i]);
        motor_steer_[i]->Control(motor_steer_cmd_[i]);
      }
    }
  }

 private:
  /* 几何/运动学常量（来自 <numbers>，与旧字面量逐位一致） */
  static constexpr float SQRT2 = static_cast<float>(std::numbers::sqrt2);

  CMD::ChassisCMD cmd_data_;
  ChassisMode chassis_event_ = ChassisMode::RELAX;
  float dt_ = 0;
  LibXR::MicrosecondTimestamp last_online_time_ = 0;

  float target_vx_ = 0.0f;
  float target_vy_ = 0.0f;
  float target_omega_ = 0.0f;
  /* 转子的转速 */
  float target_speed_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  LibXR::CycleValue<float> target_angle_[4] = {0.0f, 0.0f, 0.0f, 0.0f};

  float current_yaw_ = 0.0f;
  float delta_yaw_ = 0.0f;
  LibXR::CycleValue<float> main_direct_ = 0.0f;
  bool motor_reverse_[4]{false, false, false, false};
  bool motor_online_3508_[4]{};
  bool motor_online_6020_[4]{};
  Motor::Feedback motor_wheel_feedback_[4]{};
  Motor::Feedback motor_steer_feedback_[4]{};

  /* 输出的电流值 */
  float wheel_out_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  float steer_out_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  float steer_angle_[4] = {0.0, 0.0, 0.0, 0.0};
  Motor::MotorCmd motor_wheel_cmd_[4]{};
  Motor::MotorCmd motor_steer_cmd_[4]{};

  MotorData motor_data_ = {};
  PowerControlData power_control_data_;
  Referee::ChassisPack referee_chassis_pack_{};

  const ChassisParam PARAM;

  /* 订阅的 Topic 名称，由 Chassis::Param 在构造时传入 */
  ChassisTopicNames topic_names_{};
  LibXR::CycleValue<float> zero_[4] = {1.10063124, 2.05323339, 3.2244277,
                                       0.979446769};
  float motor_max_speed_ = 9000.0;

  Motor* motor_wheel_0_;
  Motor* motor_wheel_1_;
  Motor* motor_wheel_2_;
  Motor* motor_wheel_3_;
  Motor* motor_steer_0_;
  Motor* motor_steer_1_;
  Motor* motor_steer_2_;
  Motor* motor_steer_3_;

  Motor* motor_wheel_[4] = {motor_wheel_0_, motor_wheel_1_, motor_wheel_2_,
                            motor_wheel_3_};
  Motor* motor_steer_[4] = {motor_steer_0_, motor_steer_1_, motor_steer_2_,
                            motor_steer_3_};

  LibXR::PID<float> pid_follow_;
  LibXR::PID<float> pid_velocity_x_;
  LibXR::PID<float> pid_velocity_y_;
  LibXR::PID<float> pid_omega_;

  LibXR::PID<float> pid_wheel_speed_[4] = {
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param())};
  LibXR::PID<float> pid_steer_angle_[4] = {
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param())};
  LibXR::PID<float> pid_steer_speed_[4] = {
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param()),
      LibXR::PID<float>(LibXR::PID<float>::Param())};

  CMD* cmd_;
  PowerControl* power_control_;
  LibXR::Thread thread_;
  LibXR::Mutex mutex_;
  LibXR::Topic topic_delta_yaw_ = LibXR::Topic::CreateTopic<float>("delta_yaw");
};
