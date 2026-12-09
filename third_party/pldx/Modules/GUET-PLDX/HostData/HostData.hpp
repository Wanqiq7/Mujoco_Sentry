#pragma once
// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: Unified host business dispatch with Talos and navigation adapters
depends:
- id: GUET-PLDX/CMD
  ref: 7f52461fd181e9d101a587afe5b3a7da36ba5a1e
- id: GUET-PLDX/Referee
  ref: 322382ff86aa1f62ced3f6ec84f529f523d2327d
- id: GUET-PLDX/SharedTopic
  ref: 7414834586becb2d50de21e7f3956ff9565251e5
- id: GUET-PLDX/SharedTopicClient
  ref: 5b692c509a6fb6e644d1bcf0b5f81bdeda83900a
=== END MANIFEST === */
// clang-format on
#include <optional>

#include "NavLink.hpp"
#include "TalosLink.hpp"
#include "transform.hpp"
namespace Pldx::HostDataLinkDetail {

inline constexpr uint32_t COMMAND_TIMEOUT_MS = 150U;
inline constexpr float CHASSIS_YAW_ALIGNMENT_TOLERANCE_RAD = 0.05F;
inline constexpr uint32_t FEEDBACK_OMEGA_TIMEOUT_MS = 50U;
inline constexpr uint32_t FEEDBACK_FIELD_TIMEOUT_MS = 250U;

inline bool AngularVelocityFresh(LibXR::MillisecondTimestamp now,
                                 LibXR::MillisecondTimestamp yaw_time,
                                 LibXR::MillisecondTimestamp pitch_time,
                                 bool yaw_seen, bool pitch_seen) {
  return yaw_seen && pitch_seen &&
         (now - yaw_time).ToMillisecond() <= FEEDBACK_OMEGA_TIMEOUT_MS &&
         (now - pitch_time).ToMillisecond() <= FEEDBACK_OMEGA_TIMEOUT_MS;
}

inline float YawRadToCamerainitDeg(float yaw_rad) {
  if (!std::isfinite(yaw_rad)) {
    return 0.0F;
  }
  const float DEG = yaw_rad * (180.0F / static_cast<float>(LibXR::PI));
  float wrapped = std::remainder(DEG, 360.0F);
  if (wrapped <= -180.0F) {
    wrapped = 180.0F;
  }
  return wrapped;
}

inline bool IsTunnelYawAligned(float chassis_yaw_rad, bool align_active,
                               float target_yaw_rad, bool yaw_valid) {
  if (!align_active || !yaw_valid || !std::isfinite(chassis_yaw_rad) ||
      !std::isfinite(target_yaw_rad)) {
    return false;
  }
  const float error = std::remainder(chassis_yaw_rad - target_yaw_rad,
                                     static_cast<float>(LibXR::TWO_PI));
  return std::fabs(error) <= CHASSIS_YAW_ALIGNMENT_TOLERANCE_RAD;
}

inline bool ChassisCommandValid(const HostDataLink::ChassisTarget& command) {
  // The inter-board navigation format represents signed velocity in 0.001
  // units.
  constexpr float SANITY_LIMIT = 32.767F;
  for (float value : {command.vx_mps, command.vy_mps, command.wz_rad_s}) {
    if (!std::isfinite(value) || std::fabs(value) > SANITY_LIMIT) return false;
  }
  return command.valid;
}

class ChassisCommandTracker {
 public:
  bool Observe(const HostDataLink::ChassisTarget& command,
               LibXR::MillisecondTimestamp now) {
    Expire(now);
    command_seen_ = true;
    finite_ = ChassisCommandValid(command);
    if (!finite_) return Reject();
    Accept(now);
    return true;
  }

  bool CommandFresh(LibXR::MillisecondTimestamp now) {
    Expire(now);
    return armed_ && accepted_command_seen_;
  }
  uint32_t StatusFlags(LibXR::MillisecondTimestamp now) {
    uint32_t flags = 1U;
    if (command_seen_) flags |= 1U << 1U;
    if (CommandFresh(now)) flags |= 1U << 2U;
    if (finite_) flags |= 1U << 4U;
    return flags;
  }
  uint32_t CommandAge(LibXR::MillisecondTimestamp now) const {
    return accepted_command_seen_ ? (now - last_command_time_).ToMillisecond()
                                  : std::numeric_limits<uint32_t>::max();
  }
  uint32_t LastSequence() const { return accepted_count_; }
  uint32_t RejectedCount() const { return rejected_count_; }

 private:
  void Accept(LibXR::MillisecondTimestamp now) {
    last_command_time_ = now;
    accepted_command_seen_ = true;
    armed_ = true;
    ++accepted_count_;
  }
  bool Reject() {
    armed_ = false;
    ++rejected_count_;
    return false;
  }
  void Expire(LibXR::MillisecondTimestamp now) {
    if (armed_ &&
        (now - last_command_time_).ToMillisecond() >= COMMAND_TIMEOUT_MS) {
      armed_ = false;
    }
  }
  LibXR::MillisecondTimestamp last_command_time_{};
  uint32_t rejected_count_{}, accepted_count_{};
  bool command_seen_{}, accepted_command_seen_{}, finite_{};
  bool armed_{};
};

struct DecisionPublication {
  bool accepted = false;
  bool publish_buy_bullet_num = false;
  bool publish_remote_buy_bullet_times = false;
  bool publish_remote_buy_hp_times = false;
  bool publish_buy_resurrection = false;
  uint16_t buy_bullet_num = 0U;
  uint8_t remote_buy_bullet_times = 0U;
  uint8_t remote_buy_hp_times = 0U;
  bool buy_resurrection = false;
};

class DecisionSequenceTracker {
 public:
  // BehaviorData uses independent monotonic counters; a decrease resets that
  // counter's baseline and emits no event for that counter.
  DecisionPublication Decode(const HostDataLink::BehaviorData& value,
                             bool ready = true) {
    DecisionPublication result;
    if (!ready || !std::isfinite(value.scan_yaw_min_rad) ||
        !std::isfinite(value.scan_yaw_max_rad) ||
        !std::isfinite(value.tunnel_align_angle_rad)) {
      ++rejected_count_;
      return result;
    }
    result.accepted = true;
    if (!seen_) {
      seen_ = true;
    } else {
      result.buy_bullet_num = Delta(value.ammo_purchase_request, ammo_);
      result.remote_buy_bullet_times =
          Delta(value.remote_ammo_request, remote_ammo_);
      result.remote_buy_hp_times =
          Delta(value.remote_health_request, remote_hp_);
      const bool ammo_rollback = value.ammo_purchase_request < ammo_;
      const bool remote_ammo_rollback =
          value.remote_ammo_request < remote_ammo_;
      const bool remote_hp_rollback = value.remote_health_request < remote_hp_;
      const bool revive_rollback = value.revive_request < revive_ ||
                                   value.remote_revive_request < remote_revive_;
      result.publish_buy_bullet_num =
          !ammo_rollback && result.buy_bullet_num != 0U;
      result.publish_remote_buy_bullet_times =
          !remote_ammo_rollback && result.remote_buy_bullet_times != 0U;
      result.publish_remote_buy_hp_times =
          !remote_hp_rollback && result.remote_buy_hp_times != 0U;
      result.publish_buy_resurrection =
          !revive_rollback && (value.revive_request > revive_ ||
                               value.remote_revive_request > remote_revive_);
      result.buy_resurrection = result.publish_buy_resurrection;
    }
    ammo_ = value.ammo_purchase_request;
    remote_ammo_ = value.remote_ammo_request;
    remote_hp_ = value.remote_health_request;
    revive_ = value.revive_request;
    remote_revive_ = value.remote_revive_request;
    return result;
  }
  uint32_t RejectedCount() const { return rejected_count_; }

 private:
  template <typename T>
  static T Delta(T value, T previous) {
    return value >= previous ? static_cast<T>(value - previous) : T{};
  }
  uint16_t ammo_{};
  uint8_t remote_ammo_{}, remote_hp_{}, revive_{}, remote_revive_{};
  uint32_t rejected_count_{};
  bool seen_{};
};

template <typename Sink>
bool DispatchDecision(const DecisionPublication& value, Sink& sink) {
  if (!value.accepted) return false;
  if (value.publish_buy_bullet_num)
    sink.PublishBuyBulletNum(value.buy_bullet_num);
  if (value.publish_remote_buy_bullet_times)
    sink.PublishRemoteBuyBulletTimes(value.remote_buy_bullet_times);
  if (value.publish_remote_buy_hp_times)
    sink.PublishRemoteBuyHpTimes(value.remote_buy_hp_times);
  if (value.publish_buy_resurrection)
    sink.PublishBuyResurrection(value.buy_resurrection);
  return true;
}

}  // namespace Pldx::HostDataLinkDetail

#include "CMD.hpp"
#include "Referee.hpp"
#include "libxr.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "timebase.hpp"
#include "timer.hpp"

namespace Pldx::HostDataLinkDetail {
inline CMD::Data MakeAIChassis(const HostDataLink::ChassisTarget& command,
                               bool fresh) {
  CMD::Data value{};
  value.ctrl_source = CMD::ControlSource::CTRL_SOURCE_AI;
  if (fresh) {
    value.chassis.vx = command.vx_mps;
    value.chassis.vy = command.vy_mps;
    value.chassis.wz = command.wz_rad_s;
    value.chassis_online = true;
  }
  return value;
}
}  // namespace Pldx::HostDataLinkDetail

class HostData {
 public:
  /// @brief 监控循环入口，由静态装配的监控循环调用。
  void OnMonitor() {}

  HostData(
      CMD& cmd, LibXR::UART& navigation_uart, LibXR::UART& vision_uart,
      LibXR::RamFS& ramfs, const char* gyro_topic_name,
      const char* euler_topic_name, const char* launcher_topic_name,
      const char* referee_topic_name, uint32_t task_stack_depth,
      LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::MEDIUM,
      const char* pitch_topic_name = "pitchmotor_angle",
      const char* yaw_topic_name = "yawmotor_angle");

 private:
  static void ThreadFunc(HostData* self) {
    auto& gyro = self->gyro_subscriber_;
    auto& euler = self->euler_subscriber_;
    auto& launcher = self->launcher_subscriber_;
    auto& referee = self->referee_subscriber_;
    auto last_time = LibXR::Timebase::GetMilliseconds();
    while (true) {
      self->talos_link_->Poll();
      {
        LibXR::Mutex::LockGuard lock(self->mutex_);
        if (gyro.Available()) {
          self->gyro_ = gyro.GetData();
          gyro.StartWaiting();
        }
        if (euler.Available()) {
          self->euler_ = euler.GetData();
          self->euler_time_us_ = euler.GetTimestamp();
          euler.StartWaiting();
        }
        if (launcher.Available()) {
          self->bullet_speed_ = launcher.GetData().ld.bullet_speed;
          launcher.StartWaiting();
        }
        if (referee.Available()) {
          self->color_ = referee.GetData().robot_status.robot_id >= 101
                             ? Pldx::Talos::Color::BLUE
                             : Pldx::Talos::Color::RED;
          referee.StartWaiting();
        }
      }
      self->CheckVisionTimeout();
      self->SendFeedback();
      self->thread_.SleepUntil(last_time, 1);
    }
  }

  void CheckVisionTimeout() {
    LibXR::Mutex::LockGuard submit_lock(submit_mutex_);
    CMD::Data data{};
    bool expired = false;
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      if (ai_data_.gimbal_online &&
          (Now() - last_vision_time_).ToMillisecond() >
              Pldx::HostDataLinkDetail::COMMAND_TIMEOUT_MS) {
        ai_data_.gimbal_online = false;
        ai_data_.gimbal = {};
        ai_data_.launcher = {};
        data = ai_data_;
        expired = true;
      }
    }
    if (expired) cmd_->FeedAI(data);
  }

  void OnVision(const Pldx::Talos::VisionInput& input) {
    LibXR::Mutex::LockGuard submit_lock(submit_mutex_);
    CMD::Data data{};
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      const auto& target = input.frame.data;
      ai_data_.gimbal.yaw = target.target_yaw;
      ai_data_.gimbal.pit = input.simple ? euler_.Pitch() : target.target_pitch;
      ai_data_.gimbal.yaw_dot = target.ref_yaw_v;
      ai_data_.gimbal.pit_dot = target.ref_pitch_v;
      ai_data_.gimbal.yaw_ddot = target.ref_yaw_a;
      ai_data_.gimbal.pit_ddot = target.ref_pitch_a;
      ai_data_.gimbal.yaw_source_time_us = input.received_time_us;
      ai_data_.gimbal.pit_source_time_us =
          input.simple ? std::min(input.received_time_us, euler_time_us_)
                       : input.received_time_us;
      ai_data_.gimbal_online = true;
      ai_data_.launcher.isfire = target.fire_advice;
      last_vision_time_ = Now();
      data = ai_data_;
    }
    cmd_->FeedAI(data);
  }
  void SendFeedback() {
    Pldx::Talos::ReceiveImuData frame{};
    frame.time_stamp =
        static_cast<uint32_t>(LibXR::Timebase::GetMilliseconds());
    frame.data.self_color = color_;
    frame.data.bullet_speed = bullet_speed_;
    frame.data.yaw = euler_.Yaw();
    frame.data.pitch = euler_.Pitch();
    frame.data.roll = euler_.Roll();
    frame.data.yaw_vel = gyro_.z();
    frame.data.pitch_vel = gyro_.y();
    frame.data.roll_vel = gyro_.x();
    LibXR::WriteOperation op;
    const auto IMU_RESULT = talos_link_->Send(frame, op);
    UNUSED(IMU_RESULT);
    if (frame.time_stamp - last_capabilities_time_ms_ >= 100U) {
      Pldx::Talos::ReceiveCapabilitiesData capabilities{};
      capabilities.time_stamp = frame.time_stamp;
      capabilities.data.following =
          cmd_->GetGimbalCtrlMode() == CMD::Mode::CMD_AUTO_CTRL;
      const auto RESULT = talos_link_->Send(capabilities, op);
      if (RESULT == LibXR::ErrorCode::OK)
        last_capabilities_time_ms_ = frame.time_stamp;
    }
  }

  static LibXR::MillisecondTimestamp Now() {
    return LibXR::Timebase::GetMilliseconds();
  }
  template <typename Data, void (HostData::*Method)(const Data&)>
  void RegisterCallback(LibXR::Topic& topic) {
    auto cb = LibXR::Topic::Callback::Create(
        [](bool in_isr, HostData* self,
           const LibXR::Topic::RawMessageView& message) {
          ASSERT(!in_isr);
          if (in_isr) return;
          if (message.payload.addr_ == nullptr ||
              message.payload.size_ != sizeof(Data))
            return;
          Data data{};
          LibXR::Memory::FastCopy(&data, message.payload.addr_, sizeof(data));
          (self->*Method)(data);
        },
        this);
    topic.RegisterCallback(cb);
  }
  template <void (HostData::*Method)(const Pldx::HostDataLink::ChassisTarget&)>
  void RegisterRawCallback(LibXR::Topic& topic) {
    auto cb = LibXR::Topic::Callback::Create(
        [](bool in_isr, HostData* self,
           const LibXR::Topic::RawMessageView& message) {
          ASSERT(!in_isr);
          if (in_isr) return;
          if (message.timestamp == 0U ||
              !Pldx::HostDataLinkDetail::ChassisPayloadValid(message.payload)) {
            return;
          }
          Pldx::HostDataLink::ChassisTarget value{};
          LibXR::Memory::FastCopy(&value, message.payload.addr_, sizeof(value));
          (self->*Method)(value);
        },
        this);
    topic.RegisterCallback(cb);
  }
  template <void (HostData::*Method)(const Pldx::HostDataLink::BehaviorData&)>
  void RegisterRawCallback(LibXR::Topic& topic) {
    auto cb = LibXR::Topic::Callback::Create(
        [](bool in_isr, HostData* self,
           const LibXR::Topic::RawMessageView& message) {
          ASSERT(!in_isr);
          if (in_isr) return;
          if (message.timestamp == 0U ||
              !Pldx::HostDataLinkDetail::BehaviorPayloadValid(
                  message.payload)) {
            return;
          }
          Pldx::HostDataLink::BehaviorData value{};
          LibXR::Memory::FastCopy(&value, message.payload.addr_, sizeof(value));
          (self->*Method)(value);
        },
        this);
    topic.RegisterCallback(cb);
  }
  template <typename Data, void (HostData::*Method)(const Data&)>
  void RegisterNamedCallback(const char* name) {
    LibXR::Topic topic(LibXR::Topic::FindOrCreate<Data>(name));
    RegisterCallback<Data, Method>(topic);
  }
  void OnChassis(const Pldx::HostDataLink::ChassisTarget& value) {
    LibXR::Mutex::LockGuard submit_lock(submit_mutex_);
    CMD::Data data{};
    bool submit = false;
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      const auto NOW = Now();
      if (tracker_.Observe(value, NOW)) {
        ai_data_.chassis =
            Pldx::HostDataLinkDetail::MakeAIChassis(value, true).chassis;
        ai_data_.chassis_online = true;
        submit = true;
      } else if (ai_data_.chassis_online) {
        ai_data_.chassis_online = false;
        ai_data_.chassis = {};
        submit = true;
      }
      if (submit) data = ai_data_;
    }
    if (submit) cmd_->FeedAI(data);
  }
  void CheckChassisTimeout() {
    LibXR::Mutex::LockGuard submit_lock(submit_mutex_);
    CMD::Data data{};
    bool submit = false;
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      const auto now = Now();
      if (ai_data_.chassis_online && !tracker_.CommandFresh(now)) {
        ai_data_.chassis_online = false;
        ai_data_.chassis = {};
        data = ai_data_;
        submit = true;
      }
    }
    if (submit) cmd_->FeedAI(data);

    LibXR::Mutex::LockGuard lock(mutex_);
    const auto now = Now();
    bool changed = false;
    if (chassis_imu_yaw_valid_ &&
        (now - chassis_yaw_time_).ToMillisecond() > 250U) {
      chassis_imu_yaw_valid_ = false;
      changed = true;
    }
    if (capacitor_capacity_valid_ &&
        (now - capacitor_time_).ToMillisecond() > 300U) {
      capacitor_capacity_valid_ = false;
      changed = true;
    }
    if (tunnel_align_active_ && (now - behavior_time_).ToMillisecond() > 250U) {
      tunnel_align_active_ = false;
      changed = true;
    }
    if (changed) PublishOffline();
    if (RefreshGimbalFeedback(Now()))
      gimbal_feedback_topic_.Publish(gimbal_feedback_);
  }
  void OnBehavior(const Pldx::HostDataLink::BehaviorData& value) {
    Pldx::HostDataLinkDetail::DecisionPublication publication;
    bool send_stance = false;
    {
      LibXR::Mutex::LockGuard submit_lock(submit_mutex_);
      CMD::Data data{};
      {
        LibXR::Mutex::LockGuard lock(mutex_);
        publication = decision_.Decode(value);
        if (!publication.accepted) return;
        ai_data_.chassis_motion = value.use_gyro_mode
                                      ? CMD::ChassisMotion::NAVIGATION_ROTOR
                                      : CMD::ChassisMotion::NAVIGATION;
        data = ai_data_;
        tunnel_align_active_ = value.tunnel_align_active;
        tunnel_align_angle_rad_ = value.tunnel_align_angle_rad;
        behavior_time_ = Now();
        const bool stance_matches =
            value.desire_stance == referee_stance_ &&
            (behavior_time_ - referee_stance_time_).ToMillisecond() <= 3000U;
        if (value.desire_stance >= 1U && value.desire_stance <= 3U &&
            !stance_matches &&
            (!stance_sent_ ||
             (behavior_time_ - stance_sent_time_).ToMillisecond() >= 1000U)) {
          stance_sent_ = true;
          stance_sent_time_ = behavior_time_;
          send_stance = true;
        }
        PublishOffline();
      }
      cmd_->FeedAI(data);
    }
    bool use_capacitor = value.use_capacitor;
    use_capacitor_topic_.Publish(use_capacitor);
    auto lifter_target =
        static_cast<Pldx::LifterPosition>(value.desire_lifter_pos);
    if (lifter_target == Pldx::LifterPosition::TOP ||
        lifter_target == Pldx::LifterPosition::BOTTOM) {
      lifter_target_topic_.Publish(lifter_target);
    }
    if (send_stance) {
      uint8_t requested_stance = value.desire_stance;
      sentry_state_topic_.Publish(requested_stance);
    }
    Sink sink(*this);
    Pldx::HostDataLinkDetail::DispatchDecision(publication, sink);
  }
  void OnLauncherFeedback(const Pldx::HostDataLink::GimbalFeedbackV1& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if ((value.valid_flags &
         static_cast<uint8_t>(~Pldx::HostDataLink::FEEDBACK_VALID_MASK)) != 0U)
      return;
    gimbal_feedback_.bullet_speed = value.bullet_speed_mps;
    gimbal_feedback_.bullet_count = value.bullet_count;
    constexpr uint8_t kLauncherFlags =
        Pldx::HostDataLink::FEEDBACK_BULLET_SPEED_VALID |
        Pldx::HostDataLink::FEEDBACK_BULLET_COUNT_VALID;
    gimbal_feedback_.valid_flags =
        static_cast<uint8_t>((gimbal_feedback_.valid_flags & ~kLauncherFlags) |
                             (value.valid_flags & kLauncherFlags));
    launcher_valid_flags_ =
        static_cast<uint8_t>(value.valid_flags & kLauncherFlags);
    launcher_feedback_seen_ = true;
    launcher_feedback_time_ = Now();
    PublishGimbalFeedback();
  }
  void OnChassisYaw(const float& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    chassis_imu_yaw_ = value;
    chassis_yaw_time_ = Now();
    PublishOffline();
  }
  void OnChassisYawValid(const bool& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    chassis_imu_yaw_valid_ = value;
    PublishOffline();
  }
  void OnCapacitorCapacity(const uint8_t& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (value <= 100U) {
      capacitor_capacity_ = value;
      capacitor_time_ = Now();
    } else {
      capacitor_capacity_valid_ = false;
    }
    PublishOffline();
  }
  void OnCapacitorValid(const bool& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    capacitor_capacity_valid_ = value;
    PublishOffline();
  }
  void OnLifterFeedback(const Pldx::LifterFeedback& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    lifter_feedback_ = value;
  }
  void OnGimbalYaw(const float& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (!std::isfinite(value)) return;
    yawmotor_angle_ = value;
    gimbal_feedback_.yaw = value;
    yaw_feedback_time_ = Now();
    yaw_feedback_seen_ = true;
    gimbal_feedback_.valid_flags |= Pldx::HostDataLink::FEEDBACK_YAW_VALID;
    PublishGimbalFeedback();
    PublishOffline();
  }
  void OnGimbalPitch(const float& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (!std::isfinite(value)) return;
    gimbal_feedback_.pitch = value;
    pitch_feedback_time_ = Now();
    pitch_feedback_seen_ = true;
    gimbal_feedback_.valid_flags |= Pldx::HostDataLink::FEEDBACK_PITCH_VALID;
    PublishGimbalFeedback();
  }
  void OnGimbalYawOmega(const float& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (!std::isfinite(value)) return;
    gimbal_feedback_.yaw_velocity = value;
    yaw_omega_time_ = Now();
    yaw_omega_seen_ = true;
    PublishGimbalFeedback();
  }
  void OnGimbalPitchOmega(const float& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    if (!std::isfinite(value)) return;
    gimbal_feedback_.pitch_velocity = value;
    pitch_omega_time_ = Now();
    pitch_omega_seen_ = true;
    PublishGimbalFeedback();
  }
  void OnGimbalMode(const uint8_t& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    gimbal_feedback_.gimbal_mode = value;
    gimbal_feedback_.valid_flags |=
        Pldx::HostDataLink::FEEDBACK_GIMBAL_MODE_VALID;
    PublishGimbalFeedback();
  }
  void OnVisionTask(const uint8_t& value) {
    LibXR::Mutex::LockGuard lock(mutex_);
    gimbal_feedback_.vision_task = value;
    vision_feedback_time_ = Now();
    vision_feedback_seen_ = true;
    gimbal_feedback_.valid_flags |=
        Pldx::HostDataLink::FEEDBACK_VISION_TASK_VALID;
    PublishGimbalFeedback();
  }
  void PublishGimbalFeedback() {
    const auto NOW = Now();
    RefreshGimbalFeedback(NOW);
    gimbal_feedback_topic_.Publish(gimbal_feedback_);
  }
  bool RefreshGimbalFeedback(LibXR::MillisecondTimestamp now) {
    const uint8_t previous = gimbal_feedback_.valid_flags;
    uint8_t flags = previous & Pldx::HostDataLink::FEEDBACK_GIMBAL_MODE_VALID;
    const auto fresh = [now](LibXR::MillisecondTimestamp seen, bool has_seen) {
      return has_seen &&
             (now - seen).ToMillisecond() <=
                 Pldx::HostDataLinkDetail::FEEDBACK_FIELD_TIMEOUT_MS;
    };
    if (fresh(yaw_feedback_time_, yaw_feedback_seen_))
      flags |= Pldx::HostDataLink::FEEDBACK_YAW_VALID;
    if (fresh(pitch_feedback_time_, pitch_feedback_seen_))
      flags |= Pldx::HostDataLink::FEEDBACK_PITCH_VALID;
    if (fresh(vision_feedback_time_, vision_feedback_seen_))
      flags |= Pldx::HostDataLink::FEEDBACK_VISION_TASK_VALID;
    if (fresh(launcher_feedback_time_, launcher_feedback_seen_))
      flags |= launcher_valid_flags_;
    if (Pldx::HostDataLinkDetail::AngularVelocityFresh(
            now, yaw_omega_time_, pitch_omega_time_, yaw_omega_seen_,
            pitch_omega_seen_) &&
        std::isfinite(gimbal_feedback_.yaw_velocity) &&
        std::isfinite(gimbal_feedback_.pitch_velocity)) {
      flags |= Pldx::HostDataLink::FEEDBACK_ANGULAR_VELOCITY_VALID;
    }
    gimbal_feedback_.valid_flags = flags;
    return flags != previous;
  }
  void PublishOffline() {
    Pldx::HostDataLink::SentryInfoOffline info{};
    info.yaw_camerainit_to_gimbal =
        Pldx::HostDataLinkDetail::YawRadToCamerainitDeg(yawmotor_angle_);
    info.lifter_current_pos = static_cast<uint8_t>(lifter_feedback_.position);
    info.is_transformable = lifter_feedback_.is_transformable;
    info.transform_state = lifter_feedback_.transform_percent;
    info.chassis_imu_yaw = chassis_imu_yaw_valid_
                               ? chassis_imu_yaw_
                               : std::numeric_limits<float>::quiet_NaN();
    // 255 is the ABI-preserving unknown sentinel; 0..100 are percent.
    info.capacitor_capacity =
        capacitor_capacity_valid_ ? capacitor_capacity_ : 255U;
    info.tunnel_yaw_aligned = Pldx::HostDataLinkDetail::IsTunnelYawAligned(
        chassis_imu_yaw_, tunnel_align_active_, tunnel_align_angle_rad_,
        chassis_imu_yaw_valid_);
    offline_info_topic_.Publish(info);
  }
  void OnReferee(const Referee::RobotGameRefereePack& source) {
    const auto fresh = [&source](uint16_t required) {
      return source.referee_online &&
             (source.source_fresh_mask & required) == required;
    };
    {
      LibXR::Mutex::LockGuard lock(mutex_);
      referee_stance_ = fresh(Referee::SOURCE_SENTRY_INFO)
                            ? source.sentry_info.CurrentStance()
                            : 0U;
      if (fresh(Referee::SOURCE_SENTRY_INFO) &&
          source.source_command_id ==
              static_cast<uint16_t>(
                  Referee::CommandID::REF_CMD_ID_SENTRY_DECISION)) {
        referee_stance_time_ = Now();
      }
    }
    Pldx::HostDataLink::GameInfo game{};
    game.game_time_remaining = source.game_status.stage_remain_time;
    game.coin_remaining = source.bullet_remain.coin_remain;
    game.game_status = static_cast<uint8_t>(source.game_status.game_progress);
    LibXR::Memory::FastCopy(&game.event_code, &source.field_event,
                            sizeof(game.event_code));
    const uint8_t id = source.robot_status.robot_id;
    const bool blue = id >= 101U && id <= 111U;
    const bool ids_valid = blue || (id >= 1U && id <= 11U);
    game.enemy_outpost_hp =
        blue ? source.robot_hp.r_outpost_hp : source.robot_hp.b_outpost_hp;
    game.enemy_base_hp = source.robot_hp.enemy_base_hp;
    game.ally_control_degree = source.robot_hp.ally_control_degree;
    game.enemy_control_degree = source.robot_hp.enemy_control_degree;
    if (ids_valid &&
        fresh(Referee::SOURCE_GAME_STATUS | Referee::SOURCE_BULLET_REMAIN |
              Referee::SOURCE_FIELD_EVENT | Referee::SOURCE_ROBOT_HP |
              Referee::SOURCE_ROBOT_STATUS))
      game_info_topic_.Publish(game);

    Pldx::HostDataLink::SentryInfoOnline online{};
    online.self_health = source.robot_status.remain_hp;
    online.bullets_remaining = source.bullet_remain.bullet_17_remain;
    online.cooling_value = source.robot_status.shooter_cooling_value;
    online.heat_limit = source.robot_status.shooter_heat_limit;
    online.current_heat = source.power_heat.launcher_id1_17_heat;
    const float unavailable = std::numeric_limits<float>::quiet_NaN();
    const bool position_valid = fresh(Referee::SOURCE_ROBOT_POS);
    online.sentry_pos_x = position_valid ? source.robot_pos.x : unavailable;
    online.sentry_pos_y = position_valid ? source.robot_pos.y : unavailable;
    online.speed_monitor_angle =
        position_valid ? source.robot_pos.angle : unavailable;
    if (fresh(Referee::SOURCE_SENTRY_INFO)) {
      online.sentry_info_1 = source.sentry_info.info_1;
      online.sentry_info_2 = source.sentry_info.info_2;
      online.sentry_info_3 = source.sentry_info.info_3;
    }
    // The 2027 0x0204 payload no longer carries energy percentage.
    online.energy_ratio = 255U;
    if (fresh(Referee::SOURCE_ROBOT_STATUS | Referee::SOURCE_BULLET_REMAIN |
              Referee::SOURCE_POWER_HEAT))
      online_info_topic_.Publish(online);

    if (fresh(Referee::SOURCE_ROBOT_HP | Referee::SOURCE_SENTRY_POS |
              Referee::SOURCE_ROBOT_STATUS) &&
        ids_valid) {
      Pldx::HostDataLink::TeamInfo info{};
      const uint8_t ids[4] = {static_cast<uint8_t>(blue ? 101U : 1U),
                              static_cast<uint8_t>(blue ? 102U : 2U),
                              static_cast<uint8_t>(blue ? 103U : 3U),
                              static_cast<uint8_t>(blue ? 104U : 4U)};
      const uint16_t hp[4] = {source.robot_hp.ally_1_robot_hp, 0U,
                              source.robot_hp.ally_3_robot_hp,
                              source.robot_hp.ally_4_robot_hp};
      const float xy[8] = {source.sentry_pos.hero_x,
                           source.sentry_pos.hero_y,
                           0.0f,
                           0.0f,
                           source.sentry_pos.standard_3_x,
                           source.sentry_pos.standard_3_y,
                           source.sentry_pos.standard_4_x,
                           source.sentry_pos.standard_4_y};
      for (size_t i = 0; i < 4; ++i) {
        // The former engineer HP word is reserved in 2027. Keep this wire slot
        // empty rather than inventing a robot with zero or reserved HP.
        if (i == 1U) continue;
        info.ally_status[i] = {ids[i], hp[i], xy[2 * i], xy[2 * i + 1]};
      }
      info.outpost_hp =
          blue ? source.robot_hp.b_outpost_hp : source.robot_hp.r_outpost_hp;
      info.base_hp = source.robot_hp.ally_base_hp;
      team_info_topic_.Publish(info);
    }
  }
  class Sink {
   public:
    explicit Sink(HostData& owner) : owner_(owner) {}
    void PublishBuyBulletNum(uint16_t v) {
      owner_.buy_bullet_topic_.Publish(v);
    }
    void PublishRemoteBuyBulletTimes(uint8_t v) {
      owner_.remote_bullet_topic_.Publish(v);
    }
    void PublishRemoteBuyHpTimes(uint8_t v) {
      owner_.remote_hp_topic_.Publish(v);
    }
    void PublishBuyResurrection(bool v) {
      owner_.resurrection_topic_.Publish(v);
    }

   private:
    HostData& owner_;
  };
  CMD::Data ai_data_{};
  LibXR::MillisecondTimestamp last_vision_time_{};
  uint32_t last_capabilities_time_ms_ = 0;
  LibXR::EulerAngle<float> euler_{};
  uint64_t euler_time_us_ = 0;
  Eigen::Matrix<float, 3, 1> gyro_{};
  Pldx::Talos::Color color_ = Pldx::Talos::Color::RED;
  float bullet_speed_{};

  bool tunnel_align_active_{};
  float tunnel_align_angle_rad_{};
  LibXR::MillisecondTimestamp behavior_time_{};
  uint8_t referee_stance_{};
  LibXR::MillisecondTimestamp referee_stance_time_{};
  LibXR::MillisecondTimestamp stance_sent_time_{};
  bool stance_sent_{};

  Pldx::HostDataLink::GimbalFeedback gimbal_feedback_{};
  LibXR::MillisecondTimestamp yaw_feedback_time_{}, pitch_feedback_time_{};
  LibXR::MillisecondTimestamp vision_feedback_time_{};
  LibXR::MillisecondTimestamp launcher_feedback_time_{};
  uint8_t launcher_valid_flags_{};
  bool yaw_feedback_seen_{}, pitch_feedback_seen_{};
  bool vision_feedback_seen_{}, launcher_feedback_seen_{};
  float yawmotor_angle_{};
  LibXR::MillisecondTimestamp yaw_omega_time_{};
  LibXR::MillisecondTimestamp pitch_omega_time_{};
  bool yaw_omega_seen_{};
  bool pitch_omega_seen_{};
  float chassis_imu_yaw_{};
  bool chassis_imu_yaw_valid_{};
  LibXR::MillisecondTimestamp chassis_yaw_time_{};
  uint8_t capacitor_capacity_{};
  bool capacitor_capacity_valid_{};
  LibXR::MillisecondTimestamp capacitor_time_{};
  Pldx::LifterFeedback lifter_feedback_{};

  Pldx::HostDataLinkDetail::ChassisCommandTracker tracker_;
  Pldx::HostDataLinkDetail::DecisionSequenceTracker decision_;

  CMD* cmd_;
  /* 先取得提交锁，再取得状态锁；调用 CMD 时释放状态锁。 */
  LibXR::Mutex submit_mutex_;
  LibXR::Mutex mutex_;
  LibXR::Topic chassis_topic_, behavior_topic_, team_info_topic_,
      game_info_topic_, online_info_topic_, offline_info_topic_,
      radar_info_topic_, gimbal_feedback_topic_, use_capacitor_topic_;
  LibXR::Topic lifter_target_topic_{
      LibXR::Topic::FindOrCreate<Pldx::LifterPosition>(
          Pldx::LIFTER_TARGET_TOPIC)};
  LibXR::Topic buy_bullet_topic_{
      LibXR::Topic::CreateTopic<uint16_t>("sentry_buy_bullet_num")};
  LibXR::Topic remote_bullet_topic_{
      LibXR::Topic::CreateTopic<uint8_t>("sentry_remote_buy_bullet_times")};
  LibXR::Topic remote_hp_topic_{
      LibXR::Topic::CreateTopic<uint8_t>("sentry_remote_buy_hp_times")};
  LibXR::Topic resurrection_topic_{
      LibXR::Topic::CreateTopic<bool>("sentry_buy_resurrection")};
  LibXR::Topic sentry_state_topic_{
      LibXR::Topic::FindOrCreate<uint8_t>("sentry_state")};
  LibXR::Topic vision_topic_, gyro_topic_, euler_topic_, launcher_topic_,
      referee_topic_;
  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_subscriber_;
  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_subscriber_;
  LibXR::Topic::ASyncSubscriber<Referee::LauncherPack> launcher_subscriber_;
  LibXR::Topic::ASyncSubscriber<Referee::RobotGameRefereePack>
      referee_subscriber_;
  std::optional<TalosLink> talos_link_;
  std::optional<NavLink> nav_link_;
  LibXR::Thread thread_;
};

inline HostData::HostData(
    CMD& cmd, LibXR::UART& navigation_uart, LibXR::UART& vision_uart,
    LibXR::RamFS& ramfs, const char* gyro_topic_name,
    const char* euler_topic_name, const char* launcher_topic_name,
    const char* referee_topic_name, uint32_t task_stack_depth,
    LibXR::Thread::Priority thread_priority, const char* pitch_topic_name,
    const char* yaw_topic_name)
    : cmd_(&cmd),
      chassis_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::ChassisTarget>(
              "nav_data")),
      behavior_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::BehaviorData>(
              "behavior_data")),
      team_info_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::TeamInfo>("team_info")),
      game_info_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::GameInfo>("game_info")),
      online_info_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::SentryInfoOnline>(
              "online_info")),
      offline_info_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::SentryInfoOffline>(
              "offline_info")),
      radar_info_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::RadarInfo>(
              "radar_info")),
      gimbal_feedback_topic_(
          LibXR::Topic::CreateTopic<Pldx::HostDataLink::GimbalFeedback>(
              Pldx::HostDataLink::GIMBAL_FEEDBACK_TOPIC)),
      use_capacitor_topic_(
          LibXR::Topic::CreateTopic<bool>("use_capacitor", nullptr, false)),
      vision_topic_(LibXR::Topic::FindOrCreate<Pldx::Talos::VisionInput>(
          Pldx::Talos::VISION_INPUT_TOPIC)),
      gyro_topic_(LibXR::Topic::FindOrCreate<Eigen::Matrix<float, 3, 1>>(
          gyro_topic_name)),
      euler_topic_(LibXR::Topic::FindOrCreate<LibXR::EulerAngle<float>>(
          euler_topic_name)),
      launcher_topic_(LibXR::Topic::FindOrCreate<Referee::LauncherPack>(
          launcher_topic_name)),
      referee_topic_(LibXR::Topic::FindOrCreate<Referee::RobotGameRefereePack>(
          referee_topic_name)),
      gyro_subscriber_(gyro_topic_),
      euler_subscriber_(euler_topic_),
      launcher_subscriber_(launcher_topic_),
      referee_subscriber_(referee_topic_) {
  ai_data_.ctrl_source = CMD::ControlSource::CTRL_SOURCE_AI;
  gyro_subscriber_.StartWaiting();
  euler_subscriber_.StartWaiting();
  launcher_subscriber_.StartWaiting();
  referee_subscriber_.StartWaiting();
  RegisterCallback<Pldx::Talos::VisionInput, &HostData::OnVision>(
      vision_topic_);
  RegisterRawCallback<&HostData::OnChassis>(chassis_topic_);
  RegisterRawCallback<&HostData::OnBehavior>(behavior_topic_);
  RegisterNamedCallback<Referee::RobotGameRefereePack, &HostData::OnReferee>(
      referee_topic_name);
  RegisterNamedCallback<Pldx::HostDataLink::GimbalFeedbackV1,
                        &HostData::OnLauncherFeedback>(
      Pldx::HostDataLink::LAUNCHER_FEEDBACK_TOPIC);
  RegisterNamedCallback<float, &HostData::OnGimbalYaw>(yaw_topic_name);
  RegisterNamedCallback<float, &HostData::OnGimbalPitch>(pitch_topic_name);
  RegisterNamedCallback<float, &HostData::OnGimbalYawOmega>("yawmotor_omega");
  RegisterNamedCallback<float, &HostData::OnGimbalPitchOmega>(
      "pitchmotor_omega");
  RegisterNamedCallback<uint8_t, &HostData::OnGimbalMode>("gimbal_mode");
  RegisterNamedCallback<uint8_t, &HostData::OnVisionTask>("vision_task");
  RegisterNamedCallback<float, &HostData::OnChassisYaw>("chassis_imu_yaw");
  RegisterNamedCallback<bool, &HostData::OnChassisYawValid>(
      "chassis_imu_yaw_valid");
  RegisterNamedCallback<uint8_t, &HostData::OnCapacitorCapacity>(
      "chassis_capacitor_capacity");
  RegisterNamedCallback<bool, &HostData::OnCapacitorValid>(
      "chassis_capacitor_valid");
  RegisterNamedCallback<Pldx::LifterFeedback, &HostData::OnLifterFeedback>(
      Pldx::LIFTER_FEEDBACK_TOPIC);
  UNUSED(pitch_topic_name);
  UNUSED(yaw_topic_name);
  // Transport constructors may start receiving; every callback above is ready.
  talos_link_.emplace(vision_uart);
  nav_link_.emplace(navigation_uart, ramfs);
  auto timeout_timer = LibXR::Timer::CreateTask(
      +[](HostData* self) { self->CheckChassisTimeout(); }, this, 5);
  LibXR::Timer::Add(timeout_timer);
  LibXR::Timer::Start(timeout_timer);
  thread_.Create(this, ThreadFunc, "HostData", task_stack_depth,
                 thread_priority);
}
