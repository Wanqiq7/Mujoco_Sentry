#include "Gimbal.hpp"

#include <iostream>
#include <stdexcept>

#include "runtime.hpp"

class SimMotor final : public Motor {
 public:
  Feedback feedback{};
  MotorCmd command{};
  unsigned controls = 0;
  SimMotor() { feedback.state = 1; }
  void Enable() override { feedback.state = 1; }
  void Disable() override { feedback.state = 0; }
  void Relax() override { command = {}; }
  LibXR::ErrorCode Update() override { return LibXR::ErrorCode::OK; }
  bool IsOnline() const override { return true; }
  const Feedback& GetFeedback() override { return feedback; }
  void Control(const MotorCmd& value) override {
    command = value;
    ++controls;
  }
  void ClearError() override { feedback.error_id = 0; }
  void SaveZeroPoint() override {}
};
int main() try {
  sentry::Runtime runtime;
  CMD cmd;
  SimMotor pitch, big, small, fold;
  auto euler = LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>("gimbal_euler");
  auto gyro = LibXR::Topic::CreateTopic<Eigen::Vector3f>("gimbal_gyro");
  auto be = LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>("big_yaw_euler");
  auto bg = LibXR::Topic::CreateTopic<Eigen::Vector3f>("base_gyro");
  Gimbal::Param p{};
  p.task_stack_depth = 65536;
  p.thread_priority = LibXR::Thread::Priority::LOW;
  Gimbal::ControlParam c{};
  c.yaw_smc = {.c = 16, .k = 24, .epsilon = 3, .sat_boundary = .1};
  c.syaw_smc = c.yaw_smc;
  c.pid_pit_angle = {.k = 1, .p = 22, .out_limit = 15, .cycle = true};
  c.pid_pit_omega = {.k = 1, .p = .42, .i = 1.2, .i_limit = 2, .out_limit = 10};
  p.manual = p.auto_aim = c;
  p.j_yaw = .17313183;
  p.j_syaw = .0198439;
  p.j_pit = .01609;
  p.yaw_torque_limit_nm = 12;
  p.syaw_torque_limit_nm = 2.223;
  p.euler_topic_name = "gimbal_euler";
  p.gyro_topic_name = "gimbal_gyro";
  p.gimbal_cmd_topic_name = "gimbal_cmd";
  p.patrol = {.big_yaw_period_s = 4,
              .small_yaw_amplitude_rad = .61086524,
              .small_yaw_period_s = 1.5,
              .pitch_amplitude_rad = .34906585,
              .pitch_period_s = 1.15,
              .pitch_turn_fraction = .2,
              .big_yaw_euler_topic_name = "big_yaw_euler",
              .big_yaw_gyro_topic_name = "base_gyro"};
  Gimbal gimbal(cmd, pitch, big, small, fold, p);
  runtime.tick(1000);
  CMD::Data rc{}, ai{};
  rc.chassis_online = rc.gimbal_online = true;
  ai.gimbal_online = true;
  cmd.FeedRC(CMD::RCInputSource::RC_INPUT_ET08A, rc);
  cmd.SetCtrlMode(CMD::Mode::CMD_AUTO_CTRL);
  cmd.FeedAI(ai);
  gimbal.GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL));
  for (uint64_t t = 2000; t < 100000; t += 1000) {
    for (auto* m : {&pitch, &big, &small, &fold}) {
      m->feedback.received_time_us = t;
      ++m->feedback.sequence;
    }
    LibXR::EulerAngle<float> angles{};
    Eigen::Vector3f rates = Eigen::Vector3f::Zero();
    euler.Publish(angles);
    gyro.Publish(rates);
    be.Publish(angles);
    bg.Publish(rates);
    cmd.FeedRC(CMD::RCInputSource::RC_INPUT_ET08A, rc);
    cmd.FeedAI(ai);
    runtime.tick(t);
  }
  if (big.controls < 10 || small.controls < 10)
    throw std::runtime_error("Production Gimbal did not issue motor commands");
  if (!std::isfinite(big.command.torque) || big.command.torque == 0)
    throw std::runtime_error("Production controller produced no tracking torque");
  std::cout << "Real Gimbal ran " << big.controls << " cycles, torque=" << big.command.torque
            << ", tasks=" << runtime.task_count() << '\n';
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
