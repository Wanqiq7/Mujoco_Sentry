#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "DMMotor.hpp"
#include "Gimbal.hpp"
#include "RMMotor.hpp"
#include "host_runtime.hpp"
#include "plant.hpp"
#include PITCH_VALIDATION_CONFIG_HEADER

namespace {
auto& runtime = HostTest::Runtime::Get();
void Check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}
struct Fixture {
  CMD cmd;
  BenchMotor pitch, big, fold;
  BenchMotor small{true};
  Gimbal::Param param = ValidationParam();
  LibXR::Topic euler = LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>("gimbal_euler");
  LibXR::Topic gyro = LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>("gimbal_gyro");
  LibXR::Topic big_euler = LibXR::Topic::CreateTopic<LibXR::EulerAngle<float>>("big_yaw_euler");
  LibXR::Topic big_gyro = LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>("base_gyro");
  Gimbal gimbal{cmd, pitch, big, small, fold, param};
  CMD::Data rc{};
  std::array<float, 4> sensor{};
  uint64_t sensor_time_us = 0;
  bool fresh = true;
  uint64_t frozen_fold_time = 0;
  Fixture() {
    runtime.set_time_us(1000000);
    fold.feedback.position = param.fold_top_rad;
    fold.feedback.abs_angle = param.fold_top_rad;
    rc.gimbal_online = rc.chassis_online = true;
    Publish();
  }
  void Publish() {
    cmd.FeedRC(CMD::RCInputSource::RC_INPUT_ET08A, rc);
    if (!fresh) return;
    for (auto* m : {&pitch, &big, &small, &fold}) {
      m->feedback.received_time_us = runtime.now_us();
      ++m->feedback.sequence;
    }
    if (frozen_fold_time) fold.feedback.received_time_us = frozen_fold_time;
    pitch.feedback.position = pitch.feedback.abs_angle = param.pit_zero + sensor[1];
    pitch.feedback.omega = sensor[3];
    const uint64_t source_time = sensor_time_us ? sensor_time_us : runtime.now_us();
    pitch.feedback.received_time_us = source_time;
    LibXR::EulerAngle<float> angles(0, -sensor[0], 0), base;
    euler.Publish(angles, LibXR::MicrosecondTimestamp(source_time));
    Eigen::Matrix<float, 3, 1> angular{0, -sensor[2], 0};
    gyro.Publish(angular, LibXR::MicrosecondTimestamp(source_time));
    big_euler.Publish(base);
    angular.setZero();
    big_gyro.Publish(angular);
  }
  void Run(const std::function<void(unsigned)>& after) {
    unsigned cycle = 0;
    auto previous = std::array{pitch.Actions(), big.Actions(), small.Actions(), fold.Actions()};
    runtime.run(Gimbal::ThreadFunc, &gimbal, {.sleep = [&](const HostTest::Runtime::Sleep&) {
                  const auto current =
                      std::array{pitch.Actions(), big.Actions(), small.Actions(), fold.Actions()};
                  if (gimbal.GetNeuralStatus().interlock)
                    for (size_t i = 0; i < current.size(); ++i)
                      Check(current[i] - previous[i] <= 1,
                            "multiple motor actions in one bench cycle");
                  after(cycle++);
                  previous = {pitch.Actions(), big.Actions(), small.Actions(), fold.Actions()};
                  runtime.advance_us(1000);
                  Publish();
                }});
  }
};

class RecordingCan final : public LibXR::CAN {
 public:
  std::vector<ClassicPack> sent;
  bool full = false;
  LibXR::ErrorCode SetConfig(const Configuration&) override { return LibXR::ErrorCode::OK; }
  uint32_t GetClockFreq() const override { return 100000000; }
  LibXR::ErrorCode AddMessage(const ClassicPack& frame) override {
    if (full) return LibXR::ErrorCode::FULL;
    sent.push_back(frame);
    return LibXR::ErrorCode::OK;
  }
  void Receive(const ClassicPack& frame) { OnMessage(frame, true); }
};

int DriverFrames() {
  runtime.set_time_us(1000000);
  RecordingCan bus;
  DMMotor motor(bus);
  motor.Control({.mode = Motor::ControlMode::MODE_TORQUE, .torque = 1.0f});
  Check(bus.sent.size() == 1 && bus.sent[0].id == 1 && bus.sent[0].dlc == 8,
        "formal DM4310 torque frame header");
  const std::array<uint8_t, 8> expected{0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0xCC};
  Check(std::equal(expected.begin(), expected.end(), bus.sent[0].data),
        "formal DM4310 torque frame payload");
  motor.Disable();
  Check(bus.sent[1].data[7] == 0xFD && std::all_of(bus.sent[1].data, bus.sent[1].data + 7,
                                                   [](uint8_t value) { return value == 0xFF; }),
        "formal disable frame");
  const LibXR::CAN::ClassicPack feedback{.id = 0x11,
                                         .type = LibXR::CAN::Type::STANDARD,
                                         .dlc = 8,
                                         .data = {0x11, 0x90, 0x00, 0xA0, 0x07, 0xFF, 40, 42}};
  bus.Receive(feedback);
  Check(motor.Update() == LibXR::ErrorCode::OK, "formal driver rejected feedback");
  const auto& decoded = motor.GetFeedback();
  Check(decoded.state == 1 && decoded.error_id == 0 && decoded.temp == 42 &&
            decoded.received_time_us == 1000000 && std::fabs(decoded.position - 0.7855f) < 0.001f &&
            std::fabs(decoded.omega - 7.5092f) < 0.001f,
        "formal feedback decode/state/timestamp");
  RecordingCan rm_bus;
  RMMotor rm(rm_bus,
             {.model = RMMotor::Model::MOTOR_GM6020, .reverse = false, .feedback_id = 0x205});
  rm.Control({.mode = Motor::ControlMode::MODE_CURRENT, .velocity = 0.1f});
  const auto sent_before_full = rm_bus.sent.size();
  rm_bus.full = true;
  rm.Disable();
  Check(rm_bus.sent.size() == sent_before_full, "full CAN queue accepted a frame");
  rm_bus.full = false;
  rm.Disable();
  Check(rm_bus.sent.back().id == 0x1FE &&
            std::all_of(rm_bus.sent.back().data, rm_bus.sent.back().data + 8,
                        [](uint8_t value) { return value == 0; }),
        "GM6020 zero-current frame");
  rm_bus.Receive({.id = 0x205,
                  .type = LibXR::CAN::Type::STANDARD,
                  .dlc = 8,
                  .data = {0, 0, 0, 0, 0, 0, 30, 0}});
  rm.Update();
  Check(rm.GetFeedback().state == 1 && rm.GetFeedback().received_time_us == 1000000 &&
            rm.GetFeedback().torque == 0,
        "GM6020 uses current feedback, not a disabled bit");
  return 0;
}

int Vectors(const std::string& path, const std::string& digest) {
  PitchNeural net(PitchPolicySelection::Get());
  Check(net.Valid(), "invalid candidate model");
  Check(digest == net.GetModel()->digest, "wrong compiled policy digest");
  std::ifstream stream(path);
  Check(stream.good(), "missing vector file");
  std::string line;
  unsigned count = 0;
  float max_error = 0;
  while (std::getline(stream, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream input(line);
    float raw[8], normalized[8], h1[32], h2[32], action, torque;
    for (auto& x : raw) input >> x;
    for (auto& x : normalized) input >> x;
    for (auto& x : h1) input >> x;
    for (auto& x : h2) input >> x;
    input >> action >> torque;
    Check(!input.fail(), "bad vector row");
    const auto output = net.Calculate(raw);
    Check(output.valid, "finite vector rejected");
    const auto near = [](float actual, float expected) {
      return std::fabs(actual - expected) <= 1e-5f + 1e-5f * std::fabs(expected);
    };
    for (unsigned i = 0; i < 8; ++i)
      Check(near(net.Normalized()[i], normalized[i]), "normalization mismatch");
    for (unsigned i = 0; i < 32; ++i) {
      Check(near(net.Hidden1()[i], h1[i]), "hidden layer 1 mismatch");
      Check(near(net.Hidden2()[i], h2[i]), "hidden layer 2 mismatch");
    }
    Check(near(output.raw_action, action), "raw action mismatch");
    max_error = std::max(max_error, std::fabs(output.torque_nm - torque));
    ++count;
  }
  Check(count == 1024 && max_error <= 1e-4f, "torque tolerance or vector count");
  float invalid[8]{};
  invalid[0] = std::numeric_limits<float>::quiet_NaN();
  Check(!net.Calculate(invalid).valid, "NaN accepted");
  std::cout << "{\"vectors\":" << count << ",\"max_error_nm\":" << max_error << "}\n";
  return 0;
}

int SafetyRecovery(const std::string& test) {
  Fixture f;
  unsigned submissions = 0;
  std::array<unsigned, 4> stops{};
  try {
    f.Run([&](unsigned step) {
      if (step == 230) {
        if (test == "lost_entry_disable") {
          f.fold.feedback.state = 1;
          f.fold.drop_disables = 1;
        }
        Check(f.gimbal.StartNeuralBench({}), "start rejected");
      }
      if (test == "lost_entry_disable") {
        if (step == 235)
          Check(f.pitch.enables == 0 && f.pitch.controls == 0,
                "Pitch enabled without confirmed auxiliary disable");
        if (step == 248) {
          Check(f.fold.disables == 2 && f.pitch.controls > 0,
                "lost auxiliary disable did not retry and recover");
          throw HostTest::Finished{};
        }
        return;
      }
      if (step == 235) {
        submissions = f.pitch.controls;
        stops = {f.big.disables, f.small.disables, f.pitch.disables, f.fold.disables};
        Check(submissions > 0, "no active commands");
        if (test == "lost_exit_disable") {
          f.pitch.drop_disables = 1;
          f.gimbal.AbortNeuralBench();
        } else if (test == "enabled_auxiliary") {
          f.fold.feedback.state = 1;
        } else if (test == "ack_fixture") {
          f.big.feedback.abs_angle = 0.03f;
        } else if (test == "ack_timing") {
          runtime.advance_us(4000);
        }
      }
      if (step == 236) {
        Check(f.pitch.controls == submissions, "stop submitted a new torque");
        Check(std::array{f.big.disables, f.pitch.disables, f.fold.disables} ==
                      std::array{stops[0] + 1, stops[2] + 1, stops[3] + 1} &&
                  f.small.disables >= stops[1] + 1,
              "exit did not stop each axis");
        if (test == "ack_fixture" || test == "ack_timing")
          Check(!f.gimbal.AcknowledgeNeuralFault(), "unresolved fault acknowledged");
        if (test == "lost_exit_disable")
          Check(!f.gimbal.ReleaseNeuralBench(), "unconfirmed stop released");
      }
      if (step == 248) {
        Check(f.pitch.feedback.state == 0 && f.pitch.controls == submissions,
              "interlock did not complete stop");
        if (test == "lost_exit_disable") {
          Check(f.pitch.disables == stops[2] + 2, "dropped Pitch stop not retried");
          Check(f.gimbal.ReleaseNeuralBench(), "confirmed stop could not release");
        } else if (test == "ack_fixture") {
          Check(!f.gimbal.AcknowledgeNeuralFault(), "fixture offset was not checked");
          f.big.feedback.abs_angle = 0;
        } else if (test == "ack_timing") {
          Check(f.gimbal.AcknowledgeNeuralFault(), "valid timing could not recover");
        } else {
          Check(f.gimbal.GetNeuralStatus().fault == PitchBench::Fault::DRIVE_NOT_READY,
                "enabled auxiliary did not latch drive fault");
        }
      }
      if (step == 250) {
        if (test == "ack_fixture")
          Check(f.gimbal.AcknowledgeNeuralFault(), "restored fixture could not recover");
        throw HostTest::Finished{};
      }
    });
  } catch (const HostTest::Finished&) {
  }
  return 0;
}

int Boundary(const std::string& test) {
  if (test == "selftest_after_exit" || test == "selftest_after_fault") {
    Fixture f;
    try {
      f.Run([&](unsigned step) {
        if (step == 230) Check(f.gimbal.StartNeuralBench({}), "start rejected");
        if (step == 235) {
          if (test == "selftest_after_fault")
            f.fold.feedback.state = 1;
          else
            f.gimbal.AbortNeuralBench();
        }
        if (step == 237) {
          Check(!f.gimbal.NeuralSelfTest(), "selftest replaced a mechanical stop interlock");
          Check(!f.gimbal.GetNeuralStatus().selftest_only, "stop interlock changed type");
          f.small.zero_requested = false;
        }
        if (step == 238) {
          Check(f.small.zero_requested, "selftest interrupted periodic zero current");
          if (test == "selftest_after_fault")
            Check(f.gimbal.GetNeuralStatus().fault != PitchBench::Fault::NONE,
                  "selftest erased fault");
          throw HostTest::Finished{};
        }
      });
    } catch (const HostTest::Finished&) {
    }
    return 0;
  }
  if (test == "prepare_upper_gap" || test == "prepare_lower_gap") {
    Fixture f;
    try {
      f.Run([&](unsigned step) {
        if (step == 230) {
          Check(f.gimbal.StartNeuralBench({}), "start rejected");
          f.sensor[0] = f.sensor[1] =
              test == "prepare_upper_gap"
                  ? (PitchBenchReference::HIGH + f.param.pitch_max_rad) * 0.5f
                  : (PitchBenchReference::LOW + f.param.pitch_min_rad) * 0.5f;
        }
        if (step == 233) {
          Check(f.pitch.controls == 0 &&
                    f.gimbal.GetNeuralStatus().fault == PitchBench::Fault::JOINT_LIMIT,
                "preparation accepted an initial reference outside the envelope");
          throw HostTest::Finished{};
        }
      });
    } catch (const HostTest::Finished&) {
    }
    return 0;
  }
  if (test == "rm_stop_failed_entry" || test == "rm_loaded_entry") {
    Fixture f;
    try {
      f.Run([&](unsigned step) {
        if (step == 230) {
          if (test == "rm_stop_failed_entry") {
            f.small.drop_disables = 10;
            f.small.feedback.torque = 0.1f;
          } else
            f.small.feedback.torque = 0.1f;
          Check(f.gimbal.StartNeuralBench({}), "start rejected");
        }
        if (step == 235) {
          Check(f.pitch.enables == 0 && f.pitch.controls == 0, "unconfirmed RM stop enabled Pitch");
          f.small.drop_disables = 0;
          f.small.feedback.torque = 0;
        }
        if (step == 242) {
          Check(f.pitch.controls > 0, "confirmed RM unload did not unblock Pitch");
          throw HostTest::Finished{};
        }
      });
    } catch (const HostTest::Finished&) {
    }
    return 0;
  }
  if (test == "queued_before_stop") {
    Fixture f;
    try {
      f.Run([&](unsigned step) {
        if (step == 230) {
          runtime.advance_us(100);
          f.frozen_fold_time = runtime.now_us();
          f.fold.feedback.received_time_us = f.frozen_fold_time;
          runtime.advance_us(100);
          Check(f.gimbal.StartNeuralBench({}), "queued-frame start rejected");
        }
        if (step == 234) {
          Check(f.pitch.enables == 0 && f.pitch.controls == 0,
                "pre-command feedback confirmed the later disable");
          f.frozen_fold_time = 0;
        }
        if (step == 240) {
          Check(f.pitch.controls > 0, "fresh post-command feedback did not unblock start");
          throw HostTest::Finished{};
        }
      });
    } catch (const HostTest::Finished&) {
    }
    return 0;
  }
  if (test == "driver_frames") return DriverFrames();
  if (test == "lost_entry_disable" || test == "lost_exit_disable" || test == "enabled_auxiliary" ||
      test == "ack_fixture" || test == "ack_timing")
    return SafetyRecovery(test);
  if (test == "nonfinite_weights") {
    auto model = *PitchPolicySelection::Get();
    model.w1[0] = std::numeric_limits<float>::quiet_NaN();
    PitchNeural invalid(&model);
    float raw[8]{};
    Check(!invalid.Valid() && !invalid.Calculate(raw).valid, "nonfinite weights accepted");
    return 0;
  }
  Fixture f;
  if (test == "no_model") {
    Check(!PitchPolicySelection::Get(), "no-model target unexpectedly contains weights");
    Check(!f.gimbal.StartNeuralBench({}), "missing model accepted");
    Check(f.pitch.controls == 0, "missing model submitted a command");
    Check(!f.gimbal.NeuralSelfTest() && !f.gimbal.GetNeuralStatus().interlock,
          "missing-model selftest changed the interlock");
    try {
      f.Run([&](unsigned step) {
        Check(!f.gimbal.GetNeuralStatus().interlock,
              "rejected missing-model selftest changed a later control cycle");
        if (step == 10) throw HostTest::Finished{};
      });
    } catch (const HostTest::Finished&) {
    }
    return 0;
  }
  if (test == "stale_selftest") {
    f.small.Disable();
    f.pitch.feedback.received_time_us = 0;
    const auto before =
        std::array{f.pitch.Actions(), f.big.Actions(), f.small.Actions(), f.fold.Actions()};
    Check(!f.gimbal.NeuralSelfTest() && !f.gimbal.GetNeuralStatus().interlock,
          "unreceived selftest changed the interlock");
    Check(before ==
              std::array{f.pitch.Actions(), f.big.Actions(), f.small.Actions(), f.fold.Actions()},
          "rejected selftest sent a motor command");
    try {
      f.Run([&](unsigned step) {
        Check(!f.gimbal.GetNeuralStatus().interlock,
              "rejected stale selftest changed a later control cycle");
        if (step == 10) throw HostTest::Finished{};
      });
    } catch (const HostTest::Finished&) {
    }
    return 0;
  }
  if (test == "selftest") {
    f.small.Disable();
    const auto before =
        std::array{f.pitch.Actions(), f.big.Actions(), f.small.Actions(), f.fold.Actions()};
    Check(f.gimbal.NeuralSelfTest(), "deployed test vector failed");
    Check(f.gimbal.GetNeuralStatus().interlock, "selftest lost interlock");
    Check(before ==
              std::array{f.pitch.Actions(), f.big.Actions(), f.small.Actions(), f.fold.Actions()},
          "selftest sent a motor command");
    try {
      f.Run([&](unsigned step) {
        Check(before == std::array{f.pitch.Actions(), f.big.Actions(), f.small.Actions(),
                                   f.fold.Actions()},
              "selftest interlock sent a later motor command");
        if (step == 10) throw HostTest::Finished{};
      });
    } catch (const HostTest::Finished&) {
    }
    Check(f.gimbal.ReleaseNeuralBench(), "selftest release failed");
    return 0;
  }
  if (test == "prepare_timeout") f.pitch.enable_ready = false;
  bool started = false;
  unsigned submitted = 0;
  try {
    f.Run([&](unsigned step) {
      if (step == 10) {
        f.gimbal.GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_NEURAL_BENCH));
        Check(!f.gimbal.GetNeuralStatus().interlock, "bare event started without a task");
        Check(!f.gimbal.StartNeuralBench({.target_joint_rad = 1.0f}), "invalid target accepted");
      }
      if (step == 230) {
        if (test == "initial_fault") {
          f.pitch.feedback.state = 2;
          f.pitch.feedback.error_id = 1;
        }
        started = f.gimbal.StartNeuralBench({.duration_s = test == "complete" ? 0.005f : 10.0f});
        Check(started, "bench start rejected");
        Check(f.big.feedback.state == 0 && f.small.zero_requested && f.fold.feedback.state == 0,
              "auxiliary axes not disabled on entry");
      }
      if (step == 231) Check(f.pitch.controls == 0, "enable advanced command history");
      if (step == 231 && test == "clear") {
        f.pitch.feedback.state = 2;
        f.pitch.feedback.error_id = 1;
      }
      if (step == 233 && test == "clear") {
        Check(f.pitch.clears == 1 && f.pitch.controls == 0, "clear-error cycle submitted torque");
        Check(f.gimbal.GetNeuralStatus().last_command_nm == 0, "clear changed history");
      }
      if (step == 235 && test != "prepare_timeout") {
        submitted = f.pitch.controls;
        Check(submitted > 0, "no active command");
        Check(!f.gimbal.StartNeuralBench({}), "active reentry accepted");
        if (test == "stale")
          f.fresh = false;
        else if (test == "future") {
          f.fresh = false;
          f.pitch.feedback.received_time_us = runtime.now_us() + 1000000;
        } else if (test == "nan")
          f.sensor[0] = std::numeric_limits<float>::quiet_NaN();
        else if (test == "upper")
          f.sensor[0] = f.sensor[1] = 0.611f;
        else if (test == "lower")
          f.sensor[0] = f.sensor[1] = -0.437f;
        else if (test == "upper_outward") {
          f.sensor[0] = f.sensor[1] = f.param.pitch_max_rad;
          f.sensor[2] = f.sensor[3] = 0.01f;
        } else if (test == "lower_outward") {
          f.sensor[0] = f.sensor[1] = f.param.pitch_min_rad;
          f.sensor[2] = f.sensor[3] = -0.01f;
        } else if (test == "speed")
          f.sensor[2] = f.sensor[3] = 4.1f;
        else if (test == "timing")
          runtime.advance_us(4000);
        else if (test == "drive")
          f.pitch.feedback.state = 0;
        else if (test == "temperature")
          f.pitch.feedback.temp = f.param.neural.motor_temperature_limit_c + 1;
        else if (test == "fixture")
          f.big.feedback.abs_angle = 0.03f;
        else if (test == "rc")
          f.rc.gimbal_online = f.rc.chassis_online = false;
        else if (test == "abort")
          f.gimbal.AbortNeuralBench();
        else if (test == "mode")
          f.gimbal.GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_COMMON));
        else if (test == "recover")
          f.sensor[0] = std::numeric_limits<float>::quiet_NaN();
        else if (test == "command_rejected")
          f.gimbal.SetNeuralValidationCommand(2.01f);
        else if (test == "simulation_reset") {
          f.gimbal.ResetSimulationState();
          const auto s = f.gimbal.GetNeuralStatus();
          Check(s.interlock && s.phase == PitchBench::Phase::INACTIVE && !s.submitted &&
                    s.last_command_nm == 0,
                "simulation reset retained active neural state");
        } else if (test == "clear" || test == "initial_fault")
          f.gimbal.AbortNeuralBench();
      }
      if (step == 236 && test != "stale" && test != "clear" && test != "complete" &&
          test != "prepare_timeout") {
        Check(f.pitch.controls == submitted, "fault/exit cycle submitted a new torque");
        Check(f.big.feedback.state == 0 && f.small.zero_requested && f.fold.feedback.state == 0 &&
                  f.pitch.feedback.state == 0,
              "fault/exit did not disable all axes in the same cycle");
      }
      if (step == 240 && test == "recover") f.sensor.fill(0);
      if (step == 255 && test == "recover") {
        Check(f.gimbal.AcknowledgeNeuralFault(), "resolved fault was not acknowledged");
        Check(f.gimbal.GetNeuralStatus().interlock, "ack erased interlock");
        Check(f.gimbal.ReleaseNeuralBench(), "acknowledged fault could not release");
        Check(!f.gimbal.StartNeuralBench({}), "restart bypassed 200ms stationary check");
        throw HostTest::Finished{};
      }
      if ((step == 255 && test != "prepare_timeout") ||
          (step == 3250 && test == "prepare_timeout")) {
        const auto s = f.gimbal.GetNeuralStatus();
        Check(started && s.interlock && s.phase == PitchBench::Phase::INACTIVE,
              "exit or interlock failed");
        Check(f.big.controls == 0 && f.small.controls == 0 && f.fold.controls == 0,
              "auxiliary torque submitted");
        Check(f.pitch.feedback.state == 0, "pitch remains enabled");
        if (test != "abort" && test != "mode" && test != "clear" && test != "complete" &&
            test != "initial_fault" && test != "simulation_reset") {
          Check(s.fault != PitchBench::Fault::NONE, "missing latched fault");
          f.gimbal.GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_COMMON));
          Check(f.gimbal.GetNeuralStatus().fault == s.fault, "mode switch erased fault");
          Check(!f.gimbal.ReleaseNeuralBench(), "release accepted fault");
        } else {
          Check(s.fault == PitchBench::Fault::NONE, "normal exit latched a fault");
          Check(f.gimbal.ReleaseNeuralBench(), "normal exit could not release");
        }
        if (test == "prepare_timeout")
          Check(s.fault == PitchBench::Fault::PREPARE_TIMEOUT && f.pitch.controls == 0,
                "preparation did not time out without torque");
        if (test == "initial_fault") Check(f.pitch.clears == 1, "initial fault was not cleared");
        Check(s.last_command_nm == 0, "history not reset on exit");
        throw HostTest::Finished{};
      }
    });
  } catch (const HostTest::Finished&) {
  }
  std::cout << "PASS " << test << '\n';
  return 0;
}

int Rollout(int argc, char** argv) {
  Check(argc == 8, "rollout model input.csv output.csv baseline digest physical.txt");
  Check(std::string(argv[6]) == PitchPolicySelection::Get()->digest, "wrong rollout model");
  Plant plant(argv[2], PLANT_CALIBRATION);
  std::ifstream physical(argv[7]);
  float mass, dx, dy, dz, damping, friction, gain;
  int sensor_delay, motor_delay, encoded;
  physical >> mass >> dx >> dy >> dz >> damping >> friction >> gain >> sensor_delay >>
      motor_delay >> encoded;
  Check(!physical.fail(), "physical inputs missing");
  const int body = mj_name2id(plant.model, mjOBJ_BODY, PITCH_BODY);
  const int joint = mj_name2id(plant.model, mjOBJ_JOINT, PLANT_CALIBRATION.joint);
  const int dof = plant.model->jnt_dofadr[joint];
  plant.model->body_mass[body] *= mass;
  for (int i = 0; i < 3; ++i) plant.model->body_inertia[body * 3 + i] *= mass;
  plant.model->body_ipos[body * 3] += dx;
  plant.model->body_ipos[body * 3 + 1] += dy;
  plant.model->body_ipos[body * 3 + 2] += dz;
  plant.model->dof_damping[dof] *= damping;
  plant.model->dof_frictionloss[dof] *= friction;
  mj_setConst(plant.model, plant.data);
  // mj_setConst evaluates qpos0 and does not preserve the unfolded fixture pose.
  mj_resetDataKeyframe(plant.model, plant.data, 0);
  mj_forward(plant.model, plant.data);
  const auto initial = plant.Sense();
  Check(std::fabs(initial[1]) < 1e-6f &&
            std::fabs(initial[0] - initial[1] - ValidationParam().neural.world_offset_rad) < 1e-5f,
        "Initial calibrated fixture pose is inconsistent");
  Fixture f;
  std::ifstream input(argv[3]);
  std::ofstream output(argv[4]);
  output << std::setprecision(10);
  output << "time_s,ref_rad,truth_rad,measured_rad,ref_velocity,ref_acceleration,command_nm,"
            "applied_nm,slew_nm_s,truth_velocity,joint_rad\n";
  bool active = false;
  std::array<std::array<float, 4>, 3> sensors{};
  std::array<uint64_t, 3> sensor_times{};
  std::array<float, 3> motors{};
  float previous = 0;
  std::string line;
  auto read_input = [&]() {
    if (!std::getline(input, line)) throw HostTest::Finished{};
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    float t, p, v, a;
    std::array<float, 4> noise;
    row >> t >> p >> v >> a;
    for (auto& n : noise) row >> n;
    Check(!row.fail(), "bad rollout row");
    f.gimbal.SetNeuralValidationReference({p, v, a});
    auto sensed = plant.Sense();
    if (encoded) {
      sensed[1] = DMMotorCodec::UintToFloat<16>(
                      DMMotorCodec::FloatToUintClamped<16>(sensed[1] + f.param.pit_zero,
                                                           -DM4310_PMAX, DM4310_PMAX),
                      -DM4310_PMAX, DM4310_PMAX) -
                  f.param.pit_zero;
      sensed[3] = DMMotorCodec::UintToFloat<12>(
          DMMotorCodec::FloatToUintClamped<12>(sensed[3], -DM4310_VMAX, DM4310_VMAX), -DM4310_VMAX,
          DM4310_VMAX);
    }
    for (int i = 0; i < 4; ++i) sensed[i] += noise[i];
    sensors[2] = sensors[1];
    sensors[1] = sensors[0];
    sensors[0] = sensed;
    sensor_times[2] = sensor_times[1];
    sensor_times[1] = sensor_times[0];
    sensor_times[0] = runtime.now_us() + 1000;
    f.sensor = sensors[sensor_delay];
    f.sensor_time_us = sensor_times[sensor_delay];
    return std::array<float, 4>{t, p, v, a};
  };
  std::array<float, 4> row{};
  try {
    f.Run([&](unsigned step) {
      if (step == 230) {
        Check(f.gimbal.StartNeuralBench(
                  {.duration_s = 60.0f, .baseline = std::string(argv[5]) == "1"}),
              "rollout entry rejected");
      }
      if (step == 232) {
        for (auto& s : sensors) s = plant.Sense();
        sensor_times.fill(runtime.now_us() + 1000);
        row = read_input();
        // Delay queues start with the first complete, quantized/noisy sample.
        for (auto& sample : sensors) sample = sensors[0];
        f.sensor = sensors[0];
        f.sensor_time_us = sensor_times[0];
        active = true;
        return;
      }
      if (!active) return;
      const auto status = f.gimbal.GetNeuralStatus();
      if (status.fault != PitchBench::Fault::NONE || status.phase != PitchBench::Phase::RUNNING) {
        output << "# fault=" << static_cast<unsigned>(status.fault) << '\n';
        throw HostTest::Finished{};
      }
      const auto truth = plant.Sense();
      motors[2] = motors[1];
      motors[1] = motors[0];
      motors[0] = f.pitch.command;
      float applied = motors[motor_delay];
      if (encoded)
        applied = DMMotorCodec::UintToFloat<12>(
            DMMotorCodec::FloatToUintClamped<12>(applied, -DM4310_TMAX, DM4310_TMAX), -DM4310_TMAX,
            DM4310_TMAX);
      applied = std::clamp(applied * gain, -2.0f, 2.0f);
      output << row[0] << ',' << row[1] << ',' << truth[0] << ',' << f.sensor[0] << ',' << row[2]
             << ',' << row[3] << ',' << f.pitch.command << ',' << applied << ','
             << (f.pitch.command - previous) / 0.001f << ',' << truth[2] << ',' << truth[1] << '\n';
      previous = f.pitch.command;
      plant.Step(applied);
      row = read_input();
    });
  } catch (const HostTest::Finished&) {
  }
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    Check(argc > 1, "command required");
    if (std::string(argv[1]) == "protocol") {
      std::cout << "{\"position_max\":" << std::setprecision(10) << DM4310_PMAX
                << ",\"velocity_max\":" << DM4310_VMAX << ",\"torque_max\":" << DM4310_TMAX
                << "}\n";
      return 0;
    }
    if (std::string(argv[1]) == "vectors") return Vectors(argv[2], argv[3]);
    if (std::string(argv[1]) == "rollout") return Rollout(argc, argv);
    return Boundary(argv[1]);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
