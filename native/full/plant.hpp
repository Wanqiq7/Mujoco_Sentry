#pragma once
#include <mujoco/mujoco.h>

#include <filesystem>
#include <vector>

#include "gamepad.hpp"
#include "protocol.hpp"

namespace sentry::full {
class Plant {
 public:
  Plant(mjModel* model, mjData* data, const std::filesystem::path& wiring,
        const std::string& snapshot = {});
  Input sense(uint64_t step, bool receiver_online, int switch_c = 1024);
  Input sense(uint64_t step, const std::optional<RemoteInput>& receiver);
  void actuate(const Output& output);
  void reset() {
    for (auto& motor : motors_) {
      motor.torque = 0;
      motor.enabled = false;
    }
  }

 private:
  struct Motor {
    unsigned bus, feedback, command;
    int kind, joint, actuator;
    double gear, sign, offset;
    double torque = 0;
    bool enabled = false;
  };
  const double* sensor(const char* name);
  void motor_feedback(Input& input, Motor& motor);
  mjModel* model_;
  mjData* data_;
  std::vector<Motor> motors_;
};
void encode_receiver(Serial& serial, const RemoteInput& input);
}  // namespace sentry::full
