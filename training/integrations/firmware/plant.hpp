#pragma once
#include <mujoco/mujoco.h>

#include <array>
#include <string>

#include "Motor.hpp"

struct BenchMotor : Motor {
  explicit BenchMotor(bool passive = false) : passive(passive) { feedback.state = passive ? 1 : 0; }
  bool passive = false;
  bool zero_requested = false;
  Feedback feedback{};
  float command = 0.0f;
  unsigned controls = 0, enables = 0, disables = 0, clears = 0;
  bool online = true;
  bool enable_ready = true;
  unsigned drop_disables = 0;
  void Enable() override {
    ++enables;
    if (enable_ready) feedback.state = 1;
  }
  void Disable() override {
    ++disables;
    if (drop_disables) {
      --drop_disables;
      if (passive) zero_requested = false;
      return;
    }
    feedback.state = passive ? 1 : 0;
    if (!passive) feedback.torque = 0;
    command = 0;
    zero_requested = true;
  }
  void Relax() override { Disable(); }
  LibXR::ErrorCode Update() override {
    return online ? LibXR::ErrorCode::OK : LibXR::ErrorCode::NO_RESPONSE;
  }
  bool IsOnline() const override { return online; }
  const Feedback& GetFeedback() override { return feedback; }
  void Control(const MotorCmd& cmd) override {
    ++controls;
    command = cmd.torque;
    zero_requested = cmd.torque == 0;
  }
  void ClearError() override {
    ++clears;
    feedback.error_id = 0;
    feedback.state = passive ? 1 : 0;
  }
  void SaveZeroPoint() override {}
  unsigned Actions() const { return controls + enables + disables + clears; }
};

class Plant {
 public:
  struct Calibration {
    double cad_zero, joint_sign, control_pitch_sign;
    const char* joint;
    const char* site;
  };
  Plant(const std::string& path, Calibration calibration);
  ~Plant();
  std::array<float, 4> Sense() const;
  void Step(float torque_nm);
  mjModel* model;
  mjData* data;

 private:
  Calibration calibration_;
  int qadr_, vadr_, site_;
};
