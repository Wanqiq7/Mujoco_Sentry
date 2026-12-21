#pragma once

#include <mujoco/mujoco.h>

#include <memory>
#include <string>

#include "session.hpp"

namespace sentry {
class Playback;
// The owner thread handles GLFW input and captures scenes from the Session.
// A GL thread draws bounded snapshots; it never accesses the model or mjData.
class RosView {
 public:
  RosView(Session& sim, Playback& playback, int width, int height, int fps = 60);
  ~RosView();
  bool update(bool& reset);
  void gamepad_status(std::string status);
  void finish();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sentry
