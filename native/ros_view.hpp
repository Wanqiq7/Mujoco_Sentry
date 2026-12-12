#pragma once

#include <mujoco/mujoco.h>

#include <memory>

#include "session.hpp"

namespace sentry {
class Playback;
// Renders the ROS-owned Session. Input requests are handled by the ROS loop;
// rendering never advances physics or writes joint/control state.
class RosView {
 public:
  RosView(Session& sim, Playback& playback, int width, int height);
  ~RosView();
  bool update(bool& reset);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sentry
