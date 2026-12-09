#pragma once

#include <mujoco/mujoco.h>

#include <memory>

#include "session.hpp"

namespace sentry {
// Renders the ROS-owned Session. Input requests are handled by the ROS loop;
// rendering never advances physics or writes joint/control state.
class RosView {
 public:
  RosView(Session& sim, int width, int height);
  ~RosView();
  bool update(bool& paused, bool& reset);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sentry
