#pragma once

#include <memory>
#include <string>

#include "gamepad.hpp"

namespace sentry {

class SdlGamepad {
 public:
  SdlGamepad();
  ~SdlGamepad();
  std::optional<GamepadSample> sample();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

class Session;

// Both viewers submit the same complete RC snapshot to the firmware session.
// Once a controller has taken ownership, losing it keeps the RC link offline
// until a fresh, centered sample arrives; it never resumes an old AI command.
class FirmwareGamepad {
 public:
  void poll(bool active);
  void apply(Session& sim) const;
  bool engaged() const { return engaged_; }
  bool autonomy() const;
  const std::optional<RemoteInput>& input() const { return input_; }
  const char* status() const { return status_.c_str(); }

 private:
  SdlGamepad device_;
  Gamepad mapping_;
  std::optional<RemoteInput> input_;
  bool engaged_ = false;
  std::string status_ = "OFFLINE";
};

}  // namespace sentry
