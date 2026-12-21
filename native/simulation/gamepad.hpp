#pragma once

#include <array>
#include <optional>

namespace sentry {

struct RemoteInput {
  enum class Motion { Relax, Follow, Rotor };
  enum class SwitchPosition { Up, Middle, Down };
  Motion motion = Motion::Relax;
  float forward = 0, lateral = 0, yaw = 0, pitch = 0;
  bool autonomy = false, folded = false;
  SwitchPosition switch_c = SwitchPosition::Middle;
};

struct GamepadSample {
  enum Button { Relax, Follow, Rotor, Manual, Auto, Unfold, Fold, Common, Vision, Count };
  std::array<bool, Count> buttons{};
  float left_x = 0, left_y = 0, right_x = 0, right_y = 0;
};

class Gamepad {
 public:
  explicit Gamepad(RemoteInput::Motion initial = RemoteInput::Motion::Relax)
      : initial_(initial) { input_.motion = initial; }
  std::optional<RemoteInput> update(std::optional<GamepadSample> sample);

 private:
  RemoteInput::Motion initial_;
  RemoteInput input_{};
  std::array<bool, GamepadSample::Count> previous_{};
};

}  // namespace sentry
