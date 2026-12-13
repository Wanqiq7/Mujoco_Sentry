#include "gamepad.hpp"

#include "ET08A.hpp"

#include <algorithm>
#include <cmath>

namespace sentry {

std::optional<RemoteInput> Gamepad::update(std::optional<GamepadSample> sample) {
  if (!sample || !std::isfinite(sample->left_x) || !std::isfinite(sample->left_y) ||
      !std::isfinite(sample->right_x) || !std::isfinite(sample->right_y)) {
    *this = Gamepad(initial_);
    return std::nullopt;
  }
  const auto normalize = [](float value) {
    constexpr float deadzone = ET08A_CH_DEADBAND;
    return std::abs(value) <= deadzone ? 0.f : std::clamp(value, -1.f, 1.f);
  };
  const float forward = normalize(-sample->left_y), lateral = normalize(sample->left_x);
  const float yaw = normalize(-sample->right_x), pitch = normalize(-sample->right_y);
  const bool neutral = forward == 0 && lateral == 0 && yaw == 0 && pitch == 0;
  const auto pressed = [&](GamepadSample::Button button) {
    return seen_ && sample->buttons[button] && !previous_[button];
  };
  if (centered_) {
    if (pressed(GamepadSample::Relax)) input_.motion = RemoteInput::Motion::Relax;
    else if (pressed(GamepadSample::Follow)) input_.motion = RemoteInput::Motion::Follow;
    else if (pressed(GamepadSample::Rotor)) input_.motion = RemoteInput::Motion::Rotor;
    if (pressed(GamepadSample::Manual)) input_.autonomy = false;
    else if (pressed(GamepadSample::Auto) && neutral) input_.autonomy = true;
    if (pressed(GamepadSample::Unfold)) input_.folded = false;
    else if (pressed(GamepadSample::Fold)) input_.folded = true;
    if (pressed(GamepadSample::Common)) input_.vision = false;
    else if (pressed(GamepadSample::Vision)) input_.vision = true;
  }
  previous_ = sample->buttons;
  seen_ = true;
  centered_ |= neutral;
  if (!centered_) return std::nullopt;
  input_.forward = forward;
  input_.lateral = lateral;
  input_.yaw = yaw;
  input_.pitch = pitch;
  return input_;
}

}  // namespace sentry
