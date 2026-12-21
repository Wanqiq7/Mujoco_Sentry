#include "sdl_gamepad.hpp"

#include <SDL.h>

#include <stdexcept>

namespace sentry {

struct SdlGamepad::Impl {
  SDL_GameController* controller = nullptr;

  Impl() {
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    if (SDL_InitSubSystem(SDL_INIT_GAMECONTROLLER) != 0)
      throw std::runtime_error(SDL_GetError());
  }

  ~Impl() {
    if (controller) SDL_GameControllerClose(controller);
    SDL_QuitSubSystem(SDL_INIT_GAMECONTROLLER);
  }
};

SdlGamepad::SdlGamepad() : impl_(std::make_unique<Impl>()) {}
SdlGamepad::~SdlGamepad() = default;

std::optional<GamepadSample> SdlGamepad::sample() {
  SDL_PumpEvents();
  SDL_FlushEvents(SDL_JOYAXISMOTION, SDL_CONTROLLERSENSORUPDATE);
  auto& controller = impl_->controller;
  if (controller && !SDL_GameControllerGetAttached(controller)) {
    SDL_GameControllerClose(controller);
    controller = nullptr;
    return std::nullopt;
  }
  for (int index = 0; !controller && index < SDL_NumJoysticks(); ++index) {
    if (SDL_IsGameController(index)) controller = SDL_GameControllerOpen(index);
  }
  if (!controller) return std::nullopt;

  const auto axis = [&](SDL_GameControllerAxis id) {
    const auto value = SDL_GameControllerGetAxis(controller, id);
    return value < 0 ? value / 32768.f : value / 32767.f;
  };
  constexpr std::array buttons{
      SDL_CONTROLLER_BUTTON_DPAD_UP, SDL_CONTROLLER_BUTTON_DPAD_RIGHT,
      SDL_CONTROLLER_BUTTON_DPAD_DOWN, SDL_CONTROLLER_BUTTON_LEFTSHOULDER,
      SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, SDL_CONTROLLER_BUTTON_A,
      SDL_CONTROLLER_BUTTON_B, SDL_CONTROLLER_BUTTON_X, SDL_CONTROLLER_BUTTON_Y};
  static_assert(buttons.size() == GamepadSample::Count);
  GamepadSample result;
  for (std::size_t index = 0; index < buttons.size(); ++index)
    result.buttons[index] = SDL_GameControllerGetButton(controller, buttons[index]);
  result.left_x = axis(SDL_CONTROLLER_AXIS_LEFTX);
  result.left_y = axis(SDL_CONTROLLER_AXIS_LEFTY);
  result.right_x = axis(SDL_CONTROLLER_AXIS_RIGHTX);
  result.right_y = axis(SDL_CONTROLLER_AXIS_RIGHTY);
  return result;
}

void FirmwareGamepad::poll() {
  const auto sample = device_.sample();
  input_ = mapping_.update(sample);
  engaged_ |= input_.has_value();
  if (!input_) {
    status_ = engaged_ ? "OFFLINE / RELAX" : "OFFLINE";
    return;
  }
  status_ = input_->autonomy ? "AUTONAV / " : "MANUAL / ";
  status_ += input_->motion == RemoteInput::Motion::Relax ? "RELAX" :
             input_->motion == RemoteInput::Motion::Follow ? "FOLLOW" : "ROTOR";
  status_ += input_->switch_c == RemoteInput::SwitchPosition::Up ? " / PATROL" :
             input_->switch_c == RemoteInput::SwitchPosition::Down ? " / VISION" :
                                                                    " / GIMBAL MANUAL";
  status_ += input_->folded ? " / FOLD" : " / UNFOLD";
}

bool FirmwareGamepad::autonomy() const {
  return !engaged_ || (input_ && input_->autonomy);
}

}  // namespace sentry
