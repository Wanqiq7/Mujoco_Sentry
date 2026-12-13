#include <SDL.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "app.hpp"
#include "CMD.hpp"
#include "sdl_gamepad.hpp"

namespace {
void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
bool near(float a, float b) { return std::abs(a - b) < .0001f; }
void mapping_guards() {
  sentry::Gamepad mapper;
  sentry::GamepadSample sample;
  sample.right_x = .4f;
  sample.buttons[sentry::GamepadSample::Fold] = true;
  require(!mapper.update(sample), "Uncentered controller accepted");
  sample.right_x = 0;
  auto rc = mapper.update(sample);
  require(rc && !rc->folded, "Held startup button executed");
  sample.buttons.fill(false);
  mapper.update(sample);
  sample.buttons[sentry::GamepadSample::Auto] = true;
  sample.left_y = -.5f;
  require(!mapper.update(sample)->autonomy, "Auto accepted away from center");
  sample.buttons.fill(false);
  sample.left_y = 0;
  mapper.update(sample);
  sample.buttons[sentry::GamepadSample::Auto] = true;
  require(mapper.update(sample)->autonomy, "Centered Auto rejected");
  sample.left_y = -.5f;
  require(near(mapper.update(sample)->forward, .5f), "Auto discarded RC axes");
  sample.right_y = std::numeric_limits<float>::quiet_NaN();
  require(!mapper.update(sample), "Nonfinite input accepted");
  sample = {};
  sample.left_x = .01f;
  require(near(mapper.update(sample)->lateral, 0), "Firmware deadzone differs");
  sample.left_x = .015f;
  require(near(mapper.update(sample)->lateral, .015f), "Valid firmware small input discarded");
}
}

int main(int argc, char** argv) try {
  // Only our virtual device participates, even with a physical pad connected.
  SDL_SetHintWithPriority(SDL_HINT_GAMECONTROLLER_IGNORE_DEVICES_EXCEPT,
                          "0xf055/0xf001", SDL_HINT_OVERRIDE);
  mapping_guards();
  auto options = sentry::options(argc, argv);
  const bool direction_physics = options.scene.empty() || options.scene.filename() == "flat.xml";
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  sentry::FirmwareGamepad pad;
  pad.poll(true);
  require(!pad.engaged(), "Physical controller was not isolated");
  const auto attach = [] {
    SDL_VirtualJoystickDesc descriptor{};
    descriptor.version = SDL_VIRTUAL_JOYSTICK_DESC_VERSION;
    descriptor.type = SDL_JOYSTICK_TYPE_GAMECONTROLLER;
    descriptor.naxes = SDL_CONTROLLER_AXIS_MAX;
    descriptor.nbuttons = SDL_CONTROLLER_BUTTON_MAX;
    descriptor.vendor_id = 0xf055;
    descriptor.product_id = 0xf001;
    descriptor.name = "Sentry regression virtual controller";
    return SDL_JoystickAttachVirtualEx(&descriptor);
  };
  const int id = attach();
  require(id >= 0, "Virtual controller attach failed");
  SDL_Joystick* joystick = SDL_JoystickOpen(id);
  require(joystick, "Virtual controller open failed");
  LibXR::Topic::ASyncSubscriber<CMD::ChassisControl> chassis("control_state");
  LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> gimbal("gimbal_cmd");
  CMD::ChassisControl control{};
  CMD::GimbalCMD aim{};
  auto advance = [&](int count) {
    for (int i = 0; i < count; ++i) {
      chassis.StartWaiting();
      gimbal.StartWaiting();
      sim.step();
      if (chassis.Available()) control = chassis.GetData();
      if (gimbal.Available()) aim = gimbal.GetData();
    }
  };
  auto poll = [&] { pad.poll(true); pad.apply(sim); advance(20); };
  auto axis = [&](SDL_GameControllerAxis a, int value) {
    require(SDL_JoystickSetVirtualAxis(joystick, a, value) == 0, "Virtual axis failed");
  };
  auto press = [&](SDL_GameControllerButton button) {
    require(SDL_JoystickSetVirtualButton(joystick, button, 1) == 0, "Virtual button failed");
    poll();
    require(SDL_JoystickSetVirtualButton(joystick, button, 0) == 0, "Virtual release failed");
    poll();
  };
  auto directions = [&](const char* phase) {
    // RMUC exercises the input/folding chain below. Its spawn terrain can
    // block low-speed translation; use flat and template for direction physics.
    if (!direction_physics) return;
    constexpr std::array<std::array<int, 2>, 8> sticks{{
        {0, -6500}, {0, 6500}, {6500, 0}, {-6500, 0},
        {6500, -6500}, {-6500, 6500}, {-6500, -6500}, {6500, 6500}}};
    double max_error = 0;
    for (const auto stick : sticks) {
      const double heading = sim.sample().big_yaw;
      // Physical forward/right axes follow big yaw, including the folded pose.
      const double right = stick[0], forward = -stick[1];
      const double expected_x = forward * std::cos(heading) + right * std::sin(heading);
      const double expected_y = forward * std::sin(heading) - right * std::cos(heading);
      axis(SDL_CONTROLLER_AXIS_LEFTX, stick[0]);
      axis(SDL_CONTROLLER_AXIS_LEFTY, stick[1]);
      poll();
      advance(400);
      const auto measured = sim.sample();
      const double error = std::abs(std::remainder(
          std::atan2(measured.vy, measured.vx) - std::atan2(expected_y, expected_x),
          2 * M_PI));
      max_error = std::max(max_error, error);
      std::cout << phase << " stick=" << stick[0] << ',' << stick[1]
                << " direction_error_deg=" << error * 180 / M_PI
                << " position=" << measured.x << ',' << measured.y
                << " tilt=" << measured.roll << ',' << measured.tilt << '\n';
      require(control.source == CMD::ControlSource::CTRL_SOURCE_RC,
              "Direction check did not exercise manual firmware control");
      require(std::hypot(measured.vx, measured.vy) > .15,
              "Direction check robot did not move");
      require(error < .1, "Stick direction changed relative to physical forward/right");
      axis(SDL_CONTROLLER_AXIS_LEFTX, 0);
      axis(SDL_CONTROLLER_AXIS_LEFTY, 0);
      poll();
      advance(1000);
    }
    std::cout << phase << ": eight directions passed, max error="
              << max_error * 180 / M_PI << " deg\n";
  };
  axis(SDL_CONTROLLER_AXIS_RIGHTX, 12000);
  poll();
  require(!pad.engaged(), "SDL input did not require recenter");
  axis(SDL_CONTROLLER_AXIS_RIGHTX, 0);
  poll();
  require(pad.engaged() && control.rc_online && control.remote_motion == CMD::ChassisMotion::RELAX,
          "First centered snapshot must be firmware RELAX");
  press(SDL_CONTROLLER_BUTTON_DPAD_RIGHT);
  require(control.remote_motion == CMD::ChassisMotion::FOLLOW, "FOLLOW not sent to firmware");
  advance(1200);
  const auto before = sim.sample();
  axis(SDL_CONTROLLER_AXIS_LEFTX, 8000);
  axis(SDL_CONTROLLER_AXIS_LEFTY, -12000);
  axis(SDL_CONTROLLER_AXIS_RIGHTX, -10000);
  axis(SDL_CONTROLLER_AXIS_RIGHTY, 8000);
  poll();
  require(near(control.command.vx, 8000.f / 32767) &&
              near(control.command.vy, 12000.f / 32768) &&
              near(control.command.wz, 10000.f / 32768), "RC chassis channels differ from ET08A");
  require(near(aim.yaw, 10000.f / 32768) && near(aim.pit, -8000.f / 32767),
          "Right stick missing from firmware gimbal command");
  advance(180);
  const auto moved = sim.sample();
  require(std::abs(moved.yaw_ref - before.yaw_ref) > .02 &&
              std::abs(moved.pitch_ref - before.pitch_ref) > .02,
          "Right stick did not move actual gimbal references");
  for (int a = 0; a < 4; ++a) axis(static_cast<SDL_GameControllerAxis>(a), 0);
  poll();
  press(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER);
  require(pad.input()->autonomy && !pad.input()->vision, "Chassis Auto changed gimbal selector");
  sim.command_body(.3, -.2, .1);
  advance(30);
  require(control.source == CMD::ControlSource::CTRL_SOURCE_AI, "Fresh navigation not selected");
  axis(SDL_CONTROLLER_AXIS_RIGHTX, -9000);
  axis(SDL_CONTROLLER_AXIS_LEFTY, -7000);
  poll();
  const auto auto_before = sim.sample();
  for (int i = 0; i < 5; ++i) {
    sim.posture(sentry::kCadNormalYaw, 0, -1.6, 1.6);
    sim.command_body(.3, -.2, .1);
    advance(20);
  }
  require(std::abs(sim.sample().yaw_ref - auto_before.yaw_ref) > .02,
          "Normal ROS posture overrode manual gimbal while chassis Auto");
  require(aim.control_mode == CMD::Mode::CMD_OP_CTRL && near(aim.yaw, 9000.f / 32768),
          "Chassis Auto replaced independent gimbal manual input");
  // Hand off explicitly at the end of the simulated command's 250 ms lifetime.
  advance(230);
  press(SDL_CONTROLLER_BUTTON_LEFTSHOULDER);
  require(!pad.input()->autonomy && !pad.input()->vision, "Manual chassis changed gimbal selector");
  advance(70);
  require(control.source == CMD::ControlSource::CTRL_SOURCE_RC &&
              near(control.command.vy, 7000.f / 32768), "Manual selection did not restore RC");
  press(SDL_CONTROLLER_BUTTON_Y);
  require(aim.control_mode == CMD::Mode::CMD_AUTO_CTRL && !aim.ai_online &&
              near(aim.yaw, 9000.f / 32768), "Vision offline fallback differs from firmware");
  press(SDL_CONTROLLER_BUTTON_X);
  require(aim.control_mode == CMD::Mode::CMD_OP_CTRL, "Gimbal Common not restored");
  for (int a = 0; a < 4; ++a) axis(static_cast<SDL_GameControllerAxis>(a), 0);
  poll();
  press(SDL_CONTROLLER_BUTTON_DPAD_DOWN);
  require(control.remote_motion == CMD::ChassisMotion::ROTOR, "ROTOR not sent to firmware");
  advance(500);
  press(SDL_CONTROLLER_BUTTON_DPAD_RIGHT);
  advance(600);
  if (direction_physics) {
    sim.reset();
    poll();
    advance(2000);
  }
  directions("before folding");
  press(SDL_CONTROLLER_BUTTON_B);
  require(control.folded_request, "Fold request missing from firmware");
  advance(8000);
  std::cout << "Fold endpoint=" << sim.sample().fold_joint << '\n';
  require(std::abs(sim.sample().fold_joint) < .1, "Firmware interlock did not finish folding");
  directions("folded");
  press(SDL_CONTROLLER_BUTTON_A);
  require(!control.folded_request, "Unfold request missing from firmware");
  advance(7000);
  require(std::abs(sim.sample().fold_joint + 1.6) < .1, "Firmware did not finish unfolding");
  directions("after unfolding");
  press(SDL_CONTROLLER_BUTTON_DPAD_UP);
  require(control.remote_motion == CMD::ChassisMotion::RELAX && near(control.command.vy, 0),
          "RELAX not enforced by firmware");
  SDL_JoystickClose(joystick);
  require(SDL_JoystickDetachVirtual(id) == 0, "Virtual detach failed");
  poll();
  require(!control.rc_online && !pad.autonomy() && pad.engaged(),
          "Disconnect resumed autonomous control");
  const int reconnected = attach();
  require(reconnected >= 0, "Virtual reconnect failed");
  joystick = SDL_JoystickOpen(reconnected);
  require(joystick, "Reconnected controller open failed");
  require(SDL_JoystickSetVirtualButton(joystick, SDL_CONTROLLER_BUTTON_DPAD_DOWN, 1) == 0,
          "Reconnect held button failed");
  poll();
  require(control.rc_online && control.remote_motion == CMD::ChassisMotion::RELAX &&
              !pad.input()->autonomy && !pad.input()->vision,
          "Reconnect restored old selectors or executed held button");
  require(SDL_JoystickSetVirtualButton(joystick, SDL_CONTROLLER_BUTTON_DPAD_DOWN, 0) == 0,
          "Reconnect button release failed");
  poll();
  press(SDL_CONTROLLER_BUTTON_DPAD_RIGHT);
  press(SDL_CONTROLLER_BUTTON_RIGHTSHOULDER);
  sim.command_body(.2, 0, 0);
  advance(20);
  require(control.source == CMD::ControlSource::CTRL_SOURCE_AI, "Reconnect navigation failed");
  // Exercise expiry separately, with both sticks still deflected.
  const auto revision = control.control_revision;
  axis(SDL_CONTROLLER_AXIS_LEFTY, -7000);
  axis(SDL_CONTROLLER_AXIS_RIGHTX, -9000);
  poll();
  advance(300);
  require(control.source == CMD::ControlSource::CTRL_SOURCE_AI &&
              control.control_revision == revision && near(control.command.vx, 0) &&
              near(control.command.vy, 0) && near(control.command.wz, 0) &&
              !control.command.ff_valid, "Stale navigation must stop without handing off to RC");
  axis(SDL_CONTROLLER_AXIS_LEFTY, 0);
  axis(SDL_CONTROLLER_AXIS_RIGHTX, 0);
  poll();
  pad.poll(false);
  pad.apply(sim);
  advance(20);
  require(!control.rc_online && !pad.autonomy(), "Pause or focus loss kept remote online");
  axis(SDL_CONTROLLER_AXIS_RIGHTY, 8000);
  require(SDL_JoystickSetVirtualButton(joystick, SDL_CONTROLLER_BUTTON_RIGHTSHOULDER, 1) == 0,
          "Resume held Auto failed");
  poll();
  require(!control.rc_online && !pad.input(), "Resume accepted uncentered sticks");
  axis(SDL_CONTROLLER_AXIS_RIGHTY, 0);
  poll();
  require(control.rc_online && control.remote_motion == CMD::ChassisMotion::RELAX &&
              !pad.autonomy() && !pad.input()->autonomy,
          "Resume reused old navigation or executed held Auto");
  SDL_JoystickClose(joystick);
  require(SDL_JoystickDetachVirtual(reconnected) == 0, "Final virtual detach failed");
  std::cout << (options.scene.empty() ? "template" : options.scene)
            << ": all axes, selectors, firmware arbitration, gimbal targets, "
            << "fold/unfold, disconnect, reconnect and focus/pause recovery passed\n";
} catch (const std::exception& e) {
  std::cerr << "gamepad check: " << e.what() << '\n';
  return 1;
}
