// Test double for the desktop window only. Keep ros_main, the SDL controller
// reader, simulation, sensor publishers and firmware arbitration unchanged.
#include <SDL.h>
#include <fcntl.h>
#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <stdexcept>

#include "CMD.hpp"
#include "ros_view.hpp"

namespace sentry {
struct RosView::Impl {
  Session& sim;
  int fd = std::stoi(std::getenv("VIRTUAL_PAD_FD"));
  SDL_Joystick* pad = nullptr;
  int id = -1;
  bool focus = true;
  LibXR::Topic::ASyncSubscriber<CMD::ChassisControl> controls{"control_state"};
  std::ofstream log{"controls.csv"};

  explicit Impl(Session& session) : sim(session) {
    if (fcntl(fd, F_SETFL, O_NONBLOCK) < 0) throw std::runtime_error("virtual pad input");
    log << "t_s,source,online,vx,vy,fold_request\n";
    if (SDL_NumJoysticks() != 0) throw std::runtime_error("expected isolated SDL");
    attach();
  }
  void attach() {
    SDL_VirtualJoystickDesc desc{};
    desc.version = SDL_VIRTUAL_JOYSTICK_DESC_VERSION;
    desc.type = SDL_JOYSTICK_TYPE_GAMECONTROLLER;
    desc.naxes = SDL_CONTROLLER_AXIS_MAX;
    desc.nbuttons = SDL_CONTROLLER_BUTTON_MAX;
    desc.vendor_id = 0xf055;
    desc.product_id = 0xf001;
    desc.name = "Virtual RMUC controller";
    id = SDL_JoystickAttachVirtualEx(&desc);
    if (id < 0 || !(pad = SDL_JoystickOpen(id))) throw std::runtime_error(SDL_GetError());
  }
  void detach() {
    if (!pad) return;
    SDL_JoystickClose(pad);
    SDL_JoystickDetachVirtual(id);
    pad = nullptr;
  }
  ~Impl() { detach(); }
  bool update() {
    if (controls.Available()) {
      const auto state = controls.GetData();
      const char* source = state.source == CMD::ControlSource::CTRL_SOURCE_RC ? "manual"
                           : state.source == CMD::ControlSource::CTRL_SOURCE_AI ? "navigation"
                                                                                 : "other";
      log << sim.data()->time << ',' << source << ',' << state.rc_online << ','
          << state.command.vx << ',' << state.command.vy << ',' << state.folded_request << '\n';
    }
    controls.StartWaiting();
    char key;
    if (read(fd, &key, 1) != 1) return true;
    if (key == 'q') return false;
    if (key == 'd') detach();
    if (key == 'r' && !pad) attach();
    if (key == 'l') focus = false;
    if (key == 'f') focus = true;
    if (!pad) return true;
    for (const auto [code, button] : {std::pair{'h', SDL_CONTROLLER_BUTTON_DPAD_RIGHT},
                                     std::pair{'m', SDL_CONTROLLER_BUTTON_LEFTSHOULDER},
                                     std::pair{'a', SDL_CONTROLLER_BUTTON_RIGHTSHOULDER},
                                     std::pair{'b', SDL_CONTROLLER_BUTTON_B}}) {
      if (SDL_JoystickSetVirtualButton(pad, button, code == key) < 0)
        throw std::runtime_error(SDL_GetError());
    }
    if (SDL_JoystickSetVirtualAxis(pad, SDL_CONTROLLER_AXIS_LEFTY, key == 'v' ? -3500 : 0) < 0)
      throw std::runtime_error(SDL_GetError());
    return true;
  }
};
RosView::RosView(Session& sim, Playback&, int, int, int) : impl_(std::make_unique<Impl>(sim)) {}
RosView::~RosView() = default;
bool RosView::update(bool&) { return impl_->update(); }
void RosView::gamepad_status(std::string) {}
void RosView::finish() {}
}  // namespace sentry
