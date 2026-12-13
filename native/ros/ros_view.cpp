#include "ros_view.hpp"
#include "../app/playback_keys.hpp"
#include "static_scene.hpp"

#include <GLFW/glfw3.h>

#include <array>
#include <chrono>
#include <cstdio>
#include <stdexcept>

namespace sentry {
struct RosView::Impl {
  Session& sim;
  GLFWwindow* window = nullptr;
  mjvCamera camera{};
  mjvOption visual{};
  mjvScene scene{};
  mjrContext context{};
  Playback& playback;
  bool reset_requested = false, follow = true;
  std::string gamepad_status;
  double mouse_x = 0, mouse_y = 0;
  std::array<double, 3> previous_position{};
  std::chrono::steady_clock::time_point last_frame{};

  Impl(Session& value, Playback& clock) : sim(value), playback(clock) {}
  ~Impl() {
    if (window) {
      glfwMakeContextCurrent(window);
      mjr_freeContext(&context);
      mjv_freeScene(&scene);
      glfwDestroyWindow(window);
    }
    glfwTerminate();
  }

  void initialize(int width, int height) {
    if (!glfwInit())
      throw std::runtime_error("Cannot open MuJoCo window; check DISPLAY or use --headless");
    window = glfwCreateWindow(width, height, "Sentry MuJoCo | ROS", nullptr, nullptr);
    if (!window) throw std::runtime_error("Cannot create MuJoCo OpenGL window");
    glfwMakeContextCurrent(window);
    glfwSwapInterval(0);
    mjv_defaultCamera(&camera);
    mjv_defaultOption(&visual);
    mjv_defaultScene(&scene);
    mjr_defaultContext(&context);
    mjv_makeScene(sim.model(), &scene, 8000);
    mjr_makeContext(sim.model(), &context, mjFONTSCALE_100);
    visual.geomgroup[3] = 0;
    visual.flexgroup[3] = 0;
    scene.flags[mjRND_SHADOW] = 0;
    scene.flags[mjRND_REFLECTION] = 0;
    camera.type = mjCAMERA_FREE;
    camera.distance = 3.0;
    camera.azimuth = 135;
    camera.elevation = -30;
    for (int i = 0; i < 3; ++i) previous_position[i] = camera.lookat[i] = sim.data()->qpos[i];
    camera.lookat[2] += .25;
    glfwSetWindowUserPointer(window, this);
    glfwSetKeyCallback(window, [](GLFWwindow* w, int key, int, int action, int) {
      if (action != GLFW_PRESS) return;
      auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(w));
      if (key == GLFW_KEY_ESCAPE) glfwSetWindowShouldClose(w, true);
      playback_key(view.playback, key);
      if (key == GLFW_KEY_R) view.reset_requested = true;
      if (key == GLFW_KEY_V) {
        view.follow = !view.follow;
        if (!view.follow) {
          view.camera.lookat[0] = view.sim.model()->stat.center[0];
          view.camera.lookat[1] = view.sim.model()->stat.center[1];
          view.camera.lookat[2] = 0.;
          view.camera.distance = view.sim.model()->stat.extent * 1.1;
          view.camera.elevation = -75;
        } else {
          for (int i = 0; i < 3; ++i) view.camera.lookat[i] = view.sim.data()->qpos[i];
          view.camera.lookat[2] += .25;
          view.camera.distance = 3.;
          view.camera.elevation = -30;
        }
      }
    });
    glfwSetMouseButtonCallback(window, [](GLFWwindow* w, int, int, int) {
      auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(w));
      glfwGetCursorPos(w, &view.mouse_x, &view.mouse_y);
    });
    glfwSetCursorPosCallback(window, [](GLFWwindow* w, double x, double y) {
      auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(w));
      int width, height;
      glfwGetWindowSize(w, &width, &height);
      const double dx = (x - view.mouse_x) / (height > 0 ? height : 1);
      const double dy = (y - view.mouse_y) / (height > 0 ? height : 1);
      view.mouse_x = x;
      view.mouse_y = y;
      const bool right = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
      const bool left = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
      if (left || right)
        mjv_moveCamera(view.sim.model(), right ? mjMOUSE_MOVE_V : mjMOUSE_ROTATE_V, dx, dy,
                       &view.camera);
    });
    glfwSetScrollCallback(window, [](GLFWwindow* w, double, double amount) {
      auto& view = *static_cast<Impl*>(glfwGetWindowUserPointer(w));
      mjv_moveCamera(view.sim.model(), mjMOUSE_ZOOM, 0., -.05 * amount, &view.camera);
    });
  }

  bool update(bool& reset) {
    glfwPollEvents();
    if (glfwWindowShouldClose(window)) return false;
    reset = reset || reset_requested;
    const auto now = std::chrono::steady_clock::now();
    if (now - last_frame < std::chrono::milliseconds(33)) return true;
    last_frame = now;
    if (follow)
      for (int i = 0; i < 3; ++i) camera.lookat[i] += sim.data()->qpos[i] - previous_position[i];
    for (int i = 0; i < 3; ++i) previous_position[i] = sim.data()->qpos[i];
    auto title = "Sentry MuJoCo | ROS | " + playback_status(playback, sim.data()->time);
    if (!gamepad_status.empty()) title += " | " + gamepad_status;
    glfwSetWindowTitle(window, title.c_str());
    int width, height;
    glfwGetFramebufferSize(window, &width, &height);
    if (width <= 0 || height <= 0) return true;
    update_scene(sim.model(), sim.data(), &visual, nullptr, &camera, mjCAT_ALL, &scene);
    mjr_render({0, 0, width, height}, &scene, &context);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, {0, 0, width, height},
                "ROS simulation\nSpace: pause/resume   N: step   R: reset\n"
                ", / .: speed   U: unlimited/1x   V: follow/map\n"
                "Drag: orbit   Right drag: pan   Scroll: zoom   Esc: exit",
                "", &context);
    glfwSwapBuffers(window);
    return true;
  }
};

RosView::RosView(Session& sim, Playback& playback, int width, int height)
    : impl_(std::make_unique<Impl>(sim, playback)) {
  impl_->initialize(width, height);
}
RosView::~RosView() = default;
bool RosView::update(bool& reset) { return impl_->update(reset); }
bool RosView::focused() const { return glfwGetWindowAttrib(impl_->window, GLFW_FOCUSED); }
void RosView::gamepad_status(std::string status) {
  impl_->gamepad_status = std::move(status);
}
}  // namespace sentry
