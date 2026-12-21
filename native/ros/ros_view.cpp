#include "ros_view.hpp"

#include <GLFW/glfw3.h>

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <exception>
#include <iostream>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "../app/playback_keys.hpp"
#include "static_scene.hpp"

namespace sentry {
struct RosView::Impl {
  Session& sim;
  GLFWwindow* window = nullptr;
  mjvCamera camera{};
  mjvOption visual{};
  struct Frame {
    mjvScene scene{};
    mjrRect viewport{};
  };
  // One scene being built, one latest pending scene, one being drawn. Slow
  // rendering replaces the pending frame instead of queuing work or physics.
  std::array<Frame, 3> frames{};
  std::mutex frame_mutex;
  std::condition_variable frame_ready;
  int pending = -1, drawing = -1;
  bool stopping = false, reported = false;
  std::exception_ptr render_failure;
  std::thread renderer;
  unsigned long rendered = 0;
  std::chrono::steady_clock::time_point first_frame{}, final_frame{};
  mjrContext context{};
  Playback& playback;
  bool reset_requested = false, follow = true;
  std::string gamepad_status;
  double mouse_x = 0, mouse_y = 0;
  std::array<double, 3> previous_position{};
  std::chrono::steady_clock::time_point next_frame{};
  std::chrono::steady_clock::duration frame_period;

  Impl(Session& value, Playback& clock, int fps)
      : sim(value),
        playback(clock),
        frame_period(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1. / fps))) {}
  void stop() {
    {
      std::lock_guard lock(frame_mutex);
      stopping = true;
    }
    frame_ready.notify_one();
    if (renderer.joinable()) renderer.join();
  }
  ~Impl() {
    stop();
    if (window) {
      glfwMakeContextCurrent(window);
      mjr_freeContext(&context);
      for (auto& frame : frames) mjv_freeScene(&frame.scene);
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
    mjr_defaultContext(&context);
    for (auto& frame : frames) {
      mjv_defaultScene(&frame.scene);
      mjv_makeScene(sim.model(), &frame.scene, 8000);
      frame.scene.flags[mjRND_SHADOW] = 0;
      frame.scene.flags[mjRND_REFLECTION] = 0;
    }
    mjr_makeContext(sim.model(), &context, mjFONTSCALE_100);
    visual.geomgroup[3] = 0;
    visual.flexgroup[3] = 0;
    camera.type = mjCAMERA_FREE;
    camera.distance = mj_name2id(sim.model(), mjOBJ_NUMERIC, "convoy_start") >= 0 ? 9.0 : 3.0;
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
    // GLFW events and window lifetime stay on the main thread. Only the GL
    // context moves, after it has been detached from its previous owner.
    glfwMakeContextCurrent(nullptr);
    renderer = std::thread([this] { render(); });
  }

  void render() {
    try {
      glfwMakeContextCurrent(window);
      if (glfwGetCurrentContext() != window)
        throw std::runtime_error("Cannot bind ROS rendering context");
      for (;;) {
        int index;
        {
          std::unique_lock lock(frame_mutex);
          frame_ready.wait(lock, [&] { return stopping || pending >= 0; });
          if (stopping) break;
          drawing = index = pending;
          pending = -1;
        }
        auto& frame = frames[index];
        mjr_render(frame.viewport, &frame.scene, &context);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, frame.viewport,
                    "ROS simulation\nSpace: pause/resume   N: step   R: reset\n"
                    ", / .: speed   U: unlimited/1x   V: follow/map\n"
                    "Drag: orbit   Right drag: pan   Scroll: zoom   Esc: exit",
                    "", &context);
        glfwSwapBuffers(window);
        final_frame = std::chrono::steady_clock::now();
        if (!rendered++) first_frame = final_frame;
        {
          std::lock_guard lock(frame_mutex);
          drawing = -1;
        }
      }
    } catch (...) {
      std::lock_guard lock(frame_mutex);
      render_failure = std::current_exception();
    }
    glfwMakeContextCurrent(nullptr);
  }

  void finish() {
    stop();
    if (!reported) {
      reported = true;
      const double elapsed = std::chrono::duration<double>(final_frame - first_frame).count();
      std::cerr << "ROS desktop frames=" << rendered
                << " average_fps=" << (rendered > 1 && elapsed > 0 ? (rendered - 1) / elapsed : 0.)
                << '\n';
    }
    if (render_failure) std::rethrow_exception(render_failure);
  }

  bool update(bool& reset) {
    glfwPollEvents();
    if (glfwWindowShouldClose(window)) return false;
    reset = reset || reset_requested;
    int index = 0;
    {
      std::lock_guard lock(frame_mutex);
      if (render_failure) std::rethrow_exception(render_failure);
      while (index == pending || index == drawing) ++index;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now < next_frame) return true;
    if (next_frame == std::chrono::steady_clock::time_point{}) next_frame = now;
    next_frame += frame_period * (1 + (now - next_frame) / frame_period);
    if (follow)
      for (int i = 0; i < 3; ++i) camera.lookat[i] += sim.data()->qpos[i] - previous_position[i];
    for (int i = 0; i < 3; ++i) previous_position[i] = sim.data()->qpos[i];
    auto title = "Sentry MuJoCo | ROS + full firmware | " + playback_status(playback, sim.data()->time);
    if (!gamepad_status.empty()) title += " | " + gamepad_status;
    glfwSetWindowTitle(window, title.c_str());
    int width, height;
    glfwGetFramebufferSize(window, &width, &height);
    if (width <= 0 || height <= 0) return true;
    auto& frame = frames[index];
    frame.viewport = {0, 0, width, height};
    update_scene(sim.model(), sim.data(), &visual, nullptr, &camera, mjCAT_ALL, &frame.scene);
    {
      std::lock_guard lock(frame_mutex);
      pending = index;
    }
    frame_ready.notify_one();
    return true;
  }
};

RosView::RosView(Session& sim, Playback& playback, int width, int height, int fps)
    : impl_(std::make_unique<Impl>(sim, playback, fps)) {
  impl_->initialize(width, height);
}
RosView::~RosView() = default;
bool RosView::update(bool& reset) { return impl_->update(reset); }
void RosView::gamepad_status(std::string status) {
  impl_->gamepad_status = std::move(status);
}
void RosView::finish() { impl_->finish(); }
}  // namespace sentry
