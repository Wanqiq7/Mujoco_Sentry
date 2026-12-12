#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLFW/glfw3.h>
#define GLFW_EXPOSE_NATIVE_X11
#include <GLFW/glfw3native.h>
#include <X11/keysym.h>
#include <png.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <deque>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "app.hpp"
#include "app/playback_keys.hpp"
namespace sentry {
namespace {
struct View {
  Session& sim;
  const Options& options;
  GLFWwindow* window = nullptr;
  mjvCamera camera{};
  mjvOption visual{};
  mjvScene scene{};
  mjrContext context{};
  bool focused = true, reset_requested = false;
  Playback playback;
  bool left = false, right = false, sprint = false, variable = false,
       coupling = false, slope = true, freeze = false, limit = false, trail = true, ideal = false;
  std::array<bool, 6> groups{false, false, false, true, false, true};
  std::array<bool, 4> suppressed{};
  std::array<mjvFigure, 6> figures{};
  std::deque<Sample> history;
  std::deque<std::array<double, 4>> trace;
  std::array<double, 3> follow_position{};
  double follow_heading = 0;
  std::chrono::steady_clock::time_point next_title{};
  double spin = 0, mouse_x = 0, mouse_y = 0, scroll = 0;
  int camera_index = 0, width = 1440, height = 900, scroll_offset = 0, left_scroll = 0;
  View(Session& s, const Options& o)
      : sim(s),
        options(o),
        playback(o.rate.value_or(1.)),
        variable(o.config.variable_rotor),
        coupling(o.config.coupling_ff),
        slope(o.config.slope_compensation),
        limit(o.config.pitch_limit),
        ideal(o.config.kinematic),
        spin(o.config.spin),
        width(o.width),
        height(o.height) {
    mjv_defaultCamera(&camera);
    mjv_defaultOption(&visual);
    mjv_defaultScene(&scene);
    mjr_defaultContext(&context);
    sim.model()->vis.quality.offsamples = 0;
    mjv_makeScene(sim.model(), &scene, 6000);
    scene.flags[mjRND_SHADOW] = 0;
    scene.flags[mjRND_REFLECTION] = 0;
    mjr_makeContext(sim.model(), &context, mjFONTSCALE_100);
    const char* titles[] = {"World Yaw Rates (deg/s)", "Small Yaw Rel & World Pitch (deg)",
                            "Chassis Spin (deg/s)",    "Move Velocity (m/s)",
                            "Body Tilt & Wheel Slip",  "Gimbal Tracking Error (deg)"};
    const char* labels[6][6] = {
        {"Small Actual", "Small Ref", "Big Yaw"},
        {"Small Rel", "Rel Ref", "World Pitch", "Pitch Ref"},
        {"Chassis Actual", "Chassis Cmd"},
        {"Vx Cmd", "Vx Meas", "Vy Cmd", "Vy Meas"},
        {"Roll (deg)", "Pitch (deg)", "Slip RF", "Slip LF", "Slip LB", "Slip RB"},
        {"Big Yaw", "Small Yaw", "Pitch"}};
    const float colors[6][3] = {{.2, .95, .68}, {.95, .97, 1}, {.2, .8, .98},
                                {1, .58, .22},  {.9, .7, .4},  {.55, .75, 1}};
    for (int i = 0; i < 6; ++i) {
      auto& f = figures[i];
      mjv_defaultFigure(&f);
      std::snprintf(f.title, sizeof(f.title), "%s", titles[i]);
      std::strcpy(f.xlabel, "simulation time (s)");
      f.flg_extend = 1;
      f.flg_legend = 1;
      for (int l = 0; l < 6; ++l) {
        std::copy(colors[l], colors[l] + 3, f.linergb[l]);
        if (labels[i][l]) std::strcpy(f.linename[l], labels[i][l]);
      }
      f.linergb[6][0] = 1;
      f.linergb[6][1] = .5;
      f.linergb[6][2] = .1;
      std::strcpy(f.linename[6], "Rotor transition");
    }
    apply_camera(o.camera);
    if (o.camera == "top") camera_index = 1;
    if (o.camera == "side") camera_index = 2;
    if (o.camera == "big_yaw") camera_index = 3;
  }
  ~View() {
    mjr_freeContext(&context);
    mjv_freeScene(&scene);
  }
  void apply_camera(const std::string& mode) {
    camera.type = mjCAMERA_FREE;
    camera.distance = 2.6;
    camera.azimuth = 135;
    camera.elevation = -22;
    auto state = sim.sample();
    follow_position = {state.x, state.y, sim.data()->qpos[2]};
    follow_heading = state.big_yaw;
    camera.lookat[0] = options.follow_camera ? state.x : 0;
    camera.lookat[1] = options.follow_camera ? state.y : 0;
    camera.lookat[2] = .45 + (options.follow_camera ? sim.data()->qpos[2] : 0);
    if (mode == "top") {
      camera.elevation = -89;
      camera.distance = 3.4;
    }
    if (mode == "side") {
      camera.azimuth = 90;
      camera.elevation = -5;
    }
    if (mode == "big_yaw") {
      camera.azimuth = sim.sample().big_yaw * 180 / M_PI;
      camera.elevation = -15;
    }
  }
  std::array<bool, 4> physical_keys() const {
    std::array<bool, 4> down{};
    if (!window) return down;
    char keys[32]{};
    auto* display = glfwGetX11Display();
    XQueryKeymap(display, keys);
    const KeySym symbols[] = {XK_w, XK_s, XK_a, XK_d};
    for (int i = 0; i < 4; ++i) {
      auto code = XKeysymToKeycode(display, symbols[i]);
      down[i] = (keys[code / 8] & (1 << (code % 8))) != 0;
    }
    return down;
  }
  void cancel() {
    suppressed = physical_keys();
    sim.command(0, 0);
  }
  void input() {
    if (!window || playback.paused() || !focused) {
      sim.command(0, 0);
      return;
    }
    auto held = physical_keys();
    double down[4]{};
    for (int i = 0; i < 4; ++i) {
      if (!held[i]) suppressed[i] = false;
      down[i] = held[i] && !suppressed[i];
    }
    double x = down[0] - down[1], y = down[2] - down[3], n = std::max(1., std::hypot(x, y)),
           v = sprint ? options.config.sprint_speed : options.config.move_speed;
    sim.command(v * x / n, v * y / n);
  }
  void key(int key) {
    playback_key(playback, key);
    next_title = {};
    switch (key) {
      case GLFW_KEY_ESCAPE:
        glfwSetWindowShouldClose(window, 1);
        break;
      case GLFW_KEY_P:
      case GLFW_KEY_SPACE:
        cancel();
        break;
      case GLFW_KEY_R:
        reset_requested = true;
        break;
      case GLFW_KEY_O: {
        constexpr double presets[] = {0, 3, 6, -4};
        int i = 0;
        while (i < 3 && presets[i] != spin) ++i;
        spin = presets[(i + 1) % 4];
        sim.rotor(spin, variable);
        break;
      }
      case GLFW_KEY_X:
        variable = !variable;
        sim.rotor(spin, variable);
        break;
      case GLFW_KEY_B:
        slope = !slope;
        sim.slope_compensation(slope);
        break;
      case GLFW_KEY_C:
        coupling = !coupling;
        sim.coupling(coupling);
        break;
      case GLFW_KEY_F:
        freeze = !freeze;
        sim.freeze_patrol(freeze);
        break;
      case GLFW_KEY_L:
        limit = !limit;
        sim.pitch_limit(limit);
        break;
      case GLFW_KEY_M:
        ideal = !ideal;
        sim.kinematic(ideal);
        cancel();
        history.clear();
        trace.clear();
        break;
      case GLFW_KEY_Q:
        sprint = !sprint;
        break;
      case GLFW_KEY_T:
        trail = !trail;
        break;
      case GLFW_KEY_H:
        left = !left;
        break;
      case GLFW_KEY_G:
        right = !right;
        break;
      case GLFW_KEY_V: {
        constexpr const char* modes[] = {"iso", "top", "side", "big_yaw"};
        camera_index = (camera_index + 1) % 4;
        apply_camera(modes[camera_index]);
        break;
      }
      default:
        break;
    }
  }
  void sample() {
    auto s = sim.sample();
    history.push_back(s);
    while (history.size() > 300) history.pop_front();
    int id = mj_name2id(sim.model(), mjOBJ_SITE, "muzzle_tip");
    const double* p = sim.data()->site_xpos + 3 * id;
    trace.push_back({p[0], p[1], p[2], s.time});
    while (trace.size() > 220) trace.pop_front();
  }
  void line(const double* a, const double* b, const float* rgba, double width = .004) {
    if (scene.ngeom >= scene.maxgeom) return;
    double size[3]{}, pos[3]{}, mat[9]{1, 0, 0, 0, 1, 0, 0, 0, 1};
    auto& g = scene.geoms[scene.ngeom++];
    mjv_initGeom(&g, mjGEOM_CAPSULE, size, pos, mat, rgba);
    mjv_connector(&g, mjGEOM_CAPSULE, width, a, b);
  }
  void overlays() {
    float cyan[] = {.2f, .85f, 1, 1}, gold[] = {1, .7f, .1f, 1}, red[] = {1, .25f, .2f, 1},
          green[] = {.2f, 1, .3f, 1};
    if (trail)
      for (size_t i = 3; i < trace.size(); i += 3) {
        float phase = std::fmod(trace[i][3] / options.config.small_yaw_period, 1.);
        float color[4] = {.2f + .8f * phase, .85f - .6f * phase, 1.f - .7f * phase, 1};
        line(trace[i - 3].data(), trace[i].data(), color, .002);
      }
    int id = mj_name2id(sim.model(), mjOBJ_SITE, "muzzle_tip");
    auto* start = sim.data()->site_xpos + 3 * id;
    auto* r = sim.data()->site_xmat + 9 * id;
    double end[3];
    for (int j = 0; j < 3; ++j) end[j] = start[j] + .7 * r[3 * j];
    line(start, end, gold);
    auto s = sim.sample();
    int bid = mj_name2id(sim.model(), mjOBJ_BODY, "chassis_turntable");
    auto* rot = sim.data()->xmat + 9 * bid;
    double center[] = {s.x, s.y, sim.data()->qpos[2] + .32}, force[3];
    for (int j = 0; j < 3; ++j)
      force[j] =
          center[j] + .02 * (rot[3 * j] * s.gravity_forward + rot[3 * j + 1] * s.gravity_left);
    line(center, force, red);
    center[2] += .055;
    for (int j = 0; j < 3; ++j)
      force[j] = center[j] + .02 * (rot[3 * j] * s.comp_forward + rot[3 * j + 1] * s.comp_left);
    line(center, force, cyan);
    for (int j = 0; j < 3; ++j) force[j] = center[j] + .45 * rot[3 * j];
    line(center, force, green);
    double reference_end[3] = {start[0] + .8 * std::cos(s.pitch_ref) * std::cos(s.yaw_ref),
                               start[1] + .8 * std::cos(s.pitch_ref) * std::sin(s.yaw_ref),
                               start[2] + .8 * std::sin(s.pitch_ref)};
    line(start, reference_end, cyan, .002);
    double yaw_origin[3] = {s.x, s.y, center[2]};
    double yaw_tip[3] = {s.x + .6 * std::cos(s.big_yaw), s.y + .6 * std::sin(s.big_yaw), center[2]};
    line(yaw_origin, yaw_tip, gold, .003);
    for (double sign : {-1., 1.}) {
      double a = s.big_yaw + sign * .73303829;
      double tip[3] = {s.x + .6 * std::cos(a), s.y + .6 * std::sin(a), center[2]};
      line(yaw_origin, tip, green, .0015);
    }
    constexpr const char* wheels[] = {"RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel"};
    for (int i = 0; i < 4; ++i) {
      int wheel = mj_name2id(sim.model(), mjOBJ_BODY, wheels[i]);
      auto* pos = sim.data()->xpos + 3 * wheel;
      auto* rotation = sim.data()->xmat + 9 * wheel;
      double base[3] = {pos[0], pos[1], pos[2] + .08}, tip[3];
      // The CAD axles alternate X/Y; motor reaction drives axis cross world-up.
      int column = i % 2;
      double sign = i < 2 ? 1. : -1.;
      double ax = sign * rotation[column], ay = sign * rotation[3 + column];
      tip[0] = base[0] + .06 * s.compensation[i] / s.radius * ay;
      tip[1] = base[1] - .06 * s.compensation[i] / s.radius * ax;
      tip[2] = base[2];
      line(base, tip, cyan, .003);
    }
    for (int i = 0; i < 36; ++i) {
      double a = i * 2 * M_PI / 36, b = (i + 1) * 2 * M_PI / 36;
      double p[] = {.54 * std::cos(a), .54 * std::sin(a), .004},
             q[] = {.54 * std::cos(b), .54 * std::sin(b), .004};
      line(p, q, gold, .0015);
    }
  }
  int left_width() const { return left ? (width < 900 ? 230 : 300) : (width < 900 ? 25 : 30); }
  int right_width() const { return right ? (width < 900 ? 320 : 440) : (width < 900 ? 25 : 30); }
  void draw() {
    if (window) glfwGetFramebufferSize(window, &width, &height);
    int lw = left_width(), rw = right_width();
    if (width < 900) {
      lw = left ? 230 : 25;
      rw = right ? 320 : 25;
    }
    mjrRect full{0, 0, width, height}, vp{lw, 0, std::max(1, width - lw - rw), height};
    auto s = sim.sample();
    const auto now = std::chrono::steady_clock::now();
    if (window && now >= next_title) {
      char title[192];
      std::snprintf(title, sizeof(title), "Sentry MuJoCo | C++ | %s request=%.3f,%.3f",
                    playback_status(playback, s.time).c_str(), s.request_vx, s.request_vy);
      glfwSetWindowTitle(window, title);
      next_title = now + std::chrono::milliseconds(100);
    }
    if (options.follow_camera) {
      const std::array<double, 3> position{s.x, s.y, sim.data()->qpos[2]};
      for (int axis = 0; axis < 3; ++axis)
        camera.lookat[axis] += position[axis] - follow_position[axis];
      follow_position = position;
    }
    if (camera_index == 3)
      camera.azimuth += std::remainder(s.big_yaw - follow_heading, 2 * M_PI) * 180 / M_PI;
    follow_heading = s.big_yaw;
    mjv_updateScene(sim.model(), sim.data(), &visual, nullptr, &camera, mjCAT_ALL, &scene);
    overlays();
    mjr_rectangle(full, .07f, .08f, .1f, 1);
    mjr_render(vp, &scene, &context);
    mjr_overlay(
        mjFONT_NORMAL, mjGRID_TOPLEFT, vp, playback.paused() ? "PAUSED" : "RUNNING",
        ("t=" + std::to_string(s.time) + " s  speed=" +
         (playback.unlimited() ? "unlimited" : std::to_string(playback.rate()) + "x")).c_str(),
        &context);
    mjrRect lp{0, 0, lw, height}, rp{width - rw, 0, rw, height};
    mjr_rectangle(lp, .10f, .12f, .15f, 1);
    mjr_rectangle(rp, .10f, .12f, .15f, 1);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, lp, left ? "[H] Controls" : "H", "", &context);
    mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, rp, right ? "[G] Telemetry" : "G", "", &context);
    if (left) {
      std::ostringstream values;
      values << std::fixed << std::setprecision(3);
      values << "WASD: world translation\nQ: sprint " << sprint
             << "\nP/Space: pause\nR: reset\nO: fixed rotor " << spin << "\nX: variable rotor "
             << variable << "\nB: slope compensation " << slope << "\nC: coupling feedforward "
             << coupling << "\nF: freeze patrol " << freeze << "\nL: pitch limits " << limit
             << "\nM: ideal playback " << ideal << "\nT: muzzle trail " << trail
             << "\nV: camera\nN: step while paused\n, / .: speed   U: unlimited/1x\n\nPitch: "
             << s.pitch * 180 / M_PI
             << " deg\nYaw: " << s.yaw * 180 / M_PI << " deg\nPosition: " << s.x << ", " << s.y
             << "\nVelocity: " << s.vx << ", " << s.vy << "\nPower: " << s.power
             << " W\nRequested vx/vy: " << s.request_vx << ", " << s.request_vy
             << "\nCommand vx/vy: " << s.cmd_vx << ", " << s.cmd_vy
             << "\nYaw/Pitch error: " << std::remainder(s.yaw - s.yaw_ref, 2 * M_PI) * 180 / M_PI
             << ", " << (s.pitch - s.pitch_ref) * 180 / M_PI
             << "\nRoll/tilt: " << s.roll * 180 / M_PI << ", " << s.tilt * 180 / M_PI
             << "\nSlip RF/LF: " << s.slip[0] << ", " << s.slip[1] << "\nSlip LB/RB: " << s.slip[2]
             << ", " << s.slip[3] << "\nGravity body: " << s.gravity_forward << ", "
             << s.gravity_left << "\nComp demand: " << s.comp_forward << ", " << s.comp_left
             << "\nSaturation F/M/w: " << s.force_saturated << "/" << s.yaw_torque_saturated << "/"
             << s.wheel_speed_saturated << "\nMass: " << s.mass << " kg\nWheel radius: " << s.radius
             << " m";
      std::istringstream rows(values.str());
      std::string line;
      int top = height - 50 + left_scroll;
      const int line_height = context.charHeight + 5;
      while (std::getline(rows, line)) {
        if (top > line_height && top < height - 35) {
          mjrRect row{8, top - line_height, lw - 16, line_height};
          mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, row, line.c_str(), "", &context);
        }
        top -= line_height;
      }
    }
    if (right) {
      int y = height - 45 + scroll_offset;
      for (int g = 0; g < 6; ++g) {
        mjrRect title{width - rw + 5, y - 25, rw - 10, 25};
        mjr_rectangle(title, .17f, .2f, .24f, 1);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, title, figures[g].title, groups[g] ? "-" : "+",
                    &context);
        y -= 28;
        if (!groups[g]) continue;
        auto& f = figures[g];
        for (int l = 0; l < 7; ++l) f.linepnt[l] = 0;
        const Sample* previous = nullptr;
        for (auto& h : history) {
          double values[7]{};
          int count = 0;
          const double deg = 180 / M_PI;
          const double dt = previous ? h.time - previous->time : 0;
          switch (g) {
            case 0:
              count = 3;
              if (dt > 0) {
                values[0] = std::remainder(h.yaw - previous->yaw, 2 * M_PI) / dt * deg;
                values[1] = std::remainder(h.yaw_ref - previous->yaw_ref, 2 * M_PI) / dt * deg;
                values[2] = std::remainder(h.big_yaw - previous->big_yaw, 2 * M_PI) / dt * deg;
              }
              break;
            case 1:
              count = 4;
              values[0] = h.relative_yaw * deg;
              values[1] = h.relative_ref * deg;
              values[2] = h.pitch * deg;
              values[3] = h.pitch_ref * deg;
              break;
            case 2:
              count = 2;
              values[0] = h.wz * deg;
              values[1] = h.cmd_wz * deg;
              break;
            case 3:
              count = 4;
              values[0] = h.cmd_vx;
              values[1] = h.vx;
              values[2] = h.cmd_vy;
              values[3] = h.vy;
              break;
            case 4:
              count = 6;
              values[0] = h.roll * deg;
              values[1] = h.tilt * deg;
              for (int j = 0; j < 4; ++j) values[j + 2] = h.slip[j];
              break;
            case 5:
              count = 3;
              values[0] = std::remainder(h.big_yaw - h.big_ref, 2 * M_PI) * deg;
              values[1] = std::remainder(h.relative_yaw - h.relative_ref, 2 * M_PI) * deg;
              values[2] = (h.pitch - h.pitch_ref) * deg;
              break;
          }
          for (int l = 0; l < count; ++l) {
            int n = f.linepnt[l]++;
            f.linedata[l][2 * n] = h.time;
            f.linedata[l][2 * n + 1] = values[l];
          }
          if (h.rotor_transition) {
            int n = f.linepnt[6];
            if (n + 2 < mjMAXLINEPNT) {
              f.linedata[6][2 * n] = h.time;
              f.linedata[6][2 * n + 1] = 0;
              f.linedata[6][2 * n + 2] = h.time;
              f.linedata[6][2 * n + 3] = g == 2 ? 15 : .05;
              f.linepnt[6] += 2;
            }
          }
          previous = &h;
        }
        f.range[0][0] = std::max(0., s.time - 6);
        f.range[0][1] = std::max(6., s.time);
        mjrRect plot{width - rw + 5, y - 185, rw - 10, 185};
        if (plot.bottom >= 0 && plot.bottom + plot.height <= height) mjr_figure(plot, &f, &context);
        y -= 190;
      }
    }
  }
};
struct Offscreen {
  EGLDisplay display = EGL_NO_DISPLAY;
  EGLContext context = EGL_NO_CONTEXT;
  EGLSurface surface = EGL_NO_SURFACE;
  Offscreen(int width, int height) {
    auto platform = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
        eglGetProcAddress("eglGetPlatformDisplayEXT"));
    display = platform ? platform(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr)
                       : eglGetDisplay(EGL_DEFAULT_DISPLAY);
    EGLint major, minor;
    if (display == EGL_NO_DISPLAY || !eglInitialize(display, &major, &minor))
      throw std::runtime_error("Cannot initialize EGL offscreen display");
    if (!eglBindAPI(EGL_OPENGL_API)) throw std::runtime_error("EGL OpenGL API unavailable");
    EGLint attributes[] = {EGL_SURFACE_TYPE,
                           EGL_PBUFFER_BIT,
                           EGL_RENDERABLE_TYPE,
                           EGL_OPENGL_BIT,
                           EGL_RED_SIZE,
                           8,
                           EGL_GREEN_SIZE,
                           8,
                           EGL_BLUE_SIZE,
                           8,
                           EGL_DEPTH_SIZE,
                           24,
                           EGL_NONE};
    EGLConfig config;
    EGLint count;
    if (!eglChooseConfig(display, attributes, &config, 1, &count) || count < 1)
      throw std::runtime_error("No EGL OpenGL framebuffer");
    EGLint size[] = {EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE};
    surface = eglCreatePbufferSurface(display, config, size);
    context = eglCreateContext(display, config, EGL_NO_CONTEXT, nullptr);
    if (surface == EGL_NO_SURFACE || context == EGL_NO_CONTEXT ||
        !eglMakeCurrent(display, surface, surface, context))
      throw std::runtime_error("Cannot create EGL offscreen context");
  }
  ~Offscreen() {
    eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    eglDestroyContext(display, context);
    eglDestroySurface(display, surface);
    eglTerminate(display);
  }
};
void png(const std::filesystem::path& path, const std::vector<unsigned char>& pixels, int width,
         int height) {
  png_image image{};
  image.version = PNG_IMAGE_VERSION;
  image.width = width;
  image.height = height;
  image.format = PNG_FORMAT_RGB;
  std::vector<unsigned char> flipped(pixels.size());
  for (int y = 0; y < height; ++y)
    std::memcpy(flipped.data() + y * width * 3, pixels.data() + (height - 1 - y) * width * 3,
                width * 3);
  if (!png_image_write_to_file(&image, path.c_str(), 0, flipped.data(), 0, nullptr))
    throw std::runtime_error("PNG write failed: " + std::string(image.message));
}
}  // namespace
ViewerExit viewer(Session& sim, const Options& o, Recorder& recorder) {
  glfwSetErrorCallback([](int, const char* error) { std::cerr << "GLFW: " << error << '\n'; });
  if (!glfwInit())
    throw std::runtime_error(
        "Cannot open desktop display; use --headless or --snapshot-dir for EGL rendering");
  GLFWwindow* w = glfwCreateWindow(o.width, o.height, "Sentry MuJoCo | C++", nullptr, nullptr);
  if (!w) {
    glfwTerminate();
    throw std::runtime_error("Cannot create GLFW window");
  }
  glfwSetWindowSizeLimits(w, 640, 480, GLFW_DONT_CARE, GLFW_DONT_CARE);
  glfwMakeContextCurrent(w);
  glfwSwapInterval(0);
  std::cerr << "OpenGL renderer: " << glGetString(GL_RENDERER) << '\n';
  ViewerExit result = ViewerExit::Closed;
  {
    View v(sim, o);
    v.window = w;
    // Keys held across a reset are not commands in the new session.
    if (o.resuming) v.suppressed = v.physical_keys();
    glfwSetWindowUserPointer(w, &v);
    glfwSetKeyCallback(w, [](GLFWwindow* w, int key, int, int action, int) {
      auto& view = *static_cast<View*>(glfwGetWindowUserPointer(w));
      if (action == GLFW_PRESS) view.key(key);
    });
    glfwSetWindowFocusCallback(w, [](GLFWwindow* w, int focused) {
      auto& view = *static_cast<View*>(glfwGetWindowUserPointer(w));
      view.focused = focused;
      if (!focused) view.cancel();
    });
    glfwSetScrollCallback(w, [](GLFWwindow* w, double, double dy) {
      auto& v = *static_cast<View*>(glfwGetWindowUserPointer(w));
      double x, y;
      glfwGetCursorPos(w, &x, &y);
      if (v.right && x > v.width - v.right_width())
        v.scroll_offset = std::clamp(v.scroll_offset - int(dy * 45), 0, 1100);
      else if (v.left && x < v.left_width())
        v.left_scroll = std::clamp(v.left_scroll - int(dy * 45), 0, 600);
      else
        mjv_moveCamera(v.sim.model(), mjMOUSE_ZOOM, 0, -.05 * dy, &v.camera);
    });
    glfwSetMouseButtonCallback(w, [](GLFWwindow* w, int button, int action, int) {
      auto& v = *static_cast<View*>(glfwGetWindowUserPointer(w));
      glfwGetCursorPos(w, &v.mouse_x, &v.mouse_y);
      if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return;
      double x = v.mouse_x, y = v.mouse_y;
      if (y < 40) {
        if (x < v.left_width())
          v.left = !v.left;
        else if (x > v.width - v.right_width())
          v.right = !v.right;
      } else if (v.right && x > v.width - v.right_width()) {
        int yy = 45 - v.scroll_offset;
        for (int i = 0; i < 6; ++i) {
          if (y >= yy && y < yy + 28) {
            v.groups[i] = !v.groups[i];
            break;
          }
          yy += 28 + (v.groups[i] ? 190 : 0);
        }
      }
    });
    glfwSetCursorPosCallback(w, [](GLFWwindow* w, double x, double y) {
      auto& v = *static_cast<View*>(glfwGetWindowUserPointer(w));
      double dx = (x - v.mouse_x) / v.height, dy = (y - v.mouse_y) / v.height;
      v.mouse_x = x;
      v.mouse_y = y;
      if (x < v.left_width() || x > v.width - v.right_width()) return;
      bool l = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS,
           r = glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
      if (l || r)
        mjv_moveCamera(v.sim.model(), r ? mjMOUSE_MOVE_V : mjMOUSE_ROTATE_V, dx, dy, &v.camera);
    });
    // Show the initial frame before any step or wall-time accumulation.
    v.draw();
    glfwSwapBuffers(w);
    auto previous = std::chrono::steady_clock::now();
    v.playback.reset_pacing();
    int frames = 0;
    double wall = 0;
    double open_wall = 0, closed_wall = 0;
    int open_frames = 0, closed_frames = 0;
    const auto finished = [&] {
      return o.duration_set && !o.benchmark &&
             simulation_steps(sim.data()->time) >= simulation_steps(o.duration);
    };
    while (!glfwWindowShouldClose(w) && !finished()) {
      glfwPollEvents();
      if (v.reset_requested) {
        result = ViewerExit::Reset;
        break;
      }
      auto now = std::chrono::steady_clock::now();
      double dt = std::chrono::duration<double>(now - previous).count();
      previous = now;
      wall += dt;
      if (v.left || v.right) {
        open_wall += dt;
        ++open_frames;
      } else {
        closed_wall += dt;
        ++closed_frames;
      }
      if (o.benchmark) {
        v.left = v.right = wall >= o.duration / 2;
        if (wall >= o.duration) break;
      }
      v.input();
      const auto frame_end = now + std::chrono::milliseconds(16);
      while (!finished() && std::chrono::steady_clock::now() < frame_end && v.playback.take_step()) {
        if (o.move_profile != "none") {
          auto move = move_profile(o, sim.sample().time);
          sim.command(move[0], move[1]);
        }
        sim.step();
        recorder.append(sim.sample());
        if (simulation_steps(sim.data()->time) % 20 == 0) v.sample();
      }
      v.draw();
      glfwSwapBuffers(w);
      ++frames;
      if (v.playback.paused() || !v.playback.unlimited()) std::this_thread::sleep_until(frame_end);
    }
    std::cerr << "Panels collapsed FPS=" << (closed_wall > 0 ? closed_frames / closed_wall : 0)
              << " expanded FPS=" << (open_wall > 0 ? open_frames / open_wall : 0) << '\n';
    std::cerr << "Desktop frames=" << frames << " average_fps=" << frames / wall << '\n';
  }
  glfwDestroyWindow(w);
  glfwTerminate();
  return result;
}
void media(Session& sim, const Options& o, Recorder& recorder) {
  Offscreen offscreen(o.width, o.height);
  View view(sim, o);
  view.left = view.right = true;
  sim.model()->vis.global.offwidth = o.width;
  sim.model()->vis.global.offheight = o.height;
  mjr_resizeOffscreen(o.width, o.height, &view.context);
  mjr_setBuffer(mjFB_OFFSCREEN, &view.context);
  int fd = -1;
  pid_t child = -1;
  struct VideoGuard {
    int& fd;
    pid_t& child;
    struct sigaction old_action{};
    VideoGuard(int& f, pid_t& c) : fd(f), child(c) {
      struct sigaction action{};
      action.sa_handler = SIG_IGN;
      sigemptyset(&action.sa_mask);
      sigaction(SIGPIPE, &action, &old_action);
    }
    ~VideoGuard() {
      if (fd >= 0) close(fd);
      if (child > 0) {
        int status;
        while (waitpid(child, &status, 0) < 0 && errno == EINTR) {
        }
      }
      sigaction(SIGPIPE, &old_action, nullptr);
    }
  } guard(fd, child);
  if (!o.video.empty()) {
    if (!o.video.parent_path().empty()) std::filesystem::create_directories(o.video.parent_path());
    int descriptors[2];
    if (pipe(descriptors)) throw std::runtime_error("Video pipe failed");
    child = fork();
    if (child == 0) {
      dup2(descriptors[0], STDIN_FILENO);
      close(descriptors[0]);
      close(descriptors[1]);
      std::string size = std::to_string(o.width) + "x" + std::to_string(o.height),
                  fps = std::to_string(o.fps), path = o.video;
      execlp("ffmpeg", "ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
             "-pixel_format", "rgb24", "-video_size", size.c_str(), "-framerate", fps.c_str(), "-i",
             "pipe:0", "-vf", "vflip", "-c:v", "libx264", "-pix_fmt", "yuv420p", path.c_str(),
             nullptr);
      _exit(127);
    }
    close(descriptors[0]);
    fd = descriptors[1];
    if (child < 0) throw std::runtime_error("Cannot start ffmpeg");
  }
  if (!o.snapshot_dir.empty()) std::filesystem::create_directories(o.snapshot_dir);
  std::vector<unsigned char> pixels(o.width * o.height * 3);
  int frames = std::max(1, int(std::ceil(o.duration * o.fps)));
  for (int i = 0; i < frames; ++i) {
    double target = std::min(o.duration, double(i + 1) / o.fps);
    while (sim.sample().time + 1e-9 < target) {
      auto move = move_profile(o, sim.sample().time);
      sim.command(move[0], move[1]);
      sim.step();
      recorder.append(sim.sample());
    }
    view.sample();
    view.draw();
    mjr_readPixels(pixels.data(), nullptr, {0, 0, o.width, o.height}, &view.context);
    if (fd >= 0) {
      size_t offset = 0;
      while (offset < pixels.size()) {
        auto n = write(fd, pixels.data() + offset, pixels.size() - offset);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) throw std::runtime_error("ffmpeg pipe failed");
        offset += n;
      }
    }
    if (!o.snapshot_dir.empty() && (i == 0 || i == frames / 2 || i == frames - 1))
      png(o.snapshot_dir / ("frame-" + std::to_string(i) + ".png"), pixels, o.width, o.height);
  }
  if (fd >= 0) {
    close(fd);
    fd = -1;
    int status;
    pid_t result;
    do {
      result = waitpid(child, &status, 0);
    } while (result < 0 && errno == EINTR);
    child = -1;
    if (result < 0) throw std::runtime_error("Cannot wait for ffmpeg");
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
      throw std::runtime_error("ffmpeg export failed");
  }
}
}  // namespace sentry
