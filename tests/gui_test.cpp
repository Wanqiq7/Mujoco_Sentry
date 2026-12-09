#include <X11/Xatom.h>
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/extensions/XTest.h>
#include <X11/keysym.h>
#include <png.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <vector>
Window find(Display* d, Window root, pid_t process) {
  char* name = nullptr;
  if (XFetchName(d, root, &name) && name) {
    bool match = std::strstr(name, "Sentry MuJoCo");
    XFree(name);
    if (match) {
      Atom actual;
      int format;
      unsigned long count, remaining;
      unsigned char* data = nullptr;
      if (XGetWindowProperty(d, root, XInternAtom(d, "_NET_WM_PID", False), 0, 1, False,
                             XA_CARDINAL, &actual, &format, &count, &remaining, &data) == Success &&
          data) {
        bool owned = count == 1 &&
                     *reinterpret_cast<unsigned long*>(data) == static_cast<unsigned long>(process);
        XFree(data);
        if (owned) return root;
      }
    }
  }
  Window parent, root_return, *children;
  unsigned count;
  if (XQueryTree(d, root, &root_return, &parent, &children, &count)) {
    for (unsigned i = 0; i < count; ++i) {
      auto w = find(d, children[i], process);
      if (w) {
        XFree(children);
        return w;
      }
    }
    if (children) XFree(children);
  }
  return 0;
}
int main(int argc, char** argv) try {
  if (argc != 4) throw std::runtime_error("executable csv screenshot required");
  Display* d = XOpenDisplay(nullptr);
  if (!d) throw std::runtime_error("GUI acceptance requires DISPLAY");
  pid_t child = fork();
  if (child == 0) {
    execl(argv[1], argv[1], "--csv", argv[2], nullptr);
    _exit(127);
  }
  if (child < 0) throw std::runtime_error("fork failed");
  struct ChildGuard {
    pid_t pid;
    ~ChildGuard() {
      if (pid > 0) {
        kill(pid, SIGTERM);
        waitpid(pid, nullptr, 0);
      }
    }
  } guard{child};
  auto wait = [](int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
  Window w = 0;
  for (int i = 0; i < 100 && !w; ++i) {
    wait(100);
    w = find(d, DefaultRootWindow(d), child);
  }
  if (!w) throw std::runtime_error("Native window did not open");
  XSetInputFocus(d, w, RevertToParent, CurrentTime);
  XFlush(d);
  wait(500);
  auto key = [&](KeySym sym, bool down) {
    XTestFakeKeyEvent(d, XKeysymToKeycode(d, sym), down, CurrentTime);
    XFlush(d);
  };
  auto tap = [&](KeySym sym) {
    key(sym, true);
    wait(60);
    key(sym, false);
  };
  auto request = [&]() {
    char* title = nullptr;
    XFetchName(d, w, &title);
    double t = 0, x = 0, y = 0;
    if (!title ||
        std::sscanf(title, "Sentry MuJoCo | C++ | t=%lf request=%lf,%lf", &t, &x, &y) != 3)
      throw std::runtime_error("Window telemetry unavailable");
    XFree(title);
    return std::array<double, 3>{t, x, y};
  };
  auto stationary_request = [&](const char* stage) {
    auto value = request();
    if (std::hypot(value[1], value[2]) > .001)
      throw std::runtime_error(std::string(stage) +
                               ": held input resumed, request=" + std::to_string(value[1]));
  };
  tap(XK_r);
  wait(200);
  key(XK_w, true);
  wait(1800);
  key(XK_w, false);
  wait(1300);
  for (auto [symbol, axis, sign] : std::array<std::tuple<KeySym, int, double>, 3>{
           {{XK_s, 1, -1}, {XK_a, 2, 1}, {XK_d, 2, -1}}}) {
    key(symbol, true);
    wait(200);
    auto value = request();
    if (value[axis] * sign < 1.4) throw std::runtime_error("World direction key mapping failed");
    key(symbol, false);
    wait(180);
  }
  key(XK_w, true);
  key(XK_a, true);
  wait(200);
  auto diagonal = request();
  if (std::abs(std::hypot(diagonal[1], diagonal[2]) - 1.5) > .001)
    throw std::runtime_error("Diagonal request is not normalized");
  key(XK_s, true);
  wait(200);
  if (std::abs(request()[1]) > .001) throw std::runtime_error("Opposite directions do not cancel");
  key(XK_w, false);
  key(XK_a, false);
  key(XK_s, false);
  wait(300);
  tap(XK_h);
  tap(XK_g);
  wait(3000);
  XWindowAttributes attr;
  XGetWindowAttributes(d, w, &attr);
  auto* capture = XGetImage(d, w, 0, 0, attr.width, attr.height, AllPlanes, ZPixmap);
  if (!capture) throw std::runtime_error("Window screenshot failed");
  std::vector<unsigned char> rgb(attr.width * attr.height * 3);
  for (int y = 0; y < attr.height; ++y)
    for (int x = 0; x < attr.width; ++x) {
      auto p = XGetPixel(capture, x, y);
      auto offset = (y * attr.width + x) * 3;
      rgb[offset] = (p >> 16) & 255;
      rgb[offset + 1] = (p >> 8) & 255;
      rgb[offset + 2] = p & 255;
    }
  png_image image{};
  image.version = PNG_IMAGE_VERSION;
  image.width = attr.width;
  image.height = attr.height;
  image.format = PNG_FORMAT_RGB;
  if (!png_image_write_to_file(&image, argv[3], 0, rgb.data(), 0, nullptr))
    throw std::runtime_error("Screenshot write failed");
  XDestroyImage(capture);
  // Scroll and collapse a group through real pointer events.
  XTestFakeMotionEvent(d, -1, 1300, 200, CurrentTime);
  XTestFakeButtonEvent(d, 5, True, CurrentTime);
  XTestFakeButtonEvent(d, 5, False, CurrentTime);
  XFlush(d);
  wait(200);
  XResizeWindow(d, w, 1000, 700);
  XFlush(d);
  wait(400);
  XResizeWindow(d, w, 1440, 900);
  XFlush(d);
  wait(400);
  tap(XK_g);
  tap(XK_h);
  // A pause while W is held suppresses that held key until a real release.
  key(XK_w, true);
  wait(200);
  tap(XK_space);
  wait(400);
  const double paused_time = request()[0];
  wait(300);
  if (request()[0] != paused_time) throw std::runtime_error("Pause advanced simulation time");
  tap(XK_space);
  wait(500);
  stationary_request("pause");
  key(XK_w, false);
  wait(150);
  // Reset while held: elapsed time restarts and no inherited movement request.
  key(XK_w, true);
  wait(200);
  tap(XK_r);
  wait(450);
  stationary_request("reset");
  key(XK_w, false);
  wait(150);
  // Focus loss while held must not resume movement when focus returns.
  key(XK_w, true);
  wait(200);
  XSetInputFocus(d, DefaultRootWindow(d), RevertToParent, CurrentTime);
  XFlush(d);
  wait(250);
  XSetInputFocus(d, w, RevertToParent, CurrentTime);
  XFlush(d);
  wait(500);
  stationary_request("focus");
  key(XK_w, false);
  wait(150);
  // Exercise remaining public keyboard commands, including mode reset and camera.
  for (KeySym sym :
       {XK_o, XK_x, XK_b, XK_c, XK_f, XK_l, XK_q, XK_t, XK_v, XK_comma, XK_period, XK_m, XK_m})
    tap(sym);
  wait(300);
  tap(XK_Escape);
  int status;
  waitpid(child, &status, 0);
  guard.pid = -1;
  XCloseDisplay(d);
  if (!WIFEXITED(status) || WEXITSTATUS(status))
    throw std::runtime_error("Viewer did not exit cleanly");
  std::ifstream csv(argv[2]);
  std::string line;
  std::getline(csv, line);
  bool moved = false, stopped = false, reset_seen = false;
  double previous_time = 0;
  double max_x = 0, last_cmd = 0;
  while (std::getline(csv, line)) {
    std::stringstream row(line);
    std::vector<double> v;
    std::string cell;
    while (std::getline(row, cell, ',')) v.push_back(std::stod(cell));
    if (v.size() != 36) throw std::runtime_error("CSV columns changed");
    if (v[0] < previous_time) reset_seen = true;
    previous_time = v[0];
    if (v[1] > 1) moved = true;
    if (moved && std::abs(v[1]) < .01 && std::abs(v[3]) < .1) stopped = true;
    max_x = std::max(max_x, v[32]);
    last_cmd = v[1];
  }
  if (!moved || !stopped || !reset_seen || max_x < .3 || std::abs(last_cmd) > .01)
    throw std::runtime_error("Hold/release/pause GUI movement contract failed");
  std::cout << "Native window input, release braking, pause suppression, panel rendering and clean "
               "exit passed\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
