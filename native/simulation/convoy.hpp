#pragma once
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace sentry {
inline constexpr std::array cart_names{"red", "blue", "cyan", "orange"};

// RMUC cross slope measured from the collision mesh, valid on the two traffic lanes.
inline double lane_height(double y) { return .096 - .026186 * std::abs(y - 7.3); }

struct Patrol {
  const mjtNum* route = nullptr;
  int length = 0, next = 0, drive = -1;
  double x = 0, y = 0, z = 0, dx = 0, dy = 0;
  bool shuttle = false;

  void reset(const mjModel* m, const std::string& name, int start) {
    const int id = mj_name2id(m, mjOBJ_NUMERIC, name.c_str());
    drive = mj_name2id(m, mjOBJ_ACTUATOR, (name + "_x").c_str());
    if (id < 0 || drive < 0 || drive + 2 >= m->nu ||
        m->numeric_size[id] < 8 || m->numeric_size[id] % 4)
      throw std::runtime_error("Invalid convoy model for " + name);
    route = m->numeric_data + m->numeric_adr[id];
    length = m->numeric_size[id] / 4;
    shuttle = name == "orange";
    next = 1;
    while (!shuttle && next < length && route[4 * next] < start) ++next;
    x = route[4 * next - 2];
    y = route[4 * next - 1];
    z = lane_height(y);
    dx = dy = 0.;
  }

  void update(mjData* data, double dt, unsigned goal) {
    if (next < length && route[4 * next] <= goal) {
      const auto* target = route + 4 * next;
      const double vx = target[2] - x - dx, vy = target[3] - y - dy;
      const double distance = std::hypot(vx, vy);
      const double step = (shuttle ? route[5] : target[1]) * dt;
      if (distance <= step) {
        dx = target[2] - x;
        dy = target[3] - y;
        next = shuttle ? 1 - next : next + 1;
      } else {
        dx += step * vx / distance;
        dy += step * vy / distance;
      }
    }
    data->ctrl[drive] = dx;
    data->ctrl[drive + 1] = dy;
    data->ctrl[drive + 2] = lane_height(y + dy) - z;
  }
};
}  // namespace sentry
