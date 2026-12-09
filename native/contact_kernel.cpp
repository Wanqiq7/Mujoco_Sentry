#include "contact_kernel.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

static double dot(const double* a, const double* b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
static void cross(const double* a, const double* b, double* c) {
  c[0] = a[1] * b[2] - a[2] * b[1];
  c[1] = a[2] * b[0] - a[0] * b[2];
  c[2] = a[0] * b[1] - a[1] * b[0];
}
static double normalize(double* a) {
  double n = std::sqrt(dot(a, a));
  if (n >= 1e-9)
    for (int j = 0; j < 3; ++j) a[j] /= n;
  return n;
}
static void calculate_contact(const double* xmat, const double* xpos, const double* xipos,
                              const double* subtree_com, const double* cvel, const double* qvel,
                              const int* bodies, const int* dofs, int chassis, const double* p,
                              const double* surfaces, double* out) {
  std::memset(out, 0, 22 * sizeof(double));
  const double* com = xipos + 3 * chassis;
  const double* omega = cvel + 6 * chassis;
  const double* velocity = omega + 3;
  for (int i = 0; i < 4; ++i) {
    const double* rot = xmat + 9 * bodies[i];
    const double* wheel = xpos + 3 * bodies[i];
    double axis[3];
    int col = i % 2;
    double sign = i < 2 ? 1. : -1.;
    for (int j = 0; j < 3; ++j) axis[j] = sign * rot[3 * j + col];
    if (normalize(axis) < 1e-9) continue;
    double height = 0., slope = 0.;
    if (std::abs(wheel[1] - p[8]) <= p[9] / 2 && wheel[0] >= p[7]) {
      double x = wheel[0] - p[7];
      if (x <= p[10]) {
        slope = p[13];
        height = slope * x;
      } else if (x <= p[10] + p[11]) {
        slope = p[14];
        height = p[13] * p[10] + slope * (x - p[10]);
      } else if (x <= p[10] + p[11] + p[12])
        height = p[13] * p[10] + p[14] * p[11];
    }
    double normal_dir[3] = {-slope, 0., 1.};
    if (surfaces) {
      height = surfaces[4 * i];
      for (int j = 0; j < 3; ++j) normal_dir[j] = surfaces[4 * i + j + 1];
    }
    normalize(normal_dir);
    double g[3] = {-normal_dir[0], -normal_dir[1], -normal_dir[2]};
    double down[3], roll[3], lat[3];
    double projection = dot(g, axis);
    for (int j = 0; j < 3; ++j) down[j] = g[j] - projection * axis[j];
    if (normalize(down) < 1e-9) {
      down[0] = down[1] = 0.;
      down[2] = -1.;
    }
    cross(axis, g, roll);
    if (normalize(roll) < 1e-9) continue;
    cross(g, roll, lat);
    double contact[3], relative[3], rotational[3], vpt[3], surface[3];
    for (int j = 0; j < 3; ++j) {
      contact[j] = wheel[j] + p[0] * down[j];
      relative[j] = contact[j] - com[j];
    }
    double velocity_relative[3];
    for (int j = 0; j < 3; ++j) velocity_relative[j] = contact[j] - subtree_com[3 * chassis + j];
    cross(omega, velocity_relative, rotational);
    for (int j = 0; j < 3; ++j) {
      vpt[j] = velocity[j] + rotational[j];
      surface[j] = vpt[j] + qvel[dofs[i]] * p[0] * roll[j];
    }
    double delta[3] = {wheel[0] - contact[0], wheel[1] - contact[1], height - contact[2]};
    double penetration = dot(delta, normal_dir);
    double normal =
        penetration > 0 ? std::max(0., p[3] * penetration - p[4] * dot(vpt, normal_dir)) : 0.;
    double vlong = dot(surface, roll), vlat = dot(surface, lat);
    double flong = -p[1] * normal * std::tanh(vlong / p[5]);
    double flat = -p[2] * normal * std::tanh(vlat / p[5]);
    double force[3], torque[3];
    for (int j = 0; j < 3; ++j) {
      force[j] = normal * normal_dir[j] + flong * roll[j] + flat * lat[j];
      out[j] += force[j];
    }
    cross(relative, force, torque);
    for (int j = 0; j < 3; ++j) out[3 + j] += torque[j];
    out[6 + i] = p[0] * flong - p[6] * qvel[dofs[i]];
    out[10 + i] = vlong / std::max(std::abs(qvel[dofs[i]] * p[0]), .05);
    out[14 + i] = normal;
    out[18 + i] = flong;
  }
}

extern "C" void contact_forces(const double* xmat, const double* xpos, const double* xipos,
                               const double* subtree_com, const double* cvel, const double* qvel,
                               const int* bodies, const int* dofs, int chassis, const double* p,
                               double* out) {
  calculate_contact(xmat, xpos, xipos, subtree_com, cvel, qvel, bodies, dofs, chassis, p, nullptr,
                    out);
}
extern "C" void contact_forces_on_surfaces(const double* xmat, const double* xpos,
                                           const double* xipos, const double* subtree_com,
                                           const double* cvel, const double* qvel,
                                           const int* bodies, const int* dofs, int chassis,
                                           const double* p, const double* surfaces, double* out) {
  calculate_contact(xmat, xpos, xipos, subtree_com, cvel, qvel, bodies, dofs, chassis, p, surfaces,
                    out);
}
