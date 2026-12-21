#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>
#include <stdexcept>

#include "app.hpp"
#include "omni_contact.hpp"

namespace {
void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

void place_on_approach(sentry::Session& sim, int direction, double yaw) {
  auto* d = sim.data();
  // The approach rises 1.5 degrees along signed world Y.
  constexpr double slope = 1.5 * M_PI / 180;
  double angles[] = {yaw, -std::sin(yaw) * direction * slope,
                     std::cos(yaw) * direction * slope};
  d->qpos[0] = direction > 0 ? 11.338 : 17.822;
  d->qpos[1] = direction > 0 ? 1.275 : 13.614;
  d->qpos[2] = .1753;
  mju_euler2Quat(d->qpos + 3, angles, "ZYX");
  sim.forward();
}

// Start below the 12 degree ramp with an oblique heading. Use the same
// world velocity on both sides after a half turn, with no steering correction.
void cross_ramp(sentry::Session& sim, int direction) {
  sim.reset();
  sim.freeze_patrol(true);
  auto* d = sim.data();
  place_on_approach(sim, direction, direction > 0 ? M_PI / 4 : -3 * M_PI / 4);
  const double crest = direction > 0 ? 2.586 : 12.303;
  const int chassis = mj_name2id(sim.model(), mjOBJ_BODY, "chassis_turntable");
  require(chassis >= 0, "Missing chassis body");
  const auto* rotation = d->xmat + 9 * chassis;
  bool unloaded = false;
  for (int i = 0; i < 2200; ++i) {
    const double heading = std::atan2(rotation[3], rotation[0]);
    const double c = std::cos(heading), s = std::sin(heading);
    sim.command_body(direction * (c + 1.4 * s), direction * (1.4 * c - s), 0);
    sim.step_with_sensors();
    const auto sample = sim.sample();
    require(d->qpos[2] > .15, "Lost terrain contact after reset");
    if (std::abs(sample.y - crest) < .55)
      unloaded |= *std::min_element(sample.normal.begin(), sample.normal.end()) < 1;
  }
  const double beyond = (sim.sample().y - crest) * direction;
  std::cout << "Ramp direction=" << direction << ", beyond crest=" << beyond << " m\n";
  require(unloaded, "No wheel unloaded during slope transition");
  require(beyond > .25 && d->qpos[2] > .30, "Did not reach the upper surface");
}
}  // namespace

int main(int argc, char** argv) try {
  auto options = sentry::options(argc, argv);
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  auto* m = sim.model();
  auto* d = sim.data();
  sim.freeze_patrol(true);
  // On the planar approach, there is no edge to cause repeated loss of support.
  // Measure forces at 1 kHz, not just a time-averaged trajectory.
  place_on_approach(sim, 1, 1.35);
  sim.command_body(0, 0, 0);
  for (int i = 0; i < 500; ++i) sim.step_with_sensors();
  const double weight = sim.sample().mass * 9.81;
  const auto rest = sim.sample();
  const double support = std::accumulate(rest.normal.begin(), rest.normal.end(), 0.);
  require(std::abs(support - weight) < .02 * weight, "Unbalanced resting load");
  require(*std::min_element(rest.normal.begin(), rest.normal.end()) > .1 * weight,
          "Wheel unsupported at rest");
  const int wheel = mj_name2id(m, mjOBJ_GEOM, "RF_Wheel_contact");
  require(wheel >= 0, "Missing RF wheel geom");
  double compression = 0;
  for (int j = 0; j < d->ncon; ++j) {
    const auto& contact = d->contact[j];
    if (contact.geom[0] == wheel || contact.geom[1] == wheel)
      compression = std::max(compression, -contact.dist);
  }
  std::cout << "Resting RF compression=" << compression * 1000 << " mm\n";
  require(compression > 0 && compression < .004, "Excessive or missing static compliance");
  double max_moment = 0;
  sim.command(1.2, 1.35);
  int unloaded = 0;
  double squared_error = 0;
  constexpr int steps = 450;
  for (int i = 0; i < steps; ++i) {
    sim.step_with_sensors();
    const auto s = sim.sample();
    for (int j = 0; j < d->ncon; ++j) {
      const auto& contact = d->contact[j];
      if (contact.dim != 6 || contact.efc_address < 0) continue;
      double f[6]{};
      mj_contactForce(m, d, j, f);
      const double limit = options.config.rolling_resistance * sentry::kWheelRadius * f[0];
      require(std::abs(f[5]) <= limit + 1e-7, "Rolling moment exceeds load-dependent bound");
      max_moment = std::max(max_moment, std::abs(f[5]));
    }
    require(s.y < 1.75, "Left the planar approach");
    if (*std::min_element(s.normal.begin(), s.normal.end()) < 1) ++unloaded;
    const double load = std::accumulate(s.normal.begin(), s.normal.end(), 0.);
    squared_error += std::pow(load - weight, 2);
  }
  const double rms = std::sqrt(squared_error / steps);
  std::cout << "Approach dy=" << sim.sample().y - rest.y << " m, unloaded=" << unloaded
            << "/" << steps << ", support RMS error=" << rms << " N\n";
  require(sim.sample().y - rest.y > .15, "No movement on approach");
  require(unloaded < steps / 10 && rms < .1 * weight, "Wheel contact chatter on smooth ground");

  require(max_moment > 1e-5, "Missing rolling resistance under load");
  // A spinning wheel in free flight should retain its bearing losses but
  // experience neither a road load nor an additional applied viscous torque.
  d->qpos[2] += .5;
  const int joint = mj_name2id(m, mjOBJ_JOINT, "360_joint1");
  const int dof = m->jnt_dofadr[joint];
  d->qvel[dof] = 20;
  sim.forward();
  sim.step_with_sensors();
  require(sim.sample().normal[0] == 0 && d->qfrc_applied[dof] == 0,
          "Rolling resistance acted on an airborne wheel");
  cross_ramp(sim, 1);
  cross_ramp(sim, -1);
  return 0;
} catch (const std::exception& e) {
  std::cerr << "wheel-contact: " << e.what() << '\n';
  return 1;
}
