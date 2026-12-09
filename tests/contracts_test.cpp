#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "session.hpp"
int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("model and scenario required");
  std::string scenario = argv[2];
  sentry::Config cfg;
  cfg.pitch_amp = .8;
  if (scenario == "slope_toggle") cfg.main_deg = 13;
  cfg.kinematic = scenario == "limits";
  cfg.variable_rotor = scenario == "rotor";
  sentry::Session sim(argv[1], cfg);
  if (scenario == "slew") {
    sim.command(1, 1);
    sim.step();
    auto s = sim.sample();
    if (std::abs(std::hypot(s.cmd_vx, s.cmd_vy) - .006) > 1e-9)
      throw std::runtime_error("Diagonal command acceleration exceeds vector limit");
    for (int i = 0; i < 100; ++i) sim.step();
    auto before = sim.sample();
    sim.command(-1, -1);
    sim.step();
    s = sim.sample();
    if (std::abs(std::hypot(s.cmd_vx - before.cmd_vx, s.cmd_vy - before.cmd_vy) - .008) > 1e-9)
      throw std::runtime_error("Reversal must use deceleration limit");
  } else if (scenario == "limits") {
    sim.pitch_limit(true);
    for (int i = 0; i < 3000; ++i) {
      sim.step();
      auto s = sim.sample();
      if (s.pitch_ref < cfg.pitch_min - 1e-5 || s.pitch_ref > cfg.pitch_max + 1e-5)
        throw std::runtime_error("Runtime pitch limit did not constrain reference");
    }
    sim.pitch_limit(false);
    bool beyond = false;
    for (int i = 0; i < 2000; ++i) {
      sim.step();
      auto s = sim.sample();
      beyond |= s.pitch_ref > cfg.pitch_max + .05;
    }
    if (!beyond) throw std::runtime_error("Pitch limit did not release");
  } else if (scenario == "axes") {
    sim.command(0, .5);
    for (int i = 0; i < 3000; ++i) sim.step();
    auto s = sim.sample();
    if (s.y < 1 || std::abs(s.x) > .1) throw std::runtime_error("World +Y mapping wrong");
    sim.command(0, 0);
    for (int i = 0; i < 1000; ++i) sim.step();
    if (std::hypot(sim.sample().vx, sim.sample().vy) > .1)
      throw std::runtime_error("Release braking failed");
  } else if (scenario == "rotor") {
    double prior = 0;
    bool transitioning = false;
    for (int i = 0; i < 5000; ++i) {
      sim.step();
      auto s = sim.sample();
      if (s.cmd_wz > 1e-4 || s.cmd_wz < -11.001)
        throw std::runtime_error("Rotor direction/range wrong");
      if (std::abs(s.cmd_wz - prior) > .012) throw std::runtime_error("Rotor acceleration wrong");
      transitioning |= s.rotor_transition;
      prior = s.cmd_wz;
    }
    if (!transitioning) throw std::runtime_error("Rotor transition missing");
  } else if (scenario == "slope_toggle") {
    sim.place_on_slope(13);
    for (int i = 0; i < 200; ++i) sim.step();
    auto s = sim.sample();
    if (s.comp_forward < 30 || std::abs(s.comp_forward + s.gravity_forward) > .02)
      throw std::runtime_error("Slope compensation magnitude/sign wrong");
    sim.slope_compensation(false);
    sim.step();
    s = sim.sample();
    if (s.comp_forward != 0 || s.comp_left != 0 || s.slope_gain != 0)
      throw std::runtime_error("Slope disable not reflected");
  } else
    throw std::runtime_error("Unknown scenario");
  std::cout << scenario << " contract passed\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
