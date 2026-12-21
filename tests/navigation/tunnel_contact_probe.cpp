#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>

#include "app.hpp"
#include "playback.hpp"
#include "probe_pose.hpp"

// Exercise public stepping and a reset with one real field mesh.
// stdout contains the independent trajectory and raw pair counts for comparison.
int main(int argc, char** argv) try {
  auto options = sentry::options(argc, argv);
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  auto* d = sim.data();
  const auto* m = sim.model();
  std::cout << std::setprecision(17);
  sentry::Playback playback(0);
  auto advance = [&]() {
    if (!playback.take_step()) return;
    sim.command_body(.1, 0, 0);
    sim.step();
    auto sample = sim.sample();
    std::cout << m->opt.timestep << ' ' << sample.time << ' ' << sample.request_vx << ' '
              << sample.request_vy;
    for (int i = 0; i < m->nq; ++i) std::cout << ' ' << d->qpos[i];
    for (int i = 0; i < m->nu; ++i) std::cout << ' ' << d->ctrl[i];
    std::cout << '\n';
  };
  // Wheel support control at the ramp approach.
  d->qpos[0] = 11.338;
  d->qpos[1] = 1.275;
  d->qpos[2] = .1753;
  sim.forward();
  for (int i = 0; i < 300; ++i) advance();
  playback.pause(true);
  for (int i = 0; i < 4; ++i) advance();
  playback.step();
  advance();
  advance();
  sim.reset();
  playback.pause(false);
  // Fixed test placements, never fed to the navigation stack.
  auto pose = [&](double y, double z) {
    std::array<double, 7> base{13.328, y, z, .710458, -.009317, .009213, .703618};
    std::copy(base.begin(), base.end(), d->qpos);
    mju_normalize4(d->qpos + 3);
    set_probe_pose(m, d, {.006445, .08927, .01749, .01749, .01749, -.004417});
    mju_zero(d->qvel, m->nv);
    sim.forward();
    advance();
    std::cout << d->ncon << '\n';
  };
  pose(13.4245, -.022);
  pose(13.4245, -.021);
  pose(13.4245, -.022);
  for (int i = 0; i < 3; ++i) pose(13.4245, -.0213 + i * .0001);
  pose(13.26, -.022);
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
