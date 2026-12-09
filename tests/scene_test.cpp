#include "model.hpp"
#include "session.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("scene_test ASSETS OUTPUT");
  const std::filesystem::path assets = argv[1], xml = argv[2];
  sentry::build_model(assets, assets / "cad", xml, false, {}, assets / "worlds/simple.xml");
  sentry::Config config;
  config.lidar_enabled = true;
  config.lidar_pattern = assets / "lidar/mid360.npy";
  sentry::Session sim(xml, config);
  sim.freeze_patrol(true);
  sim.command(0, -1);
  for (int i = 0; i < 6000; ++i) sim.step();
  auto sample = sim.sample();
  if (sample.y < -2.3 || sample.y > -1.8 || std::abs(sample.vy) > .1)
    throw std::runtime_error("Physical wall must stop the moving chassis");
  int wall_returns = 0;
  for (auto point : sim.lidar()->points())
    wall_returns += std::abs(point[1] + 2.45) < .005;
  if (wall_returns < 10) throw std::runtime_error("Blocking wall must also be a lidar surface");
  std::cout << "Wall stopped chassis at y=" << sample.y << ", vy=" << sample.vy
            << "; aligned lidar returns=" << wall_returns << '\n';
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
