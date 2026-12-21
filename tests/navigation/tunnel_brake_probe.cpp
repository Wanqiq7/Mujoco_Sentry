// A test-only transport for bounded fault injections in a real RMUC Session.
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include "app.hpp"

int main(int argc, char** argv) try {
  auto options = sentry::options(argc, argv);
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  std::cout << std::setprecision(15);
  std::string op;
  double vx, vy, wz;
  while (std::cin >> op >> vx >> vy >> wz) {
    double max_x = sim.data()->qpos[0];
    if (op == "reset") {
      sim.reset();
      sim.freeze_patrol(true);
      sim.command_body(0., 0., 0.);
      for (int i = 0; i < 1000; ++i) sim.step();
      sim.data()->qvel[0] = vx;  // Inject a known approach velocity.
      sim.forward();
      max_x = sim.data()->qpos[0];
    } else if (op == "command" || op == "silence") {
      if (op == "command") sim.command_body(vx, vy, wz);
      for (int i = 0; i < 20; ++i) {
        sim.step();
        max_x = std::max(max_x, sim.data()->qpos[0]);
      }
    } else if (op != "pause") {
      return 2;
    }
    const auto s = sim.sample();
    const auto* q = sim.data()->qpos + 3;
    const auto yaw = std::atan2(2 * (q[0]*q[3] + q[1]*q[2]), 1 - 2 * (q[2]*q[2] + q[3]*q[3]));
    std::cout << s.time << ' ' << s.x << ' ' << s.y << ' ' << yaw << ' ' << s.vx << ' '
              << s.vy << ' ' << s.cmd_vx << ' ' << s.cmd_vy << ' ' << max_x << std::endl;
  }
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
