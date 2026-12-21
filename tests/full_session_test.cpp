#include <cmath>
#include <iostream>
#include <stdexcept>

#include "app.hpp"
int main(int argc, char** argv) try {
  auto o = sentry::options(argc, argv);
  sentry::prepare_model(o);
  sentry::Session sim(o.xml, o.config);
  double first_x = 0, first_y = 0, max_torque = 0, travel = 0;
  for (int i = 0; i < 2600; ++i) {
    if (i == 1500) {
      first_x = sim.sample().x;
      first_y = sim.sample().y;
    }
    if (i < 2000 && i % 20 == 0) sim.command_body(i < 1500 ? 0 : .3, 0, 0);
    sim.step_with_sensors();
    if (i >= 1500 && i < 2000)
      for (int k = 0; k < 4; ++k)
        max_torque = std::max(max_torque, std::abs(sim.sample().torque[k]));
    if (i == 1999) travel = std::hypot(sim.sample().x - first_x, sim.sample().y - first_y);
  }
  auto s = sim.sample();
  if (s.firmware_tasks < 10) throw std::runtime_error("Complete application not running");
  if (max_torque < .01 || travel < .005)
    throw std::runtime_error("Navigation UART failed to drive physical wheels");
  auto* model = sim.model();
  auto* data = sim.data();
  sim.reset();
  if (sim.model() != model || sim.data() != data || sim.sample().time != 0)
    throw std::runtime_error("Reset changed physical handles or failed to reset time");
  sim.step_with_sensors();
  if (std::abs(sim.sample().time - .001) > 1e-12)
    throw std::runtime_error("Bad single step after reset");
  std::cout << "Full session tasks=" << s.firmware_tasks << " wheel_torque=" << max_torque
            << " navigation_travel=" << travel << " reset passed\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
