#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "session.hpp"
int main(int argc, char** argv) try {
  if (argc < 3) throw std::runtime_error("model/scenario required");
  std::string scenario = argv[2];
  sentry::Config cfg;
  cfg.spin = scenario == "translation" ? 0 : -6;
  cfg.variable_rotor = scenario == "variable";
  if (scenario != "translation") cfg.main_deg = 13;
  sentry::Session sim(argv[1], cfg);
  if (scenario != "translation")
    sim.place_on_slope(13);
  else
    sim.command(.5, 0);
  double st = 0, sx = 0, stt = 0, stx = 0;
  int n = 0;
  for (int i = 0; i < 10000; ++i) {
    sim.step();
    auto s = sim.sample();
    if (!std::isfinite(s.x) || std::abs(s.roll) > .6) throw std::runtime_error("Unstable chassis");
    if (i > 1000) {
      ++n;
      st += s.time;
      sx += s.x;
      stt += s.time * s.time;
      stx += s.time * s.x;
    }
    if (i % 1000 == 0)
      std::cout << s.time << " x=" << s.x << " y=" << s.y << " vx=" << s.vx << " wz=" << s.wz
                << " tau=" << s.torque[0] << ',' << s.torque[1] << ',' << s.torque[2] << ','
                << s.torque[3] << '\n';
    for (int j = 0; j < 4; ++j)
      if (std::abs(s.torque[j]) > 4.931) throw std::runtime_error("Wheel torque limit violated");
  }
  auto s = sim.sample();
  double drift = (n * stx - st * sx) / (n * stt - st * st);
  std::cout << scenario << " net=" << s.x - 5 << " drift=" << drift << '\n';
  if (scenario == "translation") {
    if (s.x < 3 || s.x > 5.5 || std::abs(s.y) > .2)
      throw std::runtime_error("World translation mapping failed");
  } else if (std::abs(s.x - 5) > .04 || std::abs(drift) > .004)
    throw std::runtime_error("Slope drift acceptance failed");
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
