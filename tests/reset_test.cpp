#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "session.hpp"
int main(int argc, char** argv) try {
  if (argc < 2) throw std::runtime_error("model required");
  sentry::Config c;
  c.variable_rotor = true;
  c.power_clipping = argc > 2;
  sentry::Session sim(argv[1], c);
  std::vector<sentry::Sample> first;
  for (int i = 0; i < 2000; ++i) {
    sim.step();
    if (i % 100 == 0) first.push_back(sim.sample());
  }
  sim.command(1, 1);
  for (int i = 0; i < 100; ++i) sim.step();
  sim.reset();
  for (int i = 0, j = 0; i < 2000; ++i) {
    sim.step();
    if (i % 100 == 0) {
      auto s = sim.sample();
      auto r = first[j++];
      if (std::abs(s.x - r.x) > 1e-9 || std::abs(s.pitch - r.pitch) > 1e-9 ||
          std::abs(s.wz - r.wz) > 1e-9) {
        std::cerr << i << " dx=" << s.x - r.x << " pitch=" << s.pitch - r.pitch
                  << " wz=" << s.wz - r.wz << '\n';
        throw std::runtime_error("Reset did not reproduce initial run");
      }
    }
  }
  std::cout << "Reset reproduces initial trajectory\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
