#include "session.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

#include "model.hpp"
int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("assets/output required");
  const std::filesystem::path assets = argv[1], output = argv[2];
  sentry::build_model(assets, assets / "cad", output);
  sentry::Terrain slope;
  slope.main_deg = 13;
  sentry::build_model(assets, assets / "cad", output.parent_path() / "slope-test.xml", false,
                      slope);
  sentry::Session sim(output);
  double low = 0, high = 0, error = 0;
  for (int i = 0; i < 3000; ++i) {
    sim.step();
    auto s = sim.sample();
    if (!std::isfinite(s.pitch) || std::abs(s.pitch) > 1) {
      std::cerr << "unstable t=" << s.time << " pitch=" << s.pitch << " xy=" << s.x << "," << s.y
                << " tilt=" << s.tilt << " tau=";
      for (auto t : s.torque) std::cerr << t << ",";
      std::cerr << "\n";
      throw std::runtime_error("Unstable real Gimbal physics loop");
    }
    if (i > 1000) {
      low = std::min(low, s.pitch);
      high = std::max(high, s.pitch);
      error += std::abs(s.pitch - s.pitch_ref);
    }
  }
  std::cout << "pitch range=" << low << "," << high << " mean error=" << error / 1999
            << " time=" << sim.sample().time << '\n';
  if (low > -.30 || high < .30 || error / 1999 > .04)
    throw std::runtime_error("CAD Gimbal failed patrol tracking");
  if (std::abs(sim.sample().time - 3) > .0000001)
    throw std::runtime_error("Noninteger simulation clock");
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
