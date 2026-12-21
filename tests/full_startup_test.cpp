#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

#include "app.hpp"

int main(int argc, char** argv) try {
  auto options = sentry::options(argc, argv);
  sentry::prepare_model(options);
  // Audit the external UART inputs while retaining the real firmware loop.
  options.config.firmware_program =
      std::filesystem::canonical("/proc/self/exe").parent_path() / "sentry-full-input-probe";
  sentry::Session sim(options.xml, options.config);
  bool passed = true;
  // Exercise both standalone startup and the normal-posture messages sent by
  // the ROS adapter. Reset must preserve the same virtual device calibration.
  for (int round = 0; round < 3; ++round) {
    if (round) sim.reset();
    const auto initial = sim.sample();
    double yaw_excursion = 0, displacement = 0, world_travel = 0;
    double previous_yaw = initial.big_yaw;
    double small_min = std::numeric_limits<double>::infinity(), small_max = -small_min;
    double pitch_min = small_min, pitch_max = small_max;
    for (int tick = 0; tick < 5000; ++tick) {
      if (round && tick % 20 == 0) {
        sim.command_body(0, 0, 0);
        sim.posture(sentry::kCadNormalYaw, 0, -1.6, 1.6);
      }
      sim.step_with_sensors();
      const auto s = sim.sample();
      yaw_excursion = std::max(yaw_excursion, std::abs(s.big_yaw_joint - initial.big_yaw_joint));
      displacement = std::max(displacement, std::hypot(s.x - initial.x, s.y - initial.y));
      if (tick >= 2000) {
        world_travel += std::remainder(s.big_yaw - previous_yaw, 2 * std::numbers::pi);
        small_min = std::min(small_min, s.relative_yaw);
        small_max = std::max(small_max, s.relative_yaw);
        pitch_min = std::min(pitch_min, s.pitch);
        pitch_max = std::max(pitch_max, s.pitch);
      }
      previous_yaw = s.big_yaw;
    }
    const auto s = sim.sample();
    const double world_rate = world_travel / 3 * 180 / std::numbers::pi;
    std::cout << "startup round=" << round << " yaw_excursion=" << yaw_excursion
              << " world_rate_deg_s=" << world_rate
              << " small_range=[" << small_min << ',' << small_max << ']'
              << " pitch_range=[" << pitch_min << ',' << pitch_max << ']'
              << " displacement=" << displacement << " small_yaw=" << s.relative_yaw
              << " fold=" << s.fold_joint << " pitch=" << s.pitch << '\n';
    passed &= s.firmware_tasks >= 10 && world_rate > 85 && world_rate < 95 &&
              small_min < -.45 && small_max > .45 &&
              // Sweep continuously inside the +/-40 degree mechanical range;
              // excursion alone also passed when the small yaw hit its stops.
              small_min > -40 * std::numbers::pi / 180 &&
              small_max < 40 * std::numbers::pi / 180 &&
              pitch_min < -.25 && pitch_max > .25 &&
              pitch_min > -25 * std::numbers::pi / 180 &&
              pitch_max < 25 * std::numbers::pi / 180 &&
              displacement < .05 && s.fold_joint < -1.4;
  }
  for (bool folded : {true, false}) {
    for (int tick = 0; tick < 4000; ++tick) {
      if (tick % 20 == 0) {
        sim.command_body(0, 0, 0);
        sim.posture(folded ? 0 : sentry::kCadNormalYaw, 0,
                    folded ? 0 : -1.6, folded ? 0 : 1.6);
      }
      sim.step_with_sensors();
    }
    const auto s = sim.sample();
    std::cout << "posture folded=" << folded << " fold=" << s.fold_joint << '\n';
    passed &= folded ? s.fold_joint > -.15 : s.fold_joint < -1.4;
  }
  if (!passed) throw std::runtime_error("Default patrol, reset or formal fold request failed");
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
