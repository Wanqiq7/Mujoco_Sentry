#pragma once

#include <cmath>

namespace sentry {
// Control, feedback and physics share one fixed simulation period.
inline constexpr double kSimulationPeriodSeconds = .001;
inline long long simulation_steps(double seconds) {
  return std::llround(seconds / kSimulationPeriodSeconds);
}
}  // namespace sentry
