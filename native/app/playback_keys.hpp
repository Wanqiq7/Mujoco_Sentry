#pragma once

#include <GLFW/glfw3.h>

#include <cstdio>
#include <string>

#include "playback.hpp"

namespace sentry {
inline std::string playback_status(const Playback& playback, double time) {
  char status[96];
  std::snprintf(status, sizeof(status), "t=%.3f steps=%lld %s rate=%.3g", time,
                simulation_steps(time), playback.paused() ? "Paused" : "Running", playback.rate());
  return status;
}

inline void playback_key(Playback& playback, int key) {
  const double rate = playback.rate();
  switch (key) {
    case GLFW_KEY_SPACE:
    case GLFW_KEY_P:
      playback.pause(!playback.paused());
      break;
    case GLFW_KEY_N:
      playback.step();
      break;
    case GLFW_KEY_COMMA:
      playback.set_rate(playback.unlimited() ? 8. : std::max(.125, rate / 2));
      break;
    case GLFW_KEY_PERIOD:
      playback.set_rate(std::min(8., rate * 2));
      break;
    case GLFW_KEY_U:
      playback.set_rate(playback.unlimited() ? 1. : 0.);
      break;
  }
}
}  // namespace sentry
