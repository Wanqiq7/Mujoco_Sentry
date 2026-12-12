#pragma once

#include <GLFW/glfw3.h>

#include "playback.hpp"

namespace sentry {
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
      playback.set_rate(rate ? std::max(.125, rate / 2) : 8.);
      break;
    case GLFW_KEY_PERIOD:
      playback.set_rate(std::min(8., rate * 2));
      break;
    case GLFW_KEY_U:
      playback.set_rate(rate ? 0. : 1.);
      break;
  }
}
}  // namespace sentry
