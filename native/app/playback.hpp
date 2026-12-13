#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "../simulation/simulation_time.hpp"

namespace sentry {
// Wall time schedules fixed steps; it never advances the simulation clock directly.
class Playback {
 public:
  explicit Playback(double rate) : rate_(rate) { reset_pacing(); }

  bool paused() const { return paused_; }
  bool unlimited() const { return rate_ == 0; }
  double rate() const { return rate_; }
  void reset_pacing() {
    pending_ = 0;
    rebase();
  }
  void pause(bool paused) {
    if (paused_ == paused) return;
    paused_ = paused;
    reset_pacing();
  }
  void step() {
    if (paused_) ++pending_;
  }
  void set_rate(double rate) {
    if (rate == rate_ || !std::isfinite(rate) || rate < 0) return;
    rate_ = rate;
    rebase();
  }

  bool take_step() {
    if (paused_) {
      if (!pending_) return false;
      --pending_;
      return true;
    }
    if (unlimited()) return true;
    const Time now = Clock::now();
    if (now < next_) return false;
    // Limit catch-up after a slow render or a stalled host.
    next_ = std::max(next_, now - Seconds(.1)) + interval_;
    return true;
  }

  // Keep servicing ROS and window events even when very slow or paused.
  void idle() const {
    const Seconds delay(.002);
    std::this_thread::sleep_for(paused_ ? delay : std::min(delay, next_ - Time(Clock::now())));
  }

 private:
  using Clock = std::chrono::steady_clock;
  using Seconds = std::chrono::duration<double>;
  using Time = std::chrono::time_point<Clock, Seconds>;
  void rebase() {
    interval_ = Seconds(unlimited() ? 0 : kSimulationPeriodSeconds / rate_);
    next_ = Clock::now() + interval_;
  }
  double rate_;
  bool paused_ = false;
  unsigned pending_ = 0;
  Seconds interval_;
  Time next_;
};
}  // namespace sentry
