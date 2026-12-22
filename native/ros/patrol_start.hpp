#pragma once

#include <cmath>
#include <geometry_msgs/msg/pose.hpp>
#include <optional>
#include <string_view>

namespace sentry {
// Only used during startup. All times are simulation seconds.
class PatrolStart {
 public:
  void state(std::string_view message) {
    bool normal = false, trusted = false, live = false, idle = false;
    while (!message.empty()) {
      const auto end = message.find(';');
      const auto field = message.substr(0, end);
      if (field.starts_with("reason=")) break;
      normal |= field == "status=NORMAL";
      trusted |= field == "pose_trusted=true";
      live |= field == "tf_frozen=false";
      idle |= field == "reset_pending=false";
      if (end == message.npos) break;
      message.remove_prefix(end + 1);
    }
    trusted_ = normal && trusted && live && idle;
    if (!trusted_) last_fix_.reset();
  }

  void fix(double time) {
    if (!trusted_) return;
    if (!continuous(last_fix_, time)) first_fix_ = time;
    last_fix_ = time;
  }

  bool odometry(double time, const geometry_msgs::msg::Pose& pose) {
    if (!continuous(last_odom_, time) || !stationary(pose)) {
      anchor_ = pose;
      first_odom_ = time;
    }
    last_odom_ = time;
    return time - first_odom_ >= 1 && last_fix_ && *last_fix_ - first_fix_ >= 1 &&
           std::abs(time - *last_fix_) <= kMaxGap;
  }

 private:
  static constexpr double kMaxGap = 0.2;
  static bool continuous(std::optional<double> last, double time) {
    return last && time >= *last && time - *last <= kMaxGap;
  }
  bool stationary(const geometry_msgs::msg::Pose& pose) const {
    const auto& a = anchor_.position;
    const auto& b = pose.position;
    const auto& q = anchor_.orientation;
    const auto& r = pose.orientation;
    const double dot = q.x * r.x + q.y * r.y + q.z * r.z + q.w * r.w;
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) <= 0.02 &&
           std::abs(dot) >= std::cos(0.5 * M_PI / 360.);
  }
  bool trusted_ = false;
  geometry_msgs::msg::Pose anchor_;
  double first_odom_ = 0, first_fix_ = 0;
  std::optional<double> last_odom_, last_fix_;
};
}  // namespace sentry
