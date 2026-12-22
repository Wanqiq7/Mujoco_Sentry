#include <stdexcept>

#include "patrol_start.hpp"

int main() {
  constexpr auto normal = "status=NORMAL;pose_trusted=true;tf_frozen=false;reset_pending=false";
  sentry::PatrolStart gate;
  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1;
  auto sample = [&](int tick, bool ready) {
    const double time = tick / 10.;
    gate.fix(time);
    if (gate.odometry(time, pose) != ready)
      throw std::runtime_error("Unexpected patrol readiness at tick " + std::to_string(tick));
  };
  for (int i = 0; i < 12; ++i) sample(i, false);
  gate.state(normal);
  for (int i = 12; i < 20; ++i) sample(i, false);
  gate.state("status=NORMAL;pose_trusted=true;tf_frozen=false;reset_pending=true");
  for (int i = 20; i < 24; ++i) sample(i, false);
  gate.state(normal);
  for (int i = 24; i < 32; ++i) sample(i, false);
  pose.position.y = 0.025;
  for (int i = 32; i < 40; ++i) sample(i, false);
  pose.orientation.z = std::sin(0.01);
  pose.orientation.w = std::cos(0.01);
  for (int i = 40; i < 50; ++i) sample(i, false);
  sample(50, true);
  // A gap in just the localized pose stream also invalidates readiness.
  for (int i = 51; i <= 55; ++i) gate.odometry(i / 10., pose);
  sample(56, false);
  gate.state("status=SUSPECT;pose_trusted=false;tf_frozen=true;reset_pending=false");
  for (int i = 57; i < 70; ++i) sample(i, false);
}
