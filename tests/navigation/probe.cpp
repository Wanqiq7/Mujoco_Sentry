#include <algorithm>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "CMD.hpp"
#include "HostData.hpp"
#include "app.hpp"
#include "ros2_libxr/velocity_command.hpp"
#include "runtime.hpp"

namespace {
// FeedRC publishes before FeedAI. Drain all publications, not just the first.
struct Subscriber {
  LibXR::SPSCQueue<CMD::ChassisControl> queue{16};
  LibXR::Topic::QueuedSubscriber subscription{"control_state", queue};
};
using namespace Pldx::HostDataLinkDetail;

// Print only a publication from this tick. Never reuse a missing observation.
void sample(Subscriber& sub, int tick) {
  if (sub.queue.Size() == 0 || sub.queue.EmptySize() == 0)
    throw std::runtime_error("Missing CMD publication at " + std::to_string(tick));
  CMD::ChassisControl c{};
  while (sub.queue.Size()) sub.queue.Pop(c);
  std::cout << "CMD " << tick << ' ' << int(c.source) << ' ' << int(c.remote_motion) << ' '
            << int(c.navigation_motion) << ' ' << c.rc_online << ' ' << c.command.vx << ' '
            << c.command.vy << ' ' << c.command.wz << '\n';
}

void reference(int argc, char** argv) {
  if (argc != 6) throw std::runtime_error("Missing installed bridge timing inputs");
  const double command_timeout = std::stod(argv[2]), odom_timeout = std::stod(argv[3]);
  const double latency = std::stod(argv[4]), offset = std::stod(argv[5]);
  sentry::Runtime runtime;
  CMD cmd(CMD::Mode::CMD_AUTO_CTRL);
  Subscriber sub;
  CMD::Data rc{};
  rc.chassis_online = rc.gimbal_online = rc.remote.enabled = true;
  rc.remote.mode = rc.remote.gimbal_mode = CMD::Mode::CMD_AUTO_CTRL;
  rc.remote.motion = CMD::ChassisMotion::ROTOR;
  ChassisCommandTracker tracker;
  Pldx::HostDataLink::ChassisTarget target{};
  int delivered, age, received, odom, odom_received, invalid;
  double yaw, rate;
  ros2_libxr::ChassisSetpoint world;
  int last = -1;
  int tick = 0;
  while (std::cin >> delivered >> world.vx >> world.vy >> world.wz >> yaw >> rate >> age >>
         received >> odom >> odom_received >> invalid) {
    // Anchor each boundary at zero: e.g. 150 ms must not become 1.150 - 1.000.
    const int now = std::max({0, age, received, odom, odom_received});
    if (invalid) world.vx = std::numeric_limits<float>::quiet_NaN();
    bool valid = false;
    const auto v = ros2_libxr::WorldToBody(
        {world, (now - age) / 1000., (now - received) / 1000.},
        {yaw, rate, (now - odom) / 1000., (now - odom_received) / 1000.}, now / 1000., now / 1000.,
        command_timeout, odom_timeout, latency, offset, &valid);
    const LibXR::MillisecondTimestamp time(tick + 1000);
    runtime.set_time((tick + 3) * 1000);
    if (delivered) {
      target.vx_mps = v.vx;
      target.vy_mps = v.vy;
      target.wz_rad_s = v.wz;
      target.valid = valid;
      tracker.Observe(target, time);
      last = tick;
    }
    const bool fresh = tracker.CommandFresh(time);
    std::cout << "REF " << valid << ' ' << last << ' ' << fresh << ' ' << v.vx << ' ' << v.vy << ' '
              << v.wz << '\n';
    cmd.FeedRC(rc);
    cmd.SetCtrlMode(CMD::Mode::CMD_AUTO_CTRL);
    cmd.FeedAI(MakeAIChassis(target, fresh));
    sample(sub, tick++);
  }
}

void simulation(int argc, char** argv, bool pad) {
  auto options = sentry::options(argc, argv);
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  Subscriber sub;
  int tick = 0, delivered, reset;
  double x, y, w;
  while (std::cin >> delivered >> x >> y >> w >> reset) {
    if (reset) sim.reset();
    if (pad && (tick == 0 || reset)) {
      sentry::RemoteInput rc{};
      rc.motion = sentry::RemoteInput::Motion::Rotor;
      rc.autonomy = true;
      sim.remote_input(rc);
    }
    if (delivered) sim.command_body(x, y, w);
    sim.step();
    sample(sub, tick++);
  }
}
}  // namespace

int main(int argc, char** argv) try {
  std::cout << std::setprecision(10);
  if (argc < 2) throw std::runtime_error("Missing probe mode");
  const std::string mode = argv[1];
  if (mode == "reference")
    reference(argc, argv);
  else if (mode == "session" || mode == "pad")
    simulation(argc - 1, argv + 1, mode == "pad");
  else
    throw std::runtime_error("Unknown probe mode");
  if (!std::cin.eof()) throw std::runtime_error("Bad probe input");
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 2;
}
