#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <thread>

#include "app.hpp"
#include "../app/playback.hpp"
#include "model.hpp"
#include "sdl_gamepad.hpp"
#include "ros_sensors.hpp"
#include "ros_view.hpp"

namespace {
builtin_interfaces::msg::Time stamp(double time) {
  return rclcpp::Time(static_cast<int64_t>(std::llround(time * 1e9)));
}
int64_t nanoseconds(const builtin_interfaces::msg::Time& time) {
  return static_cast<int64_t>(time.sec) * 1'000'000'000 + time.nanosec;
}
}  // namespace

int main(int argc, char** argv) try {
  rclcpp::init(argc, argv);
  auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char*> pointers;
  for (auto& argument : arguments) pointers.push_back(argument.data());
  auto options = sentry::options(static_cast<int>(pointers.size()), pointers.data());
  if (options.desktop_gamepad && (options.headless || options.config.kinematic))
    throw std::runtime_error("Gamepad input requires the ROS window in dynamics mode");
  options.config.lidar_segments = 10;
  auto node = std::make_shared<rclcpp::Node>("sentry_mujoco");
  bool reset = false;
  sentry::Playback playback(options.rate.value_or(1.));
  auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  auto truth = node->create_publisher<nav_msgs::msg::Odometry>("/sim/ground_truth/odom", 100);
  auto contact_count = node->create_publisher<std_msgs::msg::UInt32>("/sim/contact_count", 100);
  if (options.xml.empty()) options.xml = std::filesystem::current_path() / "sentry.xml";
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  using SteadyClock = std::chrono::steady_clock;
  bool autonomy = false;
  std::optional<sentry::FirmwareGamepad> pad;
  if (options.desktop_gamepad) pad.emplace();
  int64_t authority_since = 0;
  double simulation_time = 0.;
  auto last_authority = SteadyClock::time_point::min();
  auto last_command = SteadyClock::time_point::min();
  auto last_status = SteadyClock::time_point::min();
  std::string navigation_status = "WAITING FOR NAVIGATION SERVER";
  const auto posture_authorized = [&] {
    return navigation_status == "NAVIGATING" || navigation_status == "WAITING FOR POSTURE" ||
           navigation_status == "WAITING FOR NAVIGATION FEEDBACK";
  };
  const auto remote_output = node->create_publisher<std_msgs::msg::Bool>(
      "/sim/gamepad/connected", rclcpp::QoS(1).transient_local());
  const auto authority_output = node->create_publisher<std_msgs::msg::Bool>("/sim/gamepad/autonomy", 1);
  const auto status_input = node->create_subscription<std_msgs::msg::String>(
      "/sim/gamepad/navigation_status", 1,
      [&](const std_msgs::msg::String& message) {
        navigation_status = message.data;
        last_status = SteadyClock::now();
        if (options.desktop_gamepad && autonomy && !posture_authorized()) sim.clear_posture();
      });
  auto pause_input = node->create_subscription<std_msgs::msg::Bool>(
      "/sim/pause", 10, [&](const std_msgs::msg::Bool& message) {
        playback.pause(message.data);
      });
  auto step_input = node->create_subscription<std_msgs::msg::Empty>(
      "/sim/step", 10, [&](const std_msgs::msg::Empty&) { playback.step(); });
  auto rate_input = node->create_subscription<std_msgs::msg::Float64>(
      "/sim/rate", 10, [&](const std_msgs::msg::Float64& message) {
        playback.set_rate(message.data);
      });
  auto reset_input = node->create_subscription<std_msgs::msg::Empty>(
      "/sim/reset", 10, [&](const std_msgs::msg::Empty&) { reset = true; });
  sim.freeze_patrol(true);
  sentry::RosSensors sensors(*node, sim, options.model_dir / "360_asm.urdf");
  auto posture_input = node->create_subscription<sensor_msgs::msg::JointState>(
      options.desktop_gamepad ? "/sim/gamepad/joint_targets" : "/sim/gimbal/joint_targets",
      10, [&](const sensor_msgs::msg::JointState& message) {
        if (options.desktop_gamepad &&
            (!autonomy || !posture_authorized() || playback.paused() ||
             last_status == SteadyClock::time_point::min() ||
             SteadyClock::now() - last_status >= std::chrono::milliseconds(350))) return;
        if (options.desktop_gamepad) {
          const auto target_time = nanoseconds(message.header.stamp);
          const auto now = nanoseconds(stamp(simulation_time));
          if (target_time <= authority_since || target_time > now || now - target_time >= 250'000'000)
            return;
        }
        if (message.name != std::vector<std::string>{"360_ref_ref1_frame", "yaw_joint1",
                                                     "yaw_joint2", "yaw_joint5"} ||
            message.position.size() != 4)
          return;
        if (!std::all_of(message.position.begin(), message.position.end(),
                         [](double a) { return std::isfinite(a); }))
          return;
        const auto& p = message.position;
        if (p[2] < -1.6 || p[2] > 0 || p[3] < 0 || p[3] > 1.6 || std::abs(p[1]) > .73303829) return;
        sim.posture(p[0], p[1], p[2], p[3]);
      });
  sentry::Session::Motion motion = sentry::Session::Motion::Navigation;
  sim.command_body(0, 0, 0, motion);
  auto velocity_input = node->create_subscription<geometry_msgs::msg::Twist>(
      "/sim/cmd_vel", 10, [&](const geometry_msgs::msg::Twist& message) {
        if (options.desktop_gamepad) return;
        if (std::isfinite(message.linear.x) && std::isfinite(message.linear.y) &&
            std::isfinite(message.angular.z))
          sim.command_body(message.linear.x, message.linear.y, message.angular.z, motion);
      });
  const auto gated_velocity = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/sim/gamepad/navigation_velocity", 1, [&](const geometry_msgs::msg::TwistStamped& message) {
        if (!options.desktop_gamepad || !autonomy || playback.paused()) return;
        const auto command_time = nanoseconds(message.header.stamp);
        const auto now_ns = nanoseconds(stamp(simulation_time));
        if (message.header.frame_id != "base_link" || command_time <= authority_since ||
            command_time > now_ns || now_ns - command_time >= 250'000'000) return;
        const auto& twist = message.twist;
        if (!std::isfinite(twist.linear.x) || !std::isfinite(twist.linear.y) ||
            !std::isfinite(twist.angular.z)) return;
        last_command = SteadyClock::now();
        sim.command_body(twist.linear.x, twist.linear.y, twist.angular.z, motion);
      });
  auto mode_input = node->create_subscription<std_msgs::msg::String>(
      "/sim/motion_mode", 10, [&](const std_msgs::msg::String& message) {
        if (message.data == "navigation")
          motion = sentry::Session::Motion::Navigation;
        else if (message.data == "rotor")
          motion = sentry::Session::Motion::Rotor;
        else
          RCLCPP_WARN(node->get_logger(), "Unknown motion mode: %s", message.data.c_str());
      });
  sentry::Recorder recorder(options.csv);
  sentry::record_provenance(options);
  std::unique_ptr<sentry::RosView> view;
  if (!options.headless)
    view = std::make_unique<sentry::RosView>(sim, playback, options.width, options.height);
  std::string gamepad_status;
  const auto started = std::chrono::steady_clock::now();
  playback.reset_pacing();
  for (int64_t tick = 0; rclcpp::ok() && tick < sentry::simulation_steps(options.duration);) {
    std::optional<sentry::RemoteInput> input;
    rclcpp::spin_some(node);
    if (view && !view->update(reset)) break;
    if (reset) break;
    if (pad) {
      pad->poll(!playback.paused() && view->focused());
      pad->apply(sim);
      input = pad->input();
      const auto now = SteadyClock::now();
      const bool requested = !playback.paused() && view->focused() && pad->autonomy();
      if (requested != autonomy || last_authority == SteadyClock::time_point::min() ||
          now - last_authority >= std::chrono::milliseconds(50)) {
        if (requested != autonomy) {
          authority_since = nanoseconds(stamp(simulation_time));
          sim.clear_navigation_command();
          sim.clear_posture();
          last_command = SteadyClock::time_point::min();
        }
        autonomy = requested;
        std_msgs::msg::Bool message;
        message.data = autonomy;
        authority_output->publish(message);
        message.data = pad->engaged();
        remote_output->publish(message);
        last_authority = now;
      }
      if (last_command != SteadyClock::time_point::min() &&
          now - last_command >= std::chrono::milliseconds(350)) {
        sim.clear_navigation_command();
        sim.clear_posture();
        last_command = SteadyClock::time_point::min();
      }
    }
    if (!playback.take_step()) {
      if (pad && playback.paused()) view->gamepad_status("OFFLINE / CENTER STICKS");
      playback.idle();
      continue;
    }
    sim.step();
    sim.forward();
    sensors.publish(sim);
    auto sample = sim.sample();
    if (pad) {
      std::string status = pad->status();
      if (input && input->autonomy && autonomy) status += " / " + navigation_status;
      if (status != gamepad_status) {
        gamepad_status = status;
        RCLCPP_INFO(node->get_logger(), "Gamepad: %s", status.c_str());
      }
      view->gamepad_status(std::move(status));
    }
    simulation_time = sample.time;
    recorder.append(sample);
    auto time = stamp(sample.time);
    rosgraph_msgs::msg::Clock clock_message;
    clock_message.clock = time;
    clock->publish(clock_message);
    nav_msgs::msg::Odometry pose;
    pose.header.stamp = time;
    pose.header.frame_id = "sim_world";
    pose.child_frame_id = "base_link";
    const auto* data = sim.data();
    pose.pose.pose.position.x = data->qpos[0];
    pose.pose.pose.position.y = data->qpos[1];
    pose.pose.pose.position.z = data->qpos[2];
    pose.pose.pose.orientation.w = data->qpos[3];
    pose.pose.pose.orientation.x = data->qpos[4];
    pose.pose.pose.orientation.y = data->qpos[5];
    pose.pose.pose.orientation.z = data->qpos[6];
    double velocity[6];
    int chassis = mj_name2id(sim.model(), mjOBJ_BODY, "chassis_turntable");
    mj_objectVelocity(sim.model(), sim.data(), mjOBJ_BODY, chassis, velocity, 1);
    pose.twist.twist.linear.x = velocity[3];
    pose.twist.twist.linear.y = velocity[4];
    pose.twist.twist.linear.z = velocity[5];
    pose.twist.twist.angular.x = velocity[0];
    pose.twist.twist.angular.y = velocity[1];
    pose.twist.twist.angular.z = velocity[2];
    truth->publish(pose);
    if (tick % 5 == 0) {
      std_msgs::msg::UInt32 count;
      count.data = data->ncon;
      contact_count->publish(count);
    }
    ++tick;
  }
  const double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  std::cout << "ROS simulation seconds=" << sim.sample().time << " wall seconds=" << wall
            << " achieved rate=" << sim.sample().time / wall << " requested rate=" << playback.rate()
            << " steps=" << sentry::simulation_steps(sim.sample().time) << '\n';
  rclcpp::shutdown();
  return reset ? sentry::kResetRequested : 0;
} catch (const std::exception& error) {
  std::cerr << "sentry-ros: " << error.what() << '\n';
  if (rclcpp::ok()) rclcpp::shutdown();
  return 1;
}
