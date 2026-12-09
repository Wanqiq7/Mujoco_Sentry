#include <chrono>
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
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
#include "model.hpp"
#include "ros_sensors.hpp"
#include "ros_view.hpp"

namespace {
builtin_interfaces::msg::Time stamp(double time) {
  return rclcpp::Time(static_cast<int64_t>(std::llround(time * 1e9)));
}
}  // namespace

int main(int argc, char** argv) try {
  rclcpp::init(argc, argv);
  auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char*> pointers;
  for (auto& argument : arguments) pointers.push_back(argument.data());
  auto options = sentry::options(static_cast<int>(pointers.size()), pointers.data());
  if (!std::isfinite(options.rate) || options.rate <= 0)
    throw std::runtime_error("--rate must be finite and positive");
  options.config.lidar_segments = 10;
  auto node = std::make_shared<rclcpp::Node>("sentry_mujoco");
  bool paused = false, reset = false;
  double rate = options.rate;
  auto started = std::chrono::steady_clock::now();
  auto pace_origin = started;
  double pace_time = 0.;
  auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  auto truth = node->create_publisher<nav_msgs::msg::Odometry>("/sim/ground_truth/odom", 100);
  auto contact_count = node->create_publisher<std_msgs::msg::UInt32>("/sim/contact_count", 100);
  if (options.xml.empty()) options.xml = std::filesystem::current_path() / "sentry.xml";
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  auto pause_input = node->create_subscription<std_msgs::msg::Bool>(
      "/sim/pause", 10, [&](const std_msgs::msg::Bool& message) {
        paused = message.data;
        pace_origin = std::chrono::steady_clock::now();
        pace_time = sim.sample().time;
      });
  auto rate_input = node->create_subscription<std_msgs::msg::Float64>(
      "/sim/rate", 10, [&](const std_msgs::msg::Float64& message) {
        if (!std::isfinite(message.data) || message.data <= 0) return;
        rate = message.data;
        pace_origin = std::chrono::steady_clock::now();
        pace_time = sim.sample().time;
      });
  auto reset_input = node->create_subscription<std_msgs::msg::Empty>(
      "/sim/reset", 10, [&](const std_msgs::msg::Empty&) { reset = true; });
  sim.freeze_patrol(true);
  sentry::RosSensors sensors(*node, sim, options.model_dir / "360_asm.urdf");
  auto posture_input = node->create_subscription<sensor_msgs::msg::JointState>(
      "/sim/gimbal/joint_targets", 10, [&](const sensor_msgs::msg::JointState& message) {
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
        if (std::isfinite(message.linear.x) && std::isfinite(message.linear.y) &&
            std::isfinite(message.angular.z))
          sim.command_body(message.linear.x, message.linear.y, message.angular.z, motion);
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
    view = std::make_unique<sentry::RosView>(sim, options.width, options.height);
  started = std::chrono::steady_clock::now();
  pace_origin = started;
  for (int64_t tick = 0; rclcpp::ok() && tick < std::llround(options.duration * 1000);) {
    rclcpp::spin_some(node);
    const bool was_paused = paused;
    if (view && !view->update(paused, reset)) break;
    if (paused != was_paused) {
      pace_origin = std::chrono::steady_clock::now();
      pace_time = sim.sample().time;
    }
    if (reset) break;
    if (paused) {
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
      continue;
    }
    sim.step();
    sim.forward();
    sensors.publish(sim);
    auto sample = sim.sample();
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
    std::this_thread::sleep_until(
        pace_origin + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                          std::chrono::duration<double>((sample.time - pace_time) / rate)));
  }
  const double wall =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  std::cout << "ROS simulation seconds=" << sim.sample().time << " wall seconds=" << wall
            << " achieved rate=" << sim.sample().time / wall << " requested rate=" << rate << '\n';
  rclcpp::shutdown();
  return reset ? 75 : 0;
} catch (const std::exception& error) {
  std::cerr << "sentry-ros: " << error.what() << '\n';
  if (rclcpp::ok()) rclcpp::shutdown();
  return 1;
}
