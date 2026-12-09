#include <chrono>
#include <cmath>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <thread>

#include "app.hpp"
#include "model.hpp"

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
  auto node = std::make_shared<rclcpp::Node>("sentry_mujoco");
  auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  auto truth = node->create_publisher<nav_msgs::msg::Odometry>("/sim/ground_truth/odom", 100);
  if (options.xml.empty()) options.xml = std::filesystem::current_path() / "sentry.xml";
  sentry::Terrain terrain{options.config.ramp_start,  options.config.ramp_y,
                          options.config.ramp_width,  options.config.gentle_length,
                          options.config.main_length, options.config.platform_length,
                          options.config.gentle_deg,  options.config.main_deg};
  if (options.rebuild || !std::filesystem::exists(options.xml))
    sentry::build_model(options.assets, options.model_dir, options.xml, options.full_mesh, terrain);
  sentry::Session sim(options.xml, options.config);
  sentry::Recorder recorder(options.csv);
  sentry::record_provenance(options);
  auto started = std::chrono::steady_clock::now();
  for (int64_t tick = 0; rclcpp::ok() && tick < std::llround(options.duration * 1000); ++tick) {
    rclcpp::spin_some(node);
    sim.step();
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
    std::this_thread::sleep_until(started + std::chrono::milliseconds(tick + 1));
  }
  rclcpp::shutdown();
  return 0;
} catch (const std::exception& error) {
  std::cerr << "sentry-ros: " << error.what() << '\n';
  if (rclcpp::ok()) rclcpp::shutdown();
  return 1;
}
