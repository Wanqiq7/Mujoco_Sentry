#pragma once
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_interfaces/msg/yaw_joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "session.hpp"

namespace sentry {
class RosSensors {
 public:
  RosSensors(rclcpp::Node& node, Session& sim, const std::filesystem::path& reference);
  void publish(Session& sim);

 private:
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_;
  rclcpp::Publisher<ros_interfaces::msg::YawJointState>::SharedPtr yaw_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_;
  int accel_, gyro_, orientation_, joint_;
  size_t scans_ = 0;
};
}  // namespace sentry
