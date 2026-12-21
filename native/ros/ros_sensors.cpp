#include "ros_sensors.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>

namespace sentry {
namespace {
int sensor_address(const mjModel* model, const char* name) {
  int id = mj_name2id(model, mjOBJ_SENSOR, name);
  if (id < 0) throw std::runtime_error(std::string("Missing ") + name + "; rebuild the XML");
  return model->sensor_adr[id];
}
}  // namespace
RosSensors::RosSensors(rclcpp::Node& node, Session& sim, const std::filesystem::path& reference) {
  imu_ = node.create_publisher<sensor_msgs::msg::Imu>("/sim/imu", rclcpp::SensorDataQoS());
  lidar_ = node.create_publisher<livox_ros_driver2::msg::CustomMsg>("/livox/lidar",
                                                                    rclcpp::SensorDataQoS());
  yaw_ = node.create_publisher<ros_interfaces::msg::YawJointState>("/sentry/yaw_joint_state", 200);
  joints_ = node.create_publisher<sensor_msgs::msg::JointState>("/sim/gimbal/joint_states", 100);
  auto* m = sim.model();
  auto* d = sim.data();
  (void)sensor_address(m, "lidar_accelerometer");
  gyro_ = sensor_address(m, "lidar_gyroscope");
  orientation_ = sensor_address(m, "lidar_orientation");
  joint_ = mj_name2id(m, mjOBJ_JOINT, "360_ref_ref1_frame");
  int site = mj_name2id(m, mjOBJ_SITE, "mid360_site");
  int base = mj_name2id(m, mjOBJ_BODY, "chassis_turntable");
  YAML::Node contract;
  contract["reference_urdf"] = reference.string();
  contract["normal_yaw"] = kCadNormalYaw;
  contract["folded_yaw"] = kCadFoldedYaw;
  for (const auto* name : {"360_ref_ref1_frame", "yaw_joint2", "yaw_joint3", "yaw_joint4", "yaw_joint5"}) {
    const int joint = mj_name2id(m, mjOBJ_JOINT, name);
    auto limits = contract["gimbal_limits"][name];
    limits["limited"] = bool(m->jnt_limited[joint]);
    limits["lower"] = m->jnt_range[2 * joint];
    limits["upper"] = m->jnt_range[2 * joint + 1];
  }
  auto vector = [](const double* values) {
    YAML::Node out;
    for (int i = 0; i < 3; ++i) out.push_back(values[i]);
    return out;
  };
  double offset[3], pivot[3], arm[3], rotation[9];
  for (int i = 0; i < 3; ++i) offset[i] = d->xanchor[3 * joint_ + i] - d->xpos[3 * base + i];
  mju_mulMatTVec3(pivot, d->xmat + 9 * base, offset);
  for (int i = 0; i < 3; ++i) offset[i] = d->site_xpos[3 * site + i] - d->xanchor[3 * joint_ + i];
  // Installation geometry is relative to the yaw mount at any startup angle.
  const auto* mount_rotation = d->xmat + 9 * m->jnt_bodyid[joint_];
  mju_mulMatTVec3(arm, mount_rotation, offset);
  mju_mulMatTMat(rotation, mount_rotation, d->site_xmat + 9 * site, 3, 3, 3);
  double rpy[3] = {std::atan2(rotation[7], rotation[8]),
                   std::asin(std::clamp(-rotation[6], -1., 1.)),
                   std::atan2(rotation[3], rotation[0])};
  contract["chassis"]["pivot_xyz"] = vector(pivot);
  contract["chassis"]["mount_to_imu_xyz"] = vector(arm);
  contract["chassis"]["mount_to_imu_rpy"] = vector(rpy);
  contract["chassis"]["joint_zero"] = 0.;
  contract["chassis"]["joint_direction"] = 1.;
  // The ideal IMU is deliberately co-located and aligned with the CAD scan origin.
  contract["extrinsic_T"] = std::vector<double>{0., 0., 0.};
  contract["extrinsic_R"] = std::vector<double>{1., 0., 0., 0., 1., 0., 0., 0., 1.};
  for (int i = 0; i < 3; ++i) offset[i] = d->xpos[3 * base + i] - d->site_xpos[3 * site + i];
  mju_mulMatTVec3(arm, d->site_xmat + 9 * site, offset);
  contract["blind_center"] = vector(arm);
  contract["origin_xyz"] = vector(d->site_xpos + 3 * site);
  contract["origin_yaw"] = std::atan2(d->site_xmat[9 * site + 3], d->site_xmat[9 * site]);
  contract["publish_lidar_segments"] = sim.lidar() && sim.lidar()->publishes_segments();
  contract["scan_mode"] = sim.lidar() && sim.lidar()->publishes_segments()
      ? "one 10 ms segment per ROS packet, acquisition pose per segment"
      : "10 segments of 10 ms per frame, acquisition pose per segment";
  std::ofstream file("sensor-contract.yaml");
  file << contract;
  if (!file) throw std::runtime_error("Cannot write sensor-contract.yaml");
}
void RosSensors::publish(Session& sim) {
  auto* m = sim.model();
  auto* d = sim.data();
  const rclcpp::Time time(static_cast<int64_t>(std::llround(d->time * 1e9)));
  sensor_msgs::msg::Imu imu;
  imu.header.stamp = time;
  imu.header.frame_id = "mid360_imu";
  const auto* q = d->sensordata + orientation_;
  imu.orientation.w = q[0];
  imu.orientation.x = q[1];
  imu.orientation.y = q[2];
  imu.orientation.z = q[3];
  imu.angular_velocity.x = d->sensordata[gyro_];
  imu.angular_velocity.y = d->sensordata[gyro_ + 1];
  imu.angular_velocity.z = d->sensordata[gyro_ + 2];
  const auto accel = sim.imu_linear_acceleration();
  imu.linear_acceleration.x = accel[0];
  imu.linear_acceleration.y = accel[1];
  imu.linear_acceleration.z = accel[2];
  imu_->publish(imu);
  ros_interfaces::msg::YawJointState yaw;
  yaw.header.stamp = time;
  yaw.header.frame_id = "base_link";
  yaw.child_frame_id = "lidar_yaw_mount";
  yaw.angle = std::remainder(d->qpos[m->jnt_qposadr[joint_]] - M_PI / 4, 2 * M_PI);
  yaw.velocity = d->qvel[m->jnt_dofadr[joint_]];
  yaw.mcu_stamp_us = static_cast<uint64_t>(std::llround(d->time * 1e6));
  yaw.receive_stamp = time;
  yaw_->publish(yaw);
  if (std::llround(d->time * 1000) % 5 == 0) {
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = time;
    joints.header.frame_id = "base_link";
    for (const auto* name : {"360_ref_ref1_frame", "yaw_joint1", "yaw_joint2", "yaw_joint3",
                             "yaw_joint4", "yaw_joint5"}) {
      int joint = mj_name2id(m, mjOBJ_JOINT, name);
      joints.name.push_back(name);
      joints.position.push_back(d->qpos[m->jnt_qposadr[joint]]);
      joints.velocity.push_back(d->qvel[m->jnt_dofadr[joint]]);
    }
    joints_->publish(joints);
  }
  const auto* scan = sim.lidar();
  if (!scan || scan->scans() == scans_) return;
  scans_ = scan->scans();
  livox_ros_driver2::msg::CustomMsg cloud;
  cloud.timebase = static_cast<uint64_t>(std::llround(scan->time() * 1e9));
  cloud.header.stamp = rclcpp::Time(cloud.timebase);
  cloud.header.frame_id = "mid360";
  cloud.lidar_id = 0;
  cloud.points.reserve(scan->returns().size());
  for (const auto& hit : scan->returns()) {
    livox_ros_driver2::msg::CustomPoint point;
    point.x = hit.local[0];
    point.y = hit.local[1];
    point.z = hit.local[2];
    point.offset_time = hit.offset_ns;
    point.reflectivity = 100;
    point.tag = 0x10;
    point.line = hit.slot % 4;
    cloud.points.push_back(point);
  }
  cloud.point_num = cloud.points.size();
  lidar_->publish(cloud);
}
}  // namespace sentry
