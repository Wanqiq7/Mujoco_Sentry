#include <chrono>
#include <cmath>
#include <cstdlib>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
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
#include <string_view>
#include <thread>

#include "../app/playback.hpp"
#include "app.hpp"
#include "model.hpp"
#include "patrol_start.hpp"
#include "ros_sensors.hpp"
#include "ros_view.hpp"
#include "sdl_gamepad.hpp"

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
  // Stream each 2400-ray acquisition to the guard without waiting for the other nine.
  const char* avoidance = std::getenv("SENTRY_RMUC_AVOIDANCE");
  options.config.publish_lidar_segments = avoidance && std::string_view(avoidance) == "full" &&
                                          options.scene.filename() == "rmuc_2026.xml";
  auto node = std::make_shared<rclcpp::Node>("sentry_mujoco");
  bool reset = false;
  sentry::Playback playback(options.rate.value_or(1.));
  auto clock = node->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
  auto truth = node->create_publisher<nav_msgs::msg::Odometry>("/sim/ground_truth/odom", 100);
  auto contact_count = node->create_publisher<std_msgs::msg::UInt32>("/sim/contact_count", 100);
  auto firmware_tasks = node->create_publisher<std_msgs::msg::UInt32>("/sim/firmware/tasks", 10);
  if (options.xml.empty()) options.xml = std::filesystem::current_path() / "sentry.xml";
  sentry::prepare_model(options);
  sentry::Session sim(options.xml, options.config);
  using SteadyClock = std::chrono::steady_clock;
  bool autonomy = false;
  std::optional<sentry::FirmwareGamepad> pad;
  if (options.desktop_gamepad) pad.emplace();
  int64_t authority_since = 0;
  double simulation_time = 0.;
  sentry::PatrolStart patrol;
  bool waiting =
      options.wait_for_localization && !options.desktop_gamepad && options.config.lidar_enabled;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_input;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr fix_input;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_input;
  if (waiting) {
    sim.freeze_patrol(true);
    RCLCPP_INFO(node->get_logger(), "Waiting for stationary Point-LIO and trusted GICP");
    state_input = node->create_subscription<std_msgs::msg::String>(
        "/gicp_relocalization_node/localization_state", rclcpp::QoS(1).transient_local(),
        [&](const std_msgs::msg::String& msg) { patrol.state(msg.data); });
    fix_input = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/gicp_relocalization_node/localization_pose", 10,
        [&](const geometry_msgs::msg::PoseWithCovarianceStamped& msg) {
          patrol.fix(nanoseconds(msg.header.stamp) * 1e-9);
        });
    odom_input = node->create_subscription<nav_msgs::msg::Odometry>(
        "/aft_mapped_to_init", rclcpp::SensorDataQoS(), [&](const nav_msgs::msg::Odometry& msg) {
          const double time = nanoseconds(msg.header.stamp) * 1e-9;
          if (std::abs(simulation_time - time) < 0.2 && patrol.odometry(time, msg.pose.pose))
            waiting = false;
        });
  }
  bool warned = false;
  auto last_authority = SteadyClock::time_point::min();
  std::string navigation_status = "WAITING FOR NAVIGATION SERVER";
  const auto remote_output = node->create_publisher<std_msgs::msg::Bool>(
      "/sim/gamepad/connected", rclcpp::QoS(1).transient_local());
  const auto authority_output = node->create_publisher<std_msgs::msg::Bool>("/sim/gamepad/autonomy", 1);
  const auto status_input = node->create_subscription<std_msgs::msg::String>(
      "/sim/gamepad/navigation_status", 1,
      [&](const std_msgs::msg::String& message) {
        navigation_status = message.data;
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
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr traffic;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr finish_input;
  bool finish = false;
  if (mj_name2id(sim.model(), mjOBJ_NUMERIC, "convoy_start") >= 0) {
    finish_input = node->create_subscription<std_msgs::msg::Empty>(
        "/sim/convoy/finish", 1, [&](const std_msgs::msg::Empty&) { finish = true; });
    traffic = node->create_subscription<std_msgs::msg::UInt32>(
        "/sim/convoy/goal", 1,
        [&](const std_msgs::msg::UInt32& message) { sim.traffic_goal(message.data); });
  }
  sentry::RosSensors sensors(*node, sim, options.model_dir / "360_asm.urdf");
  auto posture_input = node->create_subscription<sensor_msgs::msg::JointState>(
      options.desktop_gamepad ? "/sim/gamepad/joint_targets" : "/sim/gimbal/joint_targets",
      10, [&](const sensor_msgs::msg::JointState& message) {
        if (options.desktop_gamepad && (!autonomy ||
            nanoseconds(message.header.stamp) <= authority_since)) return;
        if (message.name != std::vector<std::string>{"360_ref_ref1_frame", "yaw_joint1",
                                                     "yaw_joint2", "yaw_joint5"} ||
            message.position.size() != 4)
          return;
        if (!std::all_of(message.position.begin(), message.position.end(),
                         [](double a) { return std::isfinite(a); }))
          return;
        const auto& p = message.position;
        sim.posture(p[0], p[1], p[2], p[3]);
      });
  sentry::Session::Motion motion = sentry::Session::Motion::Navigation;
  sim.command_body(0, 0, 0, motion);
  auto velocity_input = node->create_subscription<geometry_msgs::msg::Twist>(
      "/sim/cmd_vel", 10, [&](const geometry_msgs::msg::Twist& message) {
        if (!options.desktop_gamepad)
          sim.command_body(message.linear.x, message.linear.y, message.angular.z, motion);
      });
  const auto gated_velocity = node->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/sim/gamepad/navigation_velocity", 1, [&](const geometry_msgs::msg::TwistStamped& message) {
        if (!options.desktop_gamepad || !autonomy) return;
        const auto command_time = nanoseconds(message.header.stamp);
        if (message.header.frame_id != "base_link" || command_time <= authority_since) return;
        const auto& twist = message.twist;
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
    view = std::make_unique<sentry::RosView>(sim, playback, options.width, options.height,
                                             options.viewer_fps);
  std::string gamepad_status;
  const auto started = std::chrono::steady_clock::now();
  playback.reset_pacing();
  for (int64_t tick = 0; rclcpp::ok() && tick < sentry::simulation_steps(options.duration);) {
    std::optional<sentry::RemoteInput> input;
    rclcpp::spin_some(node);
    if (odom_input && !waiting) {
      sim.freeze_patrol(false);
      RCLCPP_INFO(node->get_logger(), "SC=UP localization ready at %.3f s", simulation_time);
      odom_input.reset();
      state_input.reset();
      fix_input.reset();
    } else if (waiting && !warned && simulation_time >= 30) {
      warned = true;
      RCLCPP_WARN(node->get_logger(), "Localization not stable after 30 s, keeping SC=MIDDLE");
    }
    if (view && !view->update(reset)) break;
    if (reset || finish) break;
    if (pad) {
      pad->poll();
      pad->apply(sim);
      input = pad->input();
      const auto now = SteadyClock::now();
      const bool requested = pad->autonomy();
      if (requested != autonomy || last_authority == SteadyClock::time_point::min() ||
          now - last_authority >= std::chrono::milliseconds(50)) {
        if (requested != autonomy) {
          authority_since = nanoseconds(stamp(simulation_time));
          sim.clear_navigation_command();
          sim.clear_posture();
        }
        autonomy = requested;
        std_msgs::msg::Bool message;
        message.data = autonomy;
        authority_output->publish(message);
        message.data = pad->engaged();
        remote_output->publish(message);
        last_authority = now;
      }
    }
    if (!playback.take_step()) {
      playback.idle();
      continue;
    }
    sim.step_with_sensors();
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
      std_msgs::msg::UInt32 tasks;
      tasks.data = sample.firmware_tasks;
      firmware_tasks->publish(tasks);
      std_msgs::msg::UInt32 count;
      count.data = data->ncon;
      contact_count->publish(count);
    }
    ++tick;
  }
  if (view) view->finish();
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
