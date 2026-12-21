#pragma once
#include <mujoco/mujoco.h>

#include "lidar.hpp"
#include "startup_model.hpp"
#include "gamepad.hpp"
#include "simulation_time.hpp"
#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <set>
#include <string_view>
namespace sentry {
inline constexpr double kCadNormalYaw = 0.7853981633974483;
inline constexpr double kCadFoldedYaw = 0.0;
inline constexpr double kCadPitchEncoderZero = 1.6;
struct RefereeInput {
  uint16_t power_limit_w;
  uint16_t energy_buffer_j;
};
struct Config {
  StartupModel startup_model;
  bool use_firmware_control = false;
  std::set<std::string> control_overrides;
  std::optional<RefereeInput> referee;
  double spawn_x = 0, spawn_y = 0, spawn_z = .037, spawn_yaw = 0;
  bool lidar_enabled = false;
  unsigned lidar_segments = 1;
  bool publish_lidar_segments = false;
  std::filesystem::path lidar_pattern, lidar_python, lidar_worker;
  std::filesystem::path virtual_wiring, firmware_program;
  std::string virtual_wiring_snapshot;
  std::shared_ptr<int> firmware_snapshot;
  std::string lidar_backend = "cpu";
  double big_yaw_period = 4, small_yaw_amp = .6108652382, small_yaw_period = 1.5;
  double pitch_amp = .3490658504, pitch_period = 1.15, pitch_turn_fraction = .2;
  double spin = 0, move_speed = 1.5, sprint_speed = 3, move_accel = 6, move_decel = 8;
  double pid_wheel_p = 1, pid_velocity_p = 14, pid_omega_p = 30;
  double mu_long = .9, mu_lat = .05;
  double big_c = 16, big_k = 29, big_epsilon = 3, big_boundary = .1;
  double small_c = 24, small_k = 13, small_epsilon = 6.575385,
         small_boundary = .058067;
  double smc_q = 21, smc_p = 27, pitch_angle_p = 26, pitch_angle_limit = 15;
  double pitch_rate_p = .50, pitch_rate_i = 1.2, pitch_integral_limit = 2, pitch_torque_limit = 10;
  double big_torque_limit = 10, small_torque_limit = 2.223, fold_target = -1.6, fold_kp = 65,
         fold_kd = 4, fold_limit = 10;
  double pitch_accel_limit = 40, wheel_torque_limit = 4.93, wheel_speed_limit = 52,
         wheel_derate_start = 45;
  double max_acceleration = 2, max_angular_acceleration = 4;
  double rotor_min = 5, rotor_max = 11, rotor_step = 2.5, rotor_accel = 8, rotor_dwell_min = .25,
         rotor_dwell_max = .85, rotor_direction = -1;
  double pitch_min = -25 * 3.141592653589793 / 180, pitch_max = 35 * 3.141592653589793 / 180;
  double coupling_filter = .02;
  double rolling_resistance = .01;
  double ramp_start = 1.5, ramp_y = 0, ramp_width = 3, gentle_length = 2, main_length = 3,
         platform_length = 2, gentle_deg = 3, main_deg = 12;
  bool kinematic = false;
  bool remote_control = false;
  bool coupling_ff = false, pitch_limit = false, variable_rotor = false, power_clipping = false,
       slope_compensation = true;
  uint32_t rotor_seed = 1;
};
std::string_view firmware_control_configuration();
struct Sample {
  double time = 0, pitch = 0, yaw = 0, big_yaw = 0, pitch_ref = 0, yaw_ref = 0;
  double pitch_linkage = 0;
  double fold_joint = 0, pitch_joint = 0, big_yaw_joint = 0;
  double x = 0, y = 0, vx = 0, vy = 0, wz = 0, roll = 0, tilt = 0;
  double request_vx = 0, request_vy = 0, big_ref = 0, relative_yaw = 0, relative_ref = 0;
  double cmd_vx = 0, cmd_vy = 0, cmd_wz = 0, power = 0, mass = 0, radius = 0;
  // power: measured signed wheel mechanical power (W), without electrical losses.
  double power_budget = 0, power_requested = 0, power_limited = 0;
  bool power_clipping_active = false;
  bool referee_power_online = false;
  double slope_gain = 0, gravity_forward = 0, gravity_left = 0, comp_forward = 0, comp_left = 0;
  bool slope_enabled = true, rotor_transition = false, force_saturated = false,
       yaw_torque_saturated = false, wheel_speed_saturated = false;
  std::array<double, 4> compensation{};
  std::array<double, 8> torque{};
  std::array<double, 4> joint_rate{}, joint_torque{};
  std::array<double, 4> slip{}, normal{};
  uint32_t firmware_tasks = 0;
};
class Session {
 public:
  enum class Motion { Navigation, Rotor };
  explicit Session(const std::filesystem::path& model, const Config& config = {});
  ~Session();
  Session(const Session&) = delete;
  void traffic_goal(unsigned goal);
  void step();
  // Advance one fixed step and refresh all derived state at its timestamp.
  // Intended for synchronous sensor consumers (ROS); never changes the period.
  // Raw model topology/material edits must be followed by forward() before reuse.
  void step_with_sensors();
  void forward();
  void reset();
  void freeze_patrol(bool enabled);
  void pitch_limit(bool enabled);
  void kinematic(bool enabled);
  void command(double vx_world, double vy_world);
  void command_body(double vx, double vy, double wz, Motion mode = Motion::Navigation);
  void remote_input(std::optional<RemoteInput> input);
  void clear_navigation_command();
  void clear_posture();
  bool full_firmware() const { return true; }
  // Legacy CAD request shape: only fold is mapped to a formal lifter request.
  // Yaw/pitch values never generate vision targets or override firmware control.
  void posture(double big_yaw, double small_yaw, double fold, double pitch);
  void rotor(double spin, bool variable);
  void coupling(bool enabled);
  void slope_compensation(bool enabled);
  void place_on_slope(double angle_deg);
  Sample sample() const;
  std::array<double, 3> imu_linear_acceleration() const;
  const Mid360* lidar() const;
  mjModel* model() const;
  mjData* data() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sentry
