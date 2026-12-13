#include "session.hpp"
#include "sdl_gamepad.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

#include "Chassis.hpp"
#include "Gimbal.hpp"
#include "imported_control.hpp"
#include "omni_contact.hpp"
#include "runtime.hpp"
#include "static_scene.hpp"

namespace sentry {
namespace {
constexpr double kFoldTolerance = .1;
constexpr double kStowedAxisTolerance = .055;

class SimPowerBus final : public LibXR::CAN {
 public:
  LibXR::ErrorCode SetConfig(const Configuration&) override { return LibXR::ErrorCode::OK; }
  uint32_t GetClockFreq() const override { return 0; }
  LibXR::ErrorCode AddMessage(const ClassicPack&) override { return LibXR::ErrorCode::OK; }
};

void apply_gimbal_overrides(Gimbal::Param& parameters, const Config& config) {
  const auto override = [&](std::string_view key, auto& target, auto value) {
    if (config.control_overrides.contains(std::string(key))) target = value;
  };
  for (auto* group : {&parameters.manual, &parameters.auto_aim}) {
    override("big-yaw-c", group->yaw_smc.c, config.big_c);
    override("big-yaw-k", group->yaw_smc.k, config.big_k);
    override("big-yaw-epsilon", group->yaw_smc.epsilon, config.big_epsilon);
    override("big-yaw-boundary", group->yaw_smc.sat_boundary, config.big_boundary);
    override("small-yaw-c", group->syaw_smc.c, config.small_c);
    override("small-yaw-k", group->syaw_smc.k, config.small_k);
    override("small-yaw-epsilon", group->syaw_smc.epsilon, config.small_epsilon);
    override("small-yaw-boundary", group->syaw_smc.sat_boundary, config.small_boundary);
    for (auto* smc : {&group->yaw_smc, &group->syaw_smc}) {
      override("smc-q", smc->q, config.smc_q);
      override("smc-p", smc->p, config.smc_p);
    }
    override("pitch-angle-p", group->pid_pit_angle.p, config.pitch_angle_p);
    override("pitch-angle-limit", group->pid_pit_angle.out_limit, config.pitch_angle_limit);
    override("pitch-rate-p", group->pid_pit_omega.p, config.pitch_rate_p);
    override("pitch-rate-i", group->pid_pit_omega.i, config.pitch_rate_i);
    override("pitch-integral-limit", group->pid_pit_omega.i_limit, config.pitch_integral_limit);
    override("pitch-torque-limit", group->pid_pit_omega.out_limit, config.pitch_torque_limit);
  }
  override("big-torque-limit", parameters.yaw_torque_limit_nm, config.big_torque_limit);
  override("small-torque-limit", parameters.syaw_torque_limit_nm, config.small_torque_limit);
  override("fold-limit", parameters.fold_torque_limit_nm, config.fold_limit);
  override("big-yaw-period", parameters.patrol.big_yaw_period_s, config.big_yaw_period);
  override("small-yaw-amp-rad", parameters.patrol.small_yaw_amplitude_rad, config.small_yaw_amp);
  override("small-yaw-period", parameters.patrol.small_yaw_period_s, config.small_yaw_period);
  override("pitch-amp-rad", parameters.patrol.pitch_amplitude_rad, config.pitch_amp);
  override("pitch-period", parameters.patrol.pitch_period_s, config.pitch_period);
  override("pitch-turn-fraction", parameters.patrol.pitch_turn_fraction, config.pitch_turn_fraction);
  override("coupling-ff", parameters.yaw_disturbance.enabled, config.coupling_ff);
  override("coupling-filter", parameters.yaw_disturbance.filter_time_constant_s, config.coupling_filter);
}

void apply_chassis_overrides(Chassis<Omni>::Param& parameters, const Config& config) {
  const auto override = [&](std::string_view key, float& target, double value) {
    if (config.control_overrides.contains(std::string(key))) target = value;
  };
  auto& chassis = parameters.chassis_param;
  override("max-acceleration", chassis.max_acceleration_mps2, config.max_acceleration);
  override("max-angular-acceleration", chassis.max_angular_acceleration_rad_s2, config.max_angular_acceleration);
  override("rotor-min", chassis.variable_rotor_omega_min_rad_s, config.rotor_min);
  override("rotor-max", chassis.variable_rotor_omega_max_rad_s, config.rotor_max);
  override("rotor-step", chassis.variable_rotor_min_step_rad_s, config.rotor_step);
  override("rotor-accel", chassis.variable_rotor_max_accel_rad_s2, config.rotor_accel);
  override("rotor-dwell-min", chassis.variable_rotor_dwell_min_s, config.rotor_dwell_min);
  override("rotor-dwell-max", chassis.variable_rotor_dwell_max_s, config.rotor_dwell_max);
  override("rotor-direction", chassis.variable_rotor_direction, config.rotor_direction);
  for (auto* pid : {&parameters.pid_velocity_x, &parameters.pid_velocity_y})
    override("pid-velocity-p", pid->p, config.pid_velocity_p);
  override("pid-omega-p", parameters.pid_omega.p, config.pid_omega_p);
  for (auto* pid : {&parameters.pid_wheel_speed_0, &parameters.pid_wheel_speed_1,
                   &parameters.pid_wheel_speed_2, &parameters.pid_wheel_speed_3})
    override("pid-wheel-p", pid->p, config.pid_wheel_p);
}

class SimMotor final : public Motor {
 public:
  Feedback feedback{};
  MotorCmd command{};
  SimMotor() { feedback.state = 1; }
  void Enable() override { feedback.state = 1; }
  void Disable() override {
    feedback.state = 0;
    command = {};
  }
  void Relax() override { command = {}; }
  LibXR::ErrorCode Update() override { return LibXR::ErrorCode::OK; }
  bool IsOnline() const override { return true; }
  const Feedback& GetFeedback() override { return feedback; }
  void Control(const MotorCmd& value) override { command = value; }
  void ClearError() override { feedback.error_id = 0; }
  void SaveZeroPoint() override {}
  void sample(double position, double omega, uint64_t time) {
    feedback.position = position;
    feedback.abs_angle = position;
    feedback.omega = omega;
    feedback.velocity = omega * 30 / M_PI;
    feedback.received_time_us = time;
    feedback.torque = command.torque;
    ++feedback.sequence;
  }
};
LibXR::EulerAngle<float> euler(const double* quat) {
  const double w = quat[0], x = quat[1], y = quat[2], z = quat[3];
  LibXR::EulerAngle<float> angles;
  angles.Roll() = std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  angles.Pitch() = std::asin(std::clamp(2 * (w * y - z * x), -1., 1.));
  angles.Yaw() = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return angles;
}
}  // namespace
std::string_view firmware_control_configuration() { return imported_control::description; }
bool firmware_coupling_enabled() {
  Gimbal::Param parameters{};
  imported_control::apply(parameters);
  return parameters.yaw_disturbance.enabled;
}

struct Session::Impl {
  Runtime runtime;
  std::unique_ptr<Mid360> lidar;
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
  CMD cmd;
  bool remote_active = false;
  std::optional<RemoteInput> remote;
  std::optional<GimbalEvent> remote_gimbal_mode;
  SimMotor pitch, big, small, fold;
  std::array<SimMotor, 4> wheels;
  SimPowerBus power_bus;
  LibXR::Topic referee_topic{LibXR::Topic::FindOrCreate<Referee::ChassisPack>("chassis_ref")};
  std::unique_ptr<SuperPower> super_power;
  std::unique_ptr<PowerControl> power;
  std::unique_ptr<Chassis<Omni>> chassis_controller;
  Config config;
  Gimbal::SimulationPolicy gimbal_policy{};
  uint64_t clock_ticks = 0;
  double requested_vx = 0, requested_vy = 0, command_vx = 0, command_vy = 0, mass_kg = 0;
  bool external_command = false;
  Motion motion = Motion::Navigation;
  std::array<double, 3> body_command{};
  uint64_t command_tick = 0;
  Chassis<Omni>::Param chassis_config{};
  Omni::SimulationPolicy policy{};
  LibXR::Topic ce{LibXR::Topic::FindOrCreate<LibXR::EulerAngle<float>>("chassis_euler")};
  LibXR::Topic cg{LibXR::Topic::FindOrCreate<Eigen::Vector3f>("chassis_gyro")};
  LibXR::Topic cq{LibXR::Topic::FindOrCreate<LibXR::Quaternion<float>>("chassis_ahrs_quaternion")};
  LibXR::Topic ge{LibXR::Topic::FindOrCreate<LibXR::EulerAngle<float>>("gimbal_euler")};
  LibXR::Topic gg{LibXR::Topic::FindOrCreate<Eigen::Vector3f>("gimbal_gyro")};
  LibXR::Topic be{LibXR::Topic::FindOrCreate<LibXR::EulerAngle<float>>("big_yaw_euler")};
  LibXR::Topic bg{LibXR::Topic::FindOrCreate<Eigen::Vector3f>("base_gyro")};
  LibXR::Topic ft{LibXR::Topic::FindOrCreate<Pldx::LifterPosition>("lifter_target")};
  std::unique_ptr<Gimbal> gimbal;
  std::array<int, 4> bodies{}, dofs{};
  std::array<int, 4> joints{};
  std::array<int, 4> actuators{};
  std::array<int, 4> sensors{};
  double contact[22]{};
  int chassis = 0;
  std::unique_ptr<OmniContact> omni_contact;
  ContactUpdate update_contacts;
  uint64_t ticks = 0;
  Impl(const std::filesystem::path& file, const Config& cfg)
      : cmd(cfg.use_firmware_control ? imported_control::cmd_mode : CMD::Mode::CMD_OP_CTRL),
        config(cfg) {
    remote_active = cfg.remote_control;
    model = cfg.startup_model.load(file);
    int terrain_id = mj_name2id(model.get(), mjOBJ_NUMERIC, "sentry_terrain");
    const double terrain[] = {cfg.ramp_start,    cfg.ramp_y,      cfg.ramp_width,
                              cfg.gentle_length, cfg.main_length, cfg.platform_length,
                              cfg.gentle_deg,    cfg.main_deg};
    if (terrain_id < 0 || model->numeric_size[terrain_id] != 8)
      throw std::runtime_error("Model lacks terrain provenance; regenerate with --rebuild-xml");
    for (int i = 0; i < 8; ++i)
      if (std::abs(model->numeric_data[model->numeric_adr[terrain_id] + i] - terrain[i]) > 1e-9)
        throw std::runtime_error("XML terrain differs from simulation config; use --rebuild-xml");
    model->opt.timestep = kSimulationPeriodSeconds;
    data.reset(mj_makeData(model.get()));
    auto* spawn = model->key_qpos;
    spawn[0] = cfg.spawn_x;
    spawn[1] = cfg.spawn_y;
    spawn[2] = cfg.spawn_z;
    spawn[3] = std::cos(cfg.spawn_yaw / 2);
    spawn[4] = spawn[5] = 0;
    spawn[6] = std::sin(cfg.spawn_yaw / 2);
    mj_resetDataKeyframe(model.get(), data.get(), 0);
    mj_forward(model.get(), data.get());
    auto id = [&](mjtObj type, const char* name) {
      int v = mj_name2id(model.get(), type, name);
      if (v < 0) throw std::runtime_error(std::string("Missing model object: ") + name);
      return v;
    };
    for (int i = 0; i < 4; ++i) {
      bodies[i] = id(mjOBJ_BODY, std::array{"RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel"}[i]);
      dofs[i] = model->jnt_dofadr[id(mjOBJ_JOINT, ("360_joint" + std::to_string(i + 1)).c_str())];
      joints[i] = id(mjOBJ_JOINT,
                     std::array{"360_ref_ref1_frame", "yaw_joint1", "yaw_joint2", "yaw_joint5"}[i]);
      actuators[i] = id(mjOBJ_ACTUATOR, std::array{"motor_big_yaw", "motor_small_yaw", "motor_fold",
                                                   "motor_pitch"}[i]);
      sensors[i] =
          model->sensor_adr[id(mjOBJ_SENSOR, std::array{"big_yaw_imu_quat", "big_yaw_imu_gyro",
                                                        "gimbal_imu_quat", "gimbal_imu_gyro"}[i])];
    }
    chassis = id(mjOBJ_BODY, "chassis_turntable");
    omni_contact =
        std::make_unique<OmniContact>(model.get(), bodies, dofs, cfg.mu_long, cfg.mu_lat);
    update_contacts = [this](const mjModel* m, mjData* d) { omni_contact->prepare(m, d); };
    forward_contact_scene(model.get(), data.get(), update_contacts);
    for (int i = 0; i < model->nbody; ++i) mass_kg += model->body_mass[i];
    // Derive fixed-pose rigid-body inertias from the packaged CAD model,
    // excluding additional numerical armature from controller parameters.
    std::vector<double> mass(model->nv * model->nv);
    mj_fullM(model.get(), data.get(), mass.data());
    auto inertia = [&](int axis) {
      int d = model->jnt_dofadr[joints[axis]];
      return mass[d * model->nv + d] - model->dof_armature[d];
    };
    // The two mimic constraints impose q3 = q2 and q4 = q2. Project
    // kinetic energy onto that shared coordinate: J = a^T M a, a=(1,1,1).
    // A single diagonal for q2 omits the payload on the q4 branch. Include
    // cross terms and remove numerical armature on all three coordinates.
    const std::array fold_dofs{
        model->jnt_dofadr[joints[2]],
        model->jnt_dofadr[id(mjOBJ_JOINT, "yaw_joint3")],
        model->jnt_dofadr[id(mjOBJ_JOINT, "yaw_joint4")]};
    double fold_inertia = 0;
    for (int row : fold_dofs) {
      for (int column : fold_dofs)
        fold_inertia += mass[row * model->nv + column];
      fold_inertia -= model->dof_armature[row];
    }
    if (!(fold_inertia > 0) || !std::isfinite(fold_inertia))
      throw std::runtime_error("Invalid coupled fold inertia");
    Gimbal::Param p{};
    p.task_stack_depth = 65536;
    p.thread_priority = LibXR::Thread::Priority::LOW;
    Gimbal::ControlParam c{};
    c.yaw_smc = {.c = float(cfg.big_c),
                 .k = float(cfg.big_k),
                 .epsilon = float(cfg.big_epsilon),
                 .q = float(cfg.smc_q),
                 .p = float(cfg.smc_p),
                 .sat_boundary = float(cfg.big_boundary),
                 .ftsmc_enable = true};
    c.syaw_smc = {.c = float(cfg.small_c),
                  .k = float(cfg.small_k),
                  .epsilon = float(cfg.small_epsilon),
                  .q = float(cfg.smc_q),
                  .p = float(cfg.smc_p),
                  .sat_boundary = float(cfg.small_boundary),
                  .ftsmc_enable = true};
    c.pid_pit_angle = {.k = 1,
                       .p = float(cfg.pitch_angle_p),
                       .out_limit = float(cfg.pitch_angle_limit),
                       .cycle = true};
    c.pid_pit_omega = {.k = 1,
                       .p = float(cfg.pitch_rate_p),
                       .i = float(cfg.pitch_rate_i),
                       .i_limit = float(cfg.pitch_integral_limit),
                       .out_limit = float(cfg.pitch_torque_limit)};
    p.manual = p.auto_aim = c;
    p.j_yaw = inertia(0);
    p.j_syaw = inertia(1);
    p.j_pit = inertia(3);
    p.yaw_torque_limit_nm = cfg.big_torque_limit;
    p.syaw_torque_limit_nm = cfg.small_torque_limit;
    p.fold_torque_limit_nm = cfg.fold_limit;
    p.pitch_min_rad = cfg.pitch_min;
    p.pitch_max_rad = cfg.pitch_max;
    p.small_yaw_min_rad = -.73303829;
    p.small_yaw_max_rad = .73303829;
    p.fold_bottom_rad = 0;
    p.fold_top_rad = -cfg.fold_target;
    p.fold_tolerance_rad = kFoldTolerance;
    p.fold_ramp_rad_s = 100;
    p.manual_configuration_interlock = true;
    if (!cfg.use_firmware_control || cfg.control_overrides.contains("fold-kp")) {
      gimbal_policy.fold_hold_kp_nm_rad = cfg.fold_kp;
      gimbal_policy.fold_hold_kd_nm_s_rad = cfg.fold_kd;
    }
    gimbal_policy.pitch_position_accel_limit_rad_s2 = cfg.pitch_accel_limit;
    gimbal_policy.disturbance_during_patrol = true;
    gimbal_policy.pitch_limit = cfg.pitch_limit;
    int pitchbody = id(mjOBJ_BODY, "small_pitch");
    const double a = model->body_mass[pitchbody] * 9.81 * model->body_ipos[3 * pitchbody];
    const double b = model->body_mass[pitchbody] * 9.81 * model->body_ipos[3 * pitchbody + 2];
    p.pit_lc = std::hypot(a, b);
    p.pit_theta = std::atan2(-a, b);
    p.yaw_disturbance.enabled = cfg.coupling_ff;
    p.yaw_disturbance.filter_time_constant_s = cfg.coupling_filter;
    p.euler_topic_name = "gimbal_euler";
    p.gyro_topic_name = "gimbal_gyro";
    p.gimbal_cmd_topic_name = "gimbal_cmd";
    p.patrol = {.big_yaw_period_s = float(cfg.big_yaw_period),
                .small_yaw_amplitude_rad = float(cfg.small_yaw_amp),
                .small_yaw_period_s = float(cfg.small_yaw_period),
                .pitch_amplitude_rad = float(cfg.pitch_amp),
                .pitch_period_s = float(cfg.pitch_period),
                .pitch_turn_fraction = float(cfg.pitch_turn_fraction),
                .big_yaw_euler_topic_name = "big_yaw_euler",
                .big_yaw_gyro_topic_name = "base_gyro"};
    if (cfg.use_firmware_control) {
      p.j_fold = fold_inertia;
      const auto* small_yaw_range = model->jnt_range + 2 * joints[1];
      p.small_yaw_min_rad = small_yaw_range[0];
      p.small_yaw_max_rad = small_yaw_range[1];
      const auto small_body = model->jnt_bodyid[joints[1]];
      const auto* small_anchor = data->xanchor + 3 * joints[1];
      const auto* big_anchor = data->xanchor + 3 * joints[0];
      const auto* axis = data->xaxis + 3 * joints[1];
      const auto* center = data->subtree_com + 3 * small_body;
      mjtNum radial[3], tangent[3], offset[3];
      mju_sub3(radial, small_anchor, big_anchor);
      mju_sub3(offset, center, small_anchor);
      mju_addToScl3(radial, axis, -mju_dot3(radial, axis));
      mju_cross(tangent, axis, radial);
      const double payload_mass = model->body_subtreemass[small_body];
      p.yaw_disturbance.a_kg_m2 = payload_mass * mju_dot3(offset, radial);
      p.yaw_disturbance.b_kg_m2 = payload_mass * mju_dot3(offset, tangent);
      for (auto [axis, settings] :
           {std::pair{1, &p.syaw_lqr}, std::pair{3, &p.pitch_lqr}}) {
        const auto dof = model->jnt_dofadr[joints[axis]];
        settings->damping_nm_s_rad = model->dof_damping[dof];
        settings->coulomb_nm = model->dof_frictionloss[dof];
        settings->coulomb_velocity_rad_s = 0.01f;
      }
      imported_control::apply(p);
      apply_gimbal_overrides(p, cfg);
      config.coupling_ff = p.yaw_disturbance.enabled;
    }
    std::cerr << "CAD inertias " << p.j_yaw << ' ' << p.j_syaw << ' ' << p.j_pit << " gravity " << a
              << ' ' << b << " fold inertia " << p.j_fold << '\n';
    gimbal = std::make_unique<Gimbal>(cmd, pitch, big, small, fold, p);
    gimbal->SetSimulationPolicy(gimbal_policy);
    if (cfg.referee) super_power = std::make_unique<SuperPower>(power_bus);
    if (cfg.use_firmware_control)
      power = std::make_unique<PowerControl>(super_power.get(), kSimChassisStaticPowerLossW,
                                             kSimWheelReductionRatio);
    else
      power = std::make_unique<PowerControl>(super_power.get(), kSimChassisStaticPowerLossW);
    auto& cp = chassis_config;
    cp.chassis_param.wheel_radius = cfg.nominal_wheel_radius;
    cp.chassis_param.wheel_to_center = nominal::wheel_to_center;
    cp.chassis_param.mass_kg = mass_kg;
    cp.chassis_param.reduction_ratio = kSimWheelReductionRatio;
    cp.chassis_param.yaw_inertia_kg_m2 = mass[5 * model->nv + 5] - model->dof_armature[5];
    cp.chassis_param.rotor_speed_scale = .8;
    cp.chassis_param.variable_rotor_omega_min_rad_s = cfg.rotor_min;
    cp.chassis_param.variable_rotor_omega_max_rad_s = cfg.rotor_max;
    cp.chassis_param.variable_rotor_min_step_rad_s = cfg.rotor_step;
    cp.chassis_param.variable_rotor_max_accel_rad_s2 = cfg.rotor_accel;
    cp.chassis_param.variable_rotor_dwell_min_s = cfg.rotor_dwell_min;
    cp.chassis_param.variable_rotor_dwell_max_s = cfg.rotor_dwell_max;
    cp.chassis_param.variable_rotor_direction = cfg.rotor_direction;
    cp.pid_follow = {.k = 1, .p = 2.5f, .cycle = true};
    cp.pid_velocity_x =
        cp.pid_velocity_y = {.k = 1, .p = float(cfg.pid_velocity_p), .out_limit = 10000};
    cp.pid_omega = {.k = 1, .p = float(cfg.pid_omega_p), .out_limit = 10000};
    cp.pid_wheel_speed_0 = cp.pid_wheel_speed_1 = cp.pid_wheel_speed_2 =
        cp.pid_wheel_speed_3 = {.k = 1, .p = float(cfg.pid_wheel_p), .out_limit = 10000};
    if (cfg.use_firmware_control) {
      imported_control::apply(cp);
      apply_chassis_overrides(cp, cfg);
    }
    cp.chassis_ref_topic_name = "chassis_ref";
    cp.chassis_cmd_topic_name = "chassis_cmd";
    cp.gimbal_euler_topic_name = "chassis_euler";
    chassis_controller = std::make_unique<Chassis<Omni>>(
        &wheels[0], &wheels[1], &wheels[2], &wheels[3], nullptr, nullptr, nullptr, nullptr, &cmd,
        power.get(), nullptr, 65536, cp);
    policy.torque_limit_nm = cfg.wheel_torque_limit;
    policy.speed_limit_rad_s = cfg.wheel_speed_limit;
    policy.derate_start_rad_s = cfg.wheel_derate_start;
    policy.enabled = true;
    policy.force_limit_n = std::sqrt(2.) * mass_kg * cfg.max_acceleration;
    policy.yaw_torque_limit_nm = cp.chassis_param.yaw_inertia_kg_m2 * cfg.max_angular_acceleration;
    if (cfg.use_firmware_control) {
      const auto& limits = cp.chassis_param;
      policy.force_limit_n = limits.ff_max_force_n != 0 ? limits.ff_max_force_n
          : std::sqrt(2.) * mass_kg * limits.max_acceleration_mps2;
      policy.yaw_torque_limit_nm = limits.ff_max_torque_nm != 0 ? limits.ff_max_torque_nm
          : limits.yaw_inertia_kg_m2 * limits.max_angular_acceleration_rad_s2;
    }
    policy.power_clipping = cfg.power_clipping;
    policy.variable_rotor = cfg.variable_rotor;
    policy.rotor_seed = cfg.rotor_seed;
    policy.slope_compensation = cfg.slope_compensation;
    chassis_controller->SetSimulationPolicy(policy);
    runtime.tick(1000);
    runtime.set_time(2000);
    publish();
    feed();
    runtime.tick(2000);
    if (!remote_active)
      gimbal->GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL));
    runtime.capture_threads(false);
  }
  ~Impl() { runtime.stop(); }
  void feed() {
    if (remote_active) {
      std::optional<float> fold_pitch;
      const bool navigation_online = remote && remote->autonomy && external_command &&
          ticks - command_tick < 250;
      const bool manual_configuration = remote && !remote->autonomy &&
          remote->motion != RemoteInput::Motion::Relax && !gimbal_policy.joint_reference;
      const bool fold_at_top = std::abs(fold.feedback.position + config.fold_target) <= kFoldTolerance;
      const auto* pitch_range = model->jnt_range + 2 * joints[3];
      const double open_pitch = std::clamp(-config.fold_target, pitch_range[0], pitch_range[1]);
      const bool pitch_at_top =
          std::abs(pitch.feedback.position - (kCadPitchEncoderZero - open_pitch)) < kStowedAxisTolerance;
      if (manual_configuration &&
          (remote->folded || !fold_at_top ||
           (gimbal_policy.manual_fold_pitch_rad && !pitch_at_top))) {
        const double nominal_pitch = fold_at_top ? open_pitch
            : std::abs(fold.feedback.position) < kFoldTolerance ? 0.0 : fold.feedback.position;
        fold_pitch = kCadPitchEncoderZero - std::clamp(nominal_pitch, pitch_range[0], pitch_range[1]);
      }
      if (gimbal_policy.manual_fold_pitch_rad != fold_pitch) {
        gimbal_policy.manual_fold_pitch_rad = fold_pitch;
        gimbal->SetSimulationPolicy(gimbal_policy);
      }
      CMD::Data rc{};
      std::optional<GimbalEvent> mode;
      if (remote) {
        rc.chassis_online = rc.gimbal_online = true;
        rc.remote.enabled = true;
        rc.remote.mode = remote->autonomy ? CMD::Mode::CMD_AUTO_CTRL : CMD::Mode::CMD_OP_CTRL;
        rc.remote.gimbal_mode = remote->vision ? CMD::Mode::CMD_AUTO_CTRL : CMD::Mode::CMD_OP_CTRL;
        rc.remote.folded = remote->folded;
        if (remote->motion == RemoteInput::Motion::Follow)
          rc.remote.motion = CMD::ChassisMotion::FOLLOW;
        else if (remote->motion == RemoteInput::Motion::Rotor)
          rc.remote.motion = CMD::ChassisMotion::ROTOR;
        // ET08A always supplies all four channels. CMD chooses RC or AI for
        // the chassis independently of the gimbal, including its RC fallback.
        rc.chassis.vx = remote->lateral;
        rc.chassis.vy = remote->forward;
        rc.chassis.wz = remote->yaw;
        rc.gimbal.yaw = remote->yaw;
        rc.gimbal.pit = remote->pitch;
        mode = remote->vision ? GimbalEvent::SET_VISION_AUTO_AIM : GimbalEvent::SET_MODE_COMMON;
      }
      CMD::Data ai{};
      ai.chassis_online = navigation_online;
      if (remote && remote->autonomy && external_command) {
        ai.chassis_motion = motion == Motion::Rotor ? CMD::ChassisMotion::NAVIGATION_ROTOR
                                                   : CMD::ChassisMotion::NAVIGATION;
      }
      if (ai.chassis_online) {
        const double yaw = euler(data->qpos + 3).Yaw();
        ai.chassis.vx = std::sin(yaw) * command_vx - std::cos(yaw) * command_vy;
        ai.chassis.vy = std::cos(yaw) * command_vx + std::sin(yaw) * command_vy;
        ai.chassis.wz = body_command[2];
      }
      cmd.FeedRC(rc);
      cmd.FeedAI(ai);
      if (mode && mode != remote_gimbal_mode) gimbal->GetEvent().Active(static_cast<uint32_t>(*mode));
      remote_gimbal_mode = mode;
      return;
    }
    const bool rotor_requested =
        !external_command || (motion == Motion::Rotor && ticks - command_tick < 250);
    const bool variable_rotor = config.variable_rotor && rotor_requested;
    if (policy.variable_rotor != variable_rotor) {
      policy.variable_rotor = variable_rotor;
      chassis_controller->SetSimulationPolicy(policy);
    }
    CMD::Data rc{}, ai{};
    rc.chassis_online = rc.gimbal_online = true;
    rc.remote.enabled = true;
    rc.remote.mode = rc.remote.gimbal_mode = CMD::Mode::CMD_AUTO_CTRL;
    rc.remote.motion = CMD::ChassisMotion::ROTOR;
    ai.gimbal_online = ai.chassis_online = true;
    ai.chassis_motion =
        rotor_requested ? CMD::ChassisMotion::NAVIGATION_ROTOR : CMD::ChassisMotion::NAVIGATION;
    auto angles = euler(data->qpos + 3);
    const double yaw = angles.Yaw(), c = std::cos(yaw), s = std::sin(yaw);
    const double body_x = c * command_vx + s * command_vy,
                 body_y = -s * command_vx + c * command_vy;
    ai.chassis.vx = -body_y;
    ai.chassis.vy = body_x;
    ai.chassis.wz = external_command ? body_command[2] : config.spin * std::min(1., ticks * kSimulationPeriodSeconds);
    cmd.FeedRC(rc);
    cmd.SetCtrlMode(CMD::Mode::CMD_AUTO_CTRL);
    cmd.FeedAI(ai);
  }

  void publish() {
    auto* m = model.get();
    auto* d = data.get();
    const uint64_t time = runtime.now();
    if (config.referee) {
      Referee::ChassisPack input{};
      input.rs.chassis_power_limit = config.referee->power_limit_w;
      input.power_buffer = config.referee->energy_buffer_j;
      input.robot_status_received = input.power_heat_received = true;
      input.robot_status_received_time_ms = input.power_heat_received_time_ms = time / 1000;
      referee_topic.Publish(input);
    }
    auto feedback = [&](SimMotor& motor, int i, double sign, double offset) {
      motor.sample(sign * d->qpos[m->jnt_qposadr[joints[i]]] + offset,
                   sign * d->qvel[m->jnt_dofadr[joints[i]]], time);
    };
    feedback(big, 0, 1, -kCadNormalYaw);
    feedback(small, 1, 1, 0);
    feedback(fold, 2, -1, 0);
    feedback(pitch, 3, -1, kCadPitchEncoderZero);
    auto big_angles = euler(d->sensordata + sensors[0]);
    auto gimbal_angles = euler(d->sensordata + sensors[2]);
    Eigen::Vector3f big_rates, gimbal_rates;
    for (int i = 0; i < 3; ++i) {
      big_rates[i] = d->sensordata[sensors[1] + i];
      gimbal_rates[i] = d->sensordata[sensors[3] + i];
    }
    be.Publish(big_angles);
    bg.Publish(big_rates);
    ge.Publish(gimbal_angles);
    gg.Publish(gimbal_rates);
    auto top = Pldx::LifterPosition::TOP;
    if (remote_active && !gimbal_policy.joint_reference &&
        fold.feedback.position < -config.fold_target * .5)
      top = Pldx::LifterPosition::BOTTOM;
    ft.Publish(top);
    auto chassis_angles = euler(d->qpos + 3);
    ce.Publish(chassis_angles);
    LibXR::Quaternion<float> quaternion(d->qpos[3], d->qpos[4], d->qpos[5], d->qpos[6]);
    cq.Publish(quaternion);
    double velocity[6];
    mj_objectVelocity(m, d, mjOBJ_BODY, chassis, velocity, 1);
    Eigen::Vector3f chassis_rates(velocity[0], velocity[1], velocity[2]);
    cg.Publish(chassis_rates);
    // Production order LF/LB/RB/RF, rotor side, opposite CAD axle signs.
    for (int i = 0; i < 4; ++i) {
      int cad = (i + 1) % 4;
      wheels[i].sample(0, -d->qvel[dofs[cad]] * kSimWheelReductionRatio, time);
      if (config.use_firmware_control) wheels[i].feedback.torque /= kSimWheelReductionRatio;
    }
  }
  void step() {
    if (external_command) {
      if (ticks - command_tick >= 250) body_command = {};
      double yaw = euler(data->qpos + 3).Yaw();
      requested_vx = std::cos(yaw) * body_command[0] - std::sin(yaw) * body_command[1];
      requested_vy = std::sin(yaw) * body_command[0] + std::cos(yaw) * body_command[1];
    }
    auto shaped = Pldx::ChassisControl::ShapeTranslation(
        {command_vx, command_vy}, {requested_vx, requested_vy}, config.move_accel,
        config.move_decel, .001);
    command_vx = shaped[0];
    command_vy = shaped[1];
    runtime.set_time((clock_ticks + 3) * 1000);
    publish();
    feed();
    runtime.tick(runtime.now());
    for (int i = 0; i < 4; ++i) data->ctrl[(i + 1) % 4] = -wheels[i].command.torque;
    data->ctrl[actuators[0]] = big.command.torque;
    data->ctrl[actuators[1]] = small.command.torque;
    data->ctrl[actuators[2]] = -fold.command.torque;
    data->ctrl[actuators[3]] = -pitch.command.torque;
    if (config.kinematic) {
      auto reference = gimbal->GetTrackingStatus();
      auto diagnostics = chassis_controller->GetDiagnostics();
      auto* m = model.get();
      auto* d = data.get();
      double yaw = euler(d->qpos + 3).Yaw() + diagnostics.setpoint.wz_rad_s * .001;
      d->qpos[0] += command_vx * .001;
      d->qpos[1] += command_vy * .001;
      d->qpos[3] = std::cos(yaw / 2);
      d->qpos[4] = d->qpos[5] = 0;
      d->qpos[6] = std::sin(yaw / 2);
      d->qpos[m->jnt_qposadr[joints[0]]] = reference.big_yaw_rad - yaw + kCadNormalYaw;
      d->qpos[m->jnt_qposadr[joints[1]]] =
          std::remainder(reference.yaw_rad - reference.big_yaw_rad, 2 * M_PI);
      d->qpos[m->jnt_qposadr[joints[2]]] = config.fold_target;
      for (const char* name : {"yaw_joint3", "yaw_joint4"})
        d->qpos[m->jnt_qposadr[mj_name2id(m, mjOBJ_JOINT, name)]] = config.fold_target;
      d->qpos[m->jnt_qposadr[joints[3]]] = -config.fold_target - reference.pitch_rad;
      mju_zero(d->qvel, m->nv);
      d->qvel[0] = command_vx;
      d->qvel[1] = command_vy;
      d->qvel[5] = diagnostics.setpoint.wz_rad_s;
      for (int i = 0; i < 4; ++i) {
        int cad = (i + 1) % 4;
        d->qvel[dofs[cad]] = -diagnostics.omega[i];
      }
      mju_zero(d->ctrl, m->nu);
      mj_forward(m, d);
      ++ticks;
      ++clock_ticks;
      d->time = ticks * kSimulationPeriodSeconds;
      return;
    }
    mju_zero(data->qfrc_applied, model->nv);
    for (int dof : dofs) data->qfrc_applied[dof] = -config.rolling_resistance * data->qvel[dof];
    step_contact_scene(model.get(), data.get(), update_contacts);
    omni_contact->measure(model.get(), data.get(), chassis, contact);
    ++ticks;
    ++clock_ticks;
    data->time = ticks * kSimulationPeriodSeconds;
  }
};
Session::Session(const std::filesystem::path& model, const Config& config)
    : impl_(std::make_unique<Impl>(model, config)) {
  if (config.lidar_enabled) {
    const auto source = config.startup_model.ready()
                            ? std::filesystem::path("mjb:" + config.startup_model.path())
                            : model;
    impl_->lidar = std::make_unique<Mid360>(impl_->model.get(), config.lidar_pattern,
                                           config.lidar_backend, source, config.lidar_python,
                                           config.lidar_worker, config.lidar_segments);
    impl_->lidar->update(impl_->model.get(), impl_->data.get());
  }
}
Session::~Session() = default;
void Session::step() {
  impl_->step();
  if (impl_->lidar) impl_->lidar->update(impl_->model.get(), impl_->data.get());
}
void Session::forward() {
  auto& p = *impl_;
  forward_contact_scene(p.model.get(), p.data.get(), p.update_contacts);
  p.omni_contact->measure(p.model.get(), p.data.get(), p.chassis, p.contact);
}
const Mid360* Session::lidar() const { return impl_->lidar.get(); }
void Session::reset() {
  auto& p = *impl_;
  mj_resetDataKeyframe(p.model.get(), p.data.get(), 0);
  forward();
  p.ticks = 0;
  p.remote.reset();
  p.remote_gimbal_mode.reset();
  p.body_command = {};
  p.command_tick = 0;
  p.motion = Motion::Navigation;
  if (p.lidar) {
    p.lidar->reset();
    p.lidar->update(p.model.get(), p.data.get());
  }
  p.requested_vx = p.requested_vy = p.command_vx = p.command_vy = 0;
  for (auto* motor : {&p.pitch, &p.big, &p.small, &p.fold, &p.wheels[0], &p.wheels[1], &p.wheels[2],
                      &p.wheels[3]}) {
    motor->feedback = {};
    motor->feedback.state = 1;
    motor->command = {};
  }
  std::fill(std::begin(p.contact), std::end(p.contact), 0);
  p.gimbal->ResetSimulationState();
  clear_posture();
  if (p.remote_active) {
    clear_navigation_command();
  }
  p.chassis_controller->ResetSimulationState();
  p.power->ResetSimulationState();
  p.runtime.set_time((p.clock_ticks + 3) * 1000);
  ++p.clock_ticks;
  p.publish();
  p.feed();
  p.runtime.tick(p.runtime.now());
  if (!p.remote_active)
    p.gimbal->GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL));
}
void Session::freeze_patrol(bool enabled) {
  auto& p = *impl_;
  p.gimbal_policy.freeze_patrol = enabled;
  p.gimbal->SetSimulationPolicy(p.gimbal_policy);
}
void Session::posture(double big_yaw, double small_yaw, double fold, double pitch) {
  for (double angle : {big_yaw, small_yaw, fold, pitch})
    if (!std::isfinite(angle)) throw std::runtime_error("Non-finite posture target");
  auto& p = *impl_;
  // A normal navigation posture must release aiming back to the RC/vision
  // selection. Full joint references are only needed during configuration
  // transitions; otherwise the ROS sequencer would overwrite the right stick.
  if (p.remote_active && fold <= p.config.fold_target + .01 && pitch >= 1.59) {
    clear_posture();
    return;
  }
  p.gimbal_policy.joint_reference = Gimbal::SimulationJointReference{
      float(big_yaw - kCadNormalYaw), float(small_yaw), float(kCadPitchEncoderZero - pitch), float(-fold)};
  // CAD posture uses the physical joint travel, not the normal aiming window.
  p.gimbal_policy.pitch_limit = false;
  p.gimbal->SetSimulationPolicy(p.gimbal_policy);
}
void Session::pitch_limit(bool enabled) {
  auto& p = *impl_;
  p.config.pitch_limit = enabled;
  p.gimbal_policy.pitch_limit = enabled && !p.gimbal_policy.joint_reference;
  p.gimbal->SetSimulationPolicy(p.gimbal_policy);
}
void Session::kinematic(bool enabled) {
  impl_->config.kinematic = enabled;
  reset();
}
void Session::command(double vx, double vy) {
  impl_->external_command = false;
  impl_->requested_vx = vx;
  impl_->requested_vy = vy;
}
void FirmwareGamepad::apply(Session& sim) const {
  if (engaged_) sim.remote_input(input_);
}
void Session::command_body(double vx, double vy, double wz, Motion mode) {
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
    throw std::invalid_argument("Body velocity must be finite");
  impl_->external_command = true;
  impl_->body_command = {vx, vy, wz};
  impl_->motion = mode;
  impl_->command_tick = impl_->ticks;
}
void Session::remote_input(std::optional<RemoteInput> input) {
  if (input) {
    for (float axis : {input->forward, input->lateral, input->yaw, input->pitch})
      if (!std::isfinite(axis) || std::abs(axis) > 1.f) {
        input.reset();
        break;
      }
  }
  const auto active = [](const auto& remote) {
    return remote && remote->autonomy && remote->motion != RemoteInput::Motion::Relax;
  };
  if (input && !impl_->remote_active) {
    impl_->remote_active = true;
    clear_navigation_command();
    clear_posture();
  }
  if (active(input) != active(impl_->remote)) {
    clear_navigation_command();
    clear_posture();
  }
  impl_->remote = input;
}
void Session::clear_navigation_command() {
  auto& p = *impl_;
  p.external_command = false;
  p.body_command = {};
  p.requested_vx = p.requested_vy = p.command_vx = p.command_vy = 0;
}
void Session::clear_posture() {
  auto& p = *impl_;
  p.gimbal_policy.joint_reference.reset();
  p.gimbal_policy.pitch_limit = p.config.pitch_limit;
  p.gimbal->SetSimulationPolicy(p.gimbal_policy);
}
void Session::rotor(double spin, bool variable) {
  auto& p = *impl_;
  p.config.spin = spin;
  p.config.variable_rotor = variable;
  p.policy.variable_rotor = variable;
  p.chassis_controller->SetSimulationPolicy(p.policy);
}
void Session::coupling(bool enabled) { impl_->gimbal->SetYawDisturbanceEnabled(enabled); }
void Session::slope_compensation(bool enabled) {
  auto& p = *impl_;
  p.policy.slope_compensation = enabled;
  p.chassis_controller->SetSimulationPolicy(p.policy);
}
void Session::place_on_slope(double degrees) {
  auto& p = *impl_;
  if (std::abs(degrees - p.config.main_deg) > 1e-9)
    throw std::invalid_argument(
        "Slope placement angle differs from model terrain; rebuild with matching config");
  const double angle = degrees * M_PI / 180;

  p.data->qpos[0] = p.config.ramp_start + p.config.gentle_length + p.config.main_length / 2;
  p.data->qpos[1] = p.config.ramp_y;
  // At fixed x, vertical clearance projects onto the ramp normal by cos(angle).
  p.data->qpos[2] = std::tan(p.config.gentle_deg * M_PI / 180) * p.config.gentle_length +
                    std::tan(angle) * p.config.main_length / 2 + .037 / std::cos(angle);
  p.data->qpos[3] = std::cos(angle / 2);
  p.data->qpos[4] = 0;
  p.data->qpos[5] = -std::sin(angle / 2);
  p.data->qpos[6] = 0;
  forward();
  if (p.lidar) {
    p.lidar->reset();
    p.lidar->update(p.model.get(), p.data.get());
  }
}
mjModel* Session::model() const { return impl_->model.get(); }
mjData* Session::data() const { return impl_->data.get(); }
Sample Session::sample() const {
  const auto& p = *impl_;
  Sample s;
  s.time = p.ticks * kSimulationPeriodSeconds;
  auto angles = euler(p.data->sensordata + p.sensors[2]);
  auto ba = euler(p.data->sensordata + p.sensors[0]);
  auto ca = euler(p.data->qpos + 3);
  s.pitch = -angles.Pitch();
  s.big_yaw_joint = p.data->qpos[p.model->jnt_qposadr[p.joints[0]]];
  s.fold_joint = p.data->qpos[p.model->jnt_qposadr[p.joints[2]]];
  s.pitch_joint = p.data->qpos[p.model->jnt_qposadr[p.joints[3]]];
  s.pitch_linkage = s.fold_joint + s.pitch_joint;
  s.yaw = angles.Yaw();
  s.big_yaw = ba.Yaw();
  s.roll = ca.Roll();
  s.tilt = ca.Pitch();
  auto reference = p.gimbal->GetTrackingStatus();
  s.pitch_ref = reference.pitch_rad;
  s.big_ref = reference.big_yaw_rad;
  s.relative_ref = std::remainder(reference.yaw_rad - reference.big_yaw_rad, 2 * M_PI);
  s.relative_yaw = p.data->qpos[p.model->jnt_qposadr[p.joints[1]]];
  s.request_vx = p.requested_vx;
  s.request_vy = p.requested_vy;
  s.yaw_ref = reference.yaw_rad;
  s.x = p.data->qpos[0];
  s.y = p.data->qpos[1];
  s.vx = p.data->qvel[0];
  s.vy = p.data->qvel[1];
  s.wz = p.data->qvel[5];
  s.cmd_vx = p.command_vx;
  s.cmd_vy = p.command_vy;
  s.mass = p.mass_kg;
  s.radius = kWheelRadius;
  for (int i = 0; i < 8; ++i) s.torque[i] = p.data->ctrl[i];
  for (int axis = 0; axis < 4; ++axis) {
    s.joint_rate[axis] = p.data->qvel[p.model->jnt_dofadr[p.joints[axis]]];
    s.joint_torque[axis] = p.data->actuator_force[p.actuators[axis]];
  }
  const auto power_model = p.power->GetPowerControlData();
  s.power_budget = power_model.effective_budget_w;
  s.power_requested = power_model.requested_predicted_power_w;
  s.power_limited = power_model.limited_predicted_power_w;
  s.referee_power_online = power_model.referee_power_limit_online;
  s.power_clipping_active = p.policy.power_clipping && !p.config.kinematic &&
                            power_model.motor_input_valid && power_model.is_power_limited;
  s.power = kSimChassisStaticPowerLossW;
  for (int i = 0; i < 4; ++i) {
    // Evaluate the shared electrical-power model at the final wheel-side output.
    // Signed mechanical power credits regeneration; losses remain positive.
    const double wheel_rpm = p.data->qvel[p.dofs[i]] * 30.0 / M_PI;
    s.power += calculate_motor_model_power(s.torque[i], wheel_rpm, 1.0f,
                                          power_model.m3508_speed_loss,
                                          power_model.m3508_torque_square_loss);
  }
  auto diagnostics = p.chassis_controller->GetDiagnostics();
  s.cmd_wz = diagnostics.setpoint.wz_rad_s;
  s.rotor_transition = diagnostics.rotor_transition;
  s.slope_enabled = p.policy.slope_compensation;
  const double* rotation = p.data->xmat + 9 * p.chassis;
  const double up_x = rotation[6], up_y = rotation[7];
  s.gravity_forward = -s.mass * 9.81 * up_x;
  s.gravity_left = -s.mass * 9.81 * up_y;
  s.slope_gain = diagnostics.slope_gain;
  s.comp_forward = diagnostics.slope_force[0];
  s.comp_left = diagnostics.slope_force[1];
  for (int i = 0; i < 4; ++i) {
    int cad = (i + 1) % 4;
    s.compensation[cad] = -diagnostics.slope_torque[i];
    s.wheel_speed_saturated |= std::abs(p.data->qvel[p.dofs[cad]]) >= p.policy.speed_limit_rad_s;
  }
  s.force_saturated = diagnostics.force_saturated;
  s.yaw_torque_saturated = diagnostics.yaw_torque_saturated;
  for (int i = 0; i < 4; ++i) {
    s.slip[i] = p.contact[10 + i];
    s.normal[i] = p.contact[14 + i];
  }
  return s;
}
}  // namespace sentry
