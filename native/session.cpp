#include "contact_kernel.hpp"

#include "session.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "Chassis.hpp"
#include "Gimbal.hpp"
#include "runtime.hpp"
#include "static_scene.hpp"

namespace sentry {
namespace {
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
struct Session::Impl {
  Runtime runtime;
  std::unique_ptr<Mid360> lidar;
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
  CMD cmd;
  SimMotor pitch, big, small, fold;
  std::array<SimMotor, 4> wheels;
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
  double contact_param[15] = {.06298,
                              .9,
                              .05,
                              10000,
                              200,
                              .01,
                              .01,
                              1.5,
                              0,
                              3,
                              2,
                              3,
                              2,
                              std::tan(3 * M_PI / 180),
                              std::tan(12 * M_PI / 180)};
  int chassis = 0;
  bool scene_contact = false;
  bool static_scene = false;
  uint64_t ticks = 0;
  Impl(const std::filesystem::path& file, const Config& cfg) : config(cfg) {
    model = cfg.startup_model.load(file);
    scene_contact = mj_name2id(model.get(), mjOBJ_NUMERIC, "sentry_scene") >= 0;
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
    static_scene = has_static_scene(model.get());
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
    for (int i = 0; i < model->nbody; ++i) mass_kg += model->body_mass[i];
    contact_param[1] = cfg.mu_long;
    contact_param[2] = cfg.mu_lat;
    contact_param[3] = cfg.contact_k;
    contact_param[4] = cfg.contact_c;
    contact_param[5] = cfg.slip_epsilon;
    contact_param[6] = cfg.rolling_resistance;
    contact_param[7] = cfg.ramp_start;
    contact_param[8] = cfg.ramp_y;
    contact_param[9] = cfg.ramp_width;
    contact_param[10] = cfg.gentle_length;
    contact_param[11] = cfg.main_length;
    contact_param[12] = cfg.platform_length;
    contact_param[13] = std::tan(cfg.gentle_deg * M_PI / 180);
    contact_param[14] = std::tan(cfg.main_deg * M_PI / 180);
    // Derive fixed-pose rigid-body inertias from the packaged CAD model,
    // excluding additional numerical armature from controller parameters.
    std::vector<double> mass(model->nv * model->nv);
    mj_fullM(model.get(), data.get(), mass.data());
    auto inertia = [&](int axis) {
      int d = model->jnt_dofadr[joints[axis]];
      return mass[d * model->nv + d] - model->dof_armature[d];
    };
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
    p.fold_tolerance_rad = .1;
    p.fold_ramp_rad_s = 100;
    gimbal_policy.fold_hold_kp_nm_rad = cfg.fold_kp;
    gimbal_policy.fold_hold_kd_nm_s_rad = cfg.fold_kd;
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
    std::cerr << "CAD inertias " << p.j_yaw << ' ' << p.j_syaw << ' ' << p.j_pit << " gravity " << a
              << ' ' << b << '\n';
    gimbal = std::make_unique<Gimbal>(cmd, pitch, big, small, fold, p);
    gimbal->SetSimulationPolicy(gimbal_policy);
    power = std::make_unique<PowerControl>(nullptr);
    auto& cp = chassis_config;
    cp.chassis_param.wheel_radius = cfg.nominal_wheel_radius;
    cp.chassis_param.wheel_to_center = nominal::wheel_to_center;
    cp.chassis_param.mass_kg = mass_kg;
    cp.chassis_param.reduction_ratio = 19;
    cp.chassis_param.yaw_inertia_kg_m2 = mass[5 * model->nv + 5] - model->dof_armature[5];
    cp.chassis_param.rotor_speed_scale = .8;
    cp.chassis_param.variable_rotor_omega_min_rad_s = cfg.rotor_min;
    cp.chassis_param.variable_rotor_omega_max_rad_s = cfg.rotor_max;
    cp.chassis_param.variable_rotor_min_step_rad_s = cfg.rotor_step;
    cp.chassis_param.variable_rotor_max_accel_rad_s2 = cfg.rotor_accel;
    cp.chassis_param.variable_rotor_dwell_min_s = cfg.rotor_dwell_min;
    cp.chassis_param.variable_rotor_dwell_max_s = cfg.rotor_dwell_max;
    cp.chassis_param.variable_rotor_direction = cfg.rotor_direction;
    cp.pid_velocity_x =
        cp.pid_velocity_y = {.k = 1, .p = float(cfg.pid_velocity_p), .out_limit = 10000};
    cp.pid_omega = {.k = 1, .p = float(cfg.pid_omega_p), .out_limit = 10000};
    cp.pid_wheel_speed_0 = cp.pid_wheel_speed_1 = cp.pid_wheel_speed_2 =
        cp.pid_wheel_speed_3 = {.k = 1, .p = float(cfg.pid_wheel_p), .out_limit = 10000};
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
    gimbal->GetEvent().Active(static_cast<uint32_t>(GimbalEvent::SET_MODE_AUTOPATROL));
    runtime.capture_threads(false);
  }
  ~Impl() { runtime.stop(); }
  void feed() {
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
    auto feedback = [&](SimMotor& motor, int i, double sign, double offset) {
      motor.sample(sign * d->qpos[m->jnt_qposadr[joints[i]]] + offset,
                   sign * d->qvel[m->jnt_dofadr[joints[i]]], time);
    };
    feedback(big, 0, 1, -M_PI / 4);
    feedback(small, 1, 1, 0);
    feedback(fold, 2, -1, 0);
    feedback(pitch, 3, -1, 1.6);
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
      wheels[i].sample(0, -d->qvel[dofs[cad]] * 19, time);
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
      d->qpos[m->jnt_qposadr[joints[0]]] = reference.big_yaw_rad - yaw + M_PI / 4;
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
    {
      mju_zero(data->qfrc_applied, model->nv);
      if (scene_contact) {
        double surfaces[16]{};
        const mjtByte groups[6] = {0, 0, 1, 0, 0, 0};
        const mjtNum direction[3] = {0, 0, -1};
        for (int wheel = 0; wheel < 4; ++wheel) {
          const auto* axle = data->xpos + 3 * bodies[wheel];
          const mjtNum origin[3] = {axle[0], axle[1], axle[2] + .02};
          int geom = -1;
          mjtNum normal[3]{};
          double distance = mj_ray(model.get(), data.get(), origin, direction, groups, 1, -1,
                                   &geom, normal);
          surfaces[4 * wheel] = distance >= 0 && normal[2] > .05 ? origin[2] - distance : -1e6;
          for (int axis = 0; axis < 3; ++axis)
            surfaces[4 * wheel + axis + 1] = distance >= 0 ? normal[axis] : direction[axis] * -1;
        }
        contact_forces_on_surfaces(data->xmat, data->xpos, data->xipos, data->subtree_com,
                                   data->cvel, data->qvel, bodies.data(), dofs.data(), chassis,
                                   contact_param, surfaces, contact);
      } else {
        contact_forces(data->xmat, data->xpos, data->xipos, data->subtree_com, data->cvel,
                       data->qvel, bodies.data(), dofs.data(), chassis, contact_param, contact);
      }
      mj_applyFT(model.get(), data.get(), contact, contact + 3, data->xipos + 3 * chassis, chassis,
                 data->qfrc_applied);
      for (int i = 0; i < 4; ++i) data->qfrc_applied[dofs[i]] += contact[6 + i];
      if (static_scene) step_static_scene(model.get(), data.get());
      else mj_step(model.get(), data.get());
    }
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
  if (p.static_scene) forward_static_scene(p.model.get(), p.data.get());
  else mj_forward(p.model.get(), p.data.get());
}
const Mid360* Session::lidar() const { return impl_->lidar.get(); }
void Session::reset() {
  auto& p = *impl_;
  mj_resetDataKeyframe(p.model.get(), p.data.get(), 0);
  mj_forward(p.model.get(), p.data.get());
  p.ticks = 0;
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
  p.chassis_controller->ResetSimulationState();
  p.power->ResetSimulationState();
  p.runtime.set_time((p.clock_ticks + 3) * 1000);
  ++p.clock_ticks;
  p.publish();
  p.feed();
  p.runtime.tick(p.runtime.now());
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
  p.gimbal_policy.joint_reference = Gimbal::SimulationJointReference{
      float(big_yaw - M_PI / 4), float(small_yaw), float(1.6 - pitch), float(-fold)};
  p.gimbal->SetSimulationPolicy(p.gimbal_policy);
}
void Session::pitch_limit(bool enabled) {
  auto& p = *impl_;
  p.gimbal_policy.pitch_limit = enabled;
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
void Session::command_body(double vx, double vy, double wz, Motion mode) {
  if (!std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(wz))
    throw std::invalid_argument("Body velocity must be finite");
  impl_->external_command = true;
  impl_->body_command = {vx, vy, wz};
  impl_->motion = mode;
  impl_->command_tick = impl_->ticks;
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
  p.contact_param[14] = std::tan(angle);
  p.data->qpos[0] = p.config.ramp_start + p.config.gentle_length + p.config.main_length / 2;
  p.data->qpos[1] = p.config.ramp_y;
  p.data->qpos[2] = p.contact_param[13] * p.config.gentle_length +
                    std::tan(angle) * p.config.main_length / 2 + .037 * std::cos(angle);
  p.data->qpos[3] = std::cos(angle / 2);
  p.data->qpos[4] = 0;
  p.data->qpos[5] = -std::sin(angle / 2);
  p.data->qpos[6] = 0;
  mj_forward(p.model.get(), p.data.get());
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
  s.radius = p.contact_param[0];
  for (int i = 0; i < 8; ++i) s.torque[i] = p.data->ctrl[i];
  for (int i = 0; i < 4; ++i) s.power += std::abs(s.torque[i] * p.data->qvel[p.dofs[i]]);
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
