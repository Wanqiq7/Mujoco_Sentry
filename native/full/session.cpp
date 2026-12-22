#include "session.hpp"

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <utility>

#include "contact_trace.hpp"
#include "convoy.hpp"
#include "host_wire.hpp"
#include "omni_contact.hpp"
#include "plant.hpp"
#include "process.hpp"
#include "sdl_gamepad.hpp"
#include "static_scene.hpp"

namespace sentry {
namespace {
constexpr RemoteInput kNoGamepadReceiver{
    .motion = RemoteInput::Motion::Follow,
    .autonomy = true,
    .switch_c = RemoteInput::SwitchPosition::Up};

double angle(const double* q, int axis) {
  if (axis == 0)
    return std::atan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2]));
  if (axis == 1) return std::asin(std::clamp(2 * (q[0] * q[2] - q[3] * q[1]), -1., 1.));
  return std::atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}
int id(const mjModel* m, mjtObj type, const char* name) {
  int n = mj_name2id(m, type, name);
  if (n < 0) throw std::runtime_error(std::string("Missing ") + name);
  return n;
}
}  // namespace
std::string_view firmware_control_configuration() {
  return "official XRobot application; virtual MC02; UDS lockstep";
}

struct Session::Impl {
  Config config;
  StartupModel::Model model{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data{nullptr, mj_deleteData};
  std::unique_ptr<full::Plant> plant;
  std::unique_ptr<full::Process> application;
  std::unique_ptr<Mid360> lidar;
  std::unique_ptr<OmniContact> contact;
  std::optional<ContactTrace> trace;
  ContactUpdate update;
  // Only step_with_sensors prepares this cache. Model topology and material
  // changes through the diagnostic raw pointers require an explicit forward().
  // Public state/option edits are detected; controls and applied forces are
  // deliberately excluded because their stages always execute again.
  static constexpr unsigned prepared_fields = mjSTATE_TIME | mjSTATE_QPOS | mjSTATE_QVEL |
                                              mjSTATE_EQ_ACTIVE | mjSTATE_MOCAP_POS |
                                              mjSTATE_MOCAP_QUAT;
  bool forward_prepared = false;
  std::vector<mjtNum> prepared_state, current_state;
  mjOption prepared_options{};
  bool supports_reuse() const {
    const auto* m = model.get();
    return !config.kinematic && m->opt.integrator == mjINT_IMPLICITFAST && !m->opt.enableflags &&
           !m->na && !m->nhistory && !m->nplugin && !mjcb_passive && !mjcb_control &&
           !mjcb_sensor && !mjcb_contactfilter;
  }
  bool reusable_forward() {
    if (!forward_prepared || !supports_reuse() ||
        std::memcmp(&prepared_options, &model->opt, sizeof(mjOption)))
      return false;
    mj_getState(model.get(), data.get(), current_state.data(), prepared_fields);
    return current_state == prepared_state;
  }
  void remember_forward() {
    // Never prepare under unsupported callbacks, even if they are removed
    // before the next step (e.g. a temporary contact filter).
    forward_prepared = supports_reuse();
    if (!forward_prepared) return;
    mj_getState(model.get(), data.get(), prepared_state.data(), prepared_fields);
    prepared_options = model->opt;
  }
  std::array<Patrol, 4> convoy{};
  unsigned active_goal = 0;
  int traffic_drive = -1;
  const mjtNum* traffic_motion = nullptr;
  uint64_t ticks = 0;
  uint32_t tasks = 0;
  std::array<int, 4> joints{}, actuators{}, bodies{}, dofs{};
  std::optional<RemoteInput> remote;
  bool hold_patrol = false;
  std::array<double, 3> velocity{};
  std::optional<std::array<double, 4>> posture_target;
  bool world_command = false, navigation_pending = false, navigation_valid = false,
       remote_active = false;
  Motion motion = Motion::Navigation;
  std::array<double, 3> imu_accel{};
  double contact_values[22]{}, mass = 0;
  int imu_site, imu_accel_adr, chassis;
  void reset_physics() {
    mj_resetDataKeyframe(model.get(), data.get(), 0);
    active_goal = 0;
    const auto index = mj_name2id(model.get(), mjOBJ_NUMERIC, "convoy_start");
    if (index >= 0) {
      const auto start = model->numeric_data[model->numeric_adr[index]];
      for (size_t i = 0; i < convoy.size(); ++i)
        convoy[i].reset(model.get(), cart_names[i], static_cast<int>(start));
    }
    // The static scene path reuses flex vertices and collision BVHs from mjData.
    // Populate them once after each reset, including the initial spawn.
    if (model->nflex) mj_forward(model.get(), data.get());
  }
  explicit Impl(const std::filesystem::path& file, const Config& c) : config(c) {
    if (c.kinematic || !c.control_overrides.empty())
      throw std::runtime_error(
          "Full firmware requires dynamics and its formal application parameters");
    if (file.extension() == ".mjb")
      model.reset(mj_loadModel(file.c_str(), nullptr));
    else
      model = c.startup_model.load(file);
    if (!model) throw std::runtime_error("Cannot load startup physics model");
    model->opt.timestep = kSimulationPeriodSeconds;
    prepared_state.resize(mj_stateSize(model.get(), prepared_fields));
    current_state.resize(prepared_state.size());
    for (auto name : {"rotor_left", "rotor_right", "feeder"})
      (void)id(model.get(), mjOBJ_JOINT, name);
    auto* spawn = model->key_qpos;
    spawn[0] = c.spawn_x;
    spawn[1] = c.spawn_y;
    spawn[2] = c.spawn_z;
    spawn[3] = std::cos(c.spawn_yaw / 2);
    spawn[4] = spawn[5] = 0;
    spawn[6] = std::sin(c.spawn_yaw / 2);
    data.reset(mj_makeData(model.get()));
    reset_physics();
    for (int i = 0; i < 4; ++i) {
      bodies[i] = id(model.get(), mjOBJ_BODY,
                     std::array{"RF_Wheel", "LF_Wheel", "LB_Wheel", "RB_Wheel"}[i]);
      auto wheel = "360_joint" + std::to_string(i + 1);
      dofs[i] = model->jnt_dofadr[id(model.get(), mjOBJ_JOINT, wheel.c_str())];
      joints[i] = id(model.get(), mjOBJ_JOINT,
                     std::array{"360_ref_ref1_frame", "yaw_joint1", "yaw_joint4", "yaw_joint5"}[i]);
      actuators[i] =
          id(model.get(), mjOBJ_ACTUATOR,
             std::array{"motor_big_yaw", "motor_small_yaw", "motor_fold", "motor_pitch"}[i]);
    }
    chassis = id(model.get(), mjOBJ_BODY, "chassis_turntable");
    imu_site = id(model.get(), mjOBJ_SITE, "mid360_site");
    imu_accel_adr = model->sensor_adr[id(model.get(), mjOBJ_SENSOR, "lidar_accelerometer")];
    contact = std::make_unique<OmniContact>(model.get(), bodies, dofs, c.mu_long, c.mu_lat,
                                            c.rolling_resistance);
    update = [this](const mjModel* m, mjData* d) { contact->prepare(m, d); };
    trace.emplace(model.get());
    mass = model->body_subtreemass[chassis];
    traffic_drive = mj_name2id(model.get(), mjOBJ_ACTUATOR, "red_drive");
    if (traffic_drive >= 0) {
      const int index = id(model.get(), mjOBJ_NUMERIC, "red_motion");
      traffic_motion = model->numeric_data + model->numeric_adr[index];
      std::cout << "[RMUC] Virtual traffic, start=" << traffic_motion[0]
                << " duration=" << traffic_motion[1] << " travel=" << traffic_motion[2] << '\n';
    }
    forward();
    plant = std::make_unique<full::Plant>(model.get(), data.get(), c.virtual_wiring,
                                          c.virtual_wiring_snapshot);
    application = std::make_unique<full::Process>(c.firmware_program);
    remote_active = c.remote_control;
    if (!remote_active) {
      remote = kNoGamepadReceiver;
      std::cout << "[receiver] No gamepad: virtual SBUS online, sticks centered, "
                   "SA=UP SB=MIDDLE SC=UP SD=DOWN; "
                   "the firmware interprets these inputs.\n";
    }
  }
  const double* sensor(const char* name) const {
    return data->sensordata + model->sensor_adr[id(model.get(), mjOBJ_SENSOR, name)];
  }
  void forward() {
    forward_prepared = false;
    forward_contact_scene(model.get(), data.get(), update);
    std::copy_n(data->sensordata + imu_accel_adr, 3, imu_accel.begin());
    contact->measure(model.get(), data.get(), chassis, contact_values);
  }
  void step(bool reuse) {
    const bool prepared = reuse && reusable_forward();
    forward_prepared = false;
    // AUTOPATROL holds the current attitude while unfolding. COMMON entered
    // too early captures the tilted pitch IMU heading and slews the big yaw.
    if (hold_patrol && !remote_active && remote &&
        remote->switch_c == RemoteInput::SwitchPosition::Up) {
      // Detect the upward stroke, not the initial raised pose. If the linkage
      // stalls, force COMMON before the ROS localization warm-up ends.
      if ((*sensor("enc_fold_pos") <= -0.50 && *sensor("enc_fold_vel") < -1.0) ||
          data->time >= 2.0) {
        remote->switch_c = RemoteInput::SwitchPosition::Middle;
        std::cout << "[receiver] SC=MIDDLE holding for localization at " << data->time << " s\n";
      }
    }
    auto input = plant->sense(ticks, remote);
    const auto time = ticks * 1000;
    if (navigation_pending && ticks % 20 == 0) {
      full::navigation_packet(input.uart[3], time, -velocity[1], velocity[0], velocity[2],
                              navigation_valid);
      navigation_pending = false;
    }
    if (ticks % 20 == 0) {
      // CAD fold=-1.6 is raised (TOP); fold=0 is lowered (BOTTOM).
      bool folded = posture_target ? (*posture_target)[2] > -.5 : (remote && remote->folded);
      full::behavior_packet(input.uart[3], time, folded, motion == Motion::Rotor);
      // A CAD posture request describes linkage deployment, not a detected
      // target. Leave the vision UART silent; firmware owns aiming and modes.
    }
    if (config.referee && ticks % 100 == 0)
      full::referee_packet(input.uart[1], static_cast<uint8_t>(ticks / 100),
                           config.referee->power_limit_w, config.referee->energy_buffer_j);
    const auto reply = application->exchange(input);
    tasks = reply.task_count;
    plant->actuate(reply);
    if (convoy.front().route)
      for (auto& car : convoy) car.update(data.get(), kSimulationPeriodSeconds, active_goal);
    if (traffic_drive >= 0) {
      const auto* motion = traffic_motion;
      const double progress = (ticks * kSimulationPeriodSeconds - motion[0]) / motion[1];
      data->ctrl[traffic_drive] = motion[2] * std::clamp(progress, 0., 1.);
    }
    std::array<double, 6> before{}, after{};
    mj_objectVelocity(model.get(), data.get(), mjOBJ_SITE, imu_site, before.data(), 0);
    step_contact_scene(model.get(), data.get(), update, prepared);
    ++ticks;
    data->time = ticks * kSimulationPeriodSeconds;
    forward();
    mj_objectVelocity(model.get(), data.get(), mjOBJ_SITE, imu_site, after.data(), 0);
    double world[3];
    for (int i = 0; i < 3; ++i)
      world[i] = (after[i + 3] - before[i + 3]) / kSimulationPeriodSeconds - model->opt.gravity[i];
    mju_mulMatTVec3(imu_accel.data(), data->site_xmat + 9 * imu_site, world);
    trace->record(model.get(), data.get(), ticks);
    if (lidar) lidar->update(model.get(), data.get());
    if (reuse) remember_forward();
  }
};
Session::Session(const std::filesystem::path& file, const Config& c)
    : impl_(std::make_unique<Impl>(file, c)) {
  if (c.lidar_enabled) {
    auto source =
        c.startup_model.ready() ? std::filesystem::path("mjb:" + c.startup_model.path()) : file;
    impl_->lidar =
        std::make_unique<Mid360>(impl_->model.get(), c.lidar_pattern, c.lidar_backend, source,
                                 c.lidar_python, c.lidar_worker, c.lidar_segments,
                                 c.publish_lidar_segments);
    impl_->lidar->update(impl_->model.get(), impl_->data.get());
  }
}
Session::~Session() { impl_->trace->end_round(impl_->ticks); }
void Session::traffic_goal(unsigned goal) {
  if (goal <= 8 && goal > impl_->active_goal) impl_->active_goal = goal;
}
void Session::step() { impl_->step(false); }
void Session::step_with_sensors() { impl_->step(true); }
void Session::forward() { impl_->forward(); }
void Session::reset() {
  auto& p = *impl_;
  p.application.reset();
  p.trace->end_round(p.ticks);
  p.reset_physics();
  p.ticks = 0;
  p.tasks = 0;
  p.plant->reset();
  p.velocity = {};
  p.navigation_pending = false;
  p.navigation_valid = false;
  p.posture_target.reset();
  p.motion = Motion::Navigation;
  p.remote.reset();
  p.remote_active = p.config.remote_control;
  if (!p.remote_active) {
    p.remote = kNoGamepadReceiver;
  }
  p.forward();
  if (p.lidar) {
    p.lidar->reset();
    p.lidar->update(p.model.get(), p.data.get());
  }
  p.application = std::make_unique<full::Process>(p.config.firmware_program);
}
void FirmwareGamepad::apply(Session& sim) const {
  if (engaged_) sim.remote_input(input_);
}
void Session::remote_input(std::optional<RemoteInput> value) {
  impl_->remote_active = true;
  if (value)
    for (float x : {value->forward, value->lateral, value->yaw, value->pitch})
      if (!std::isfinite(x) || std::abs(x) > 1.f) {
        value.reset();
        break;
      }
  impl_->remote = value;
}
void Session::command_body(double vx, double vy, double wz, Motion mode) {
  auto& p = *impl_;
  p.velocity = {vx, vy, wz};
  p.navigation_pending = true;
  p.navigation_valid = std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
  p.motion = mode;
}
void Session::command(double vx, double vy) {
  const double yaw = angle(impl_->sensor("chassis_imu_quat"), 2);
  command_body(std::cos(yaw) * vx + std::sin(yaw) * vy, -std::sin(yaw) * vx + std::cos(yaw) * vy,
               0);
}
void Session::clear_navigation_command() {
  impl_->velocity = {};
  impl_->navigation_pending = true;
  impl_->navigation_valid = false;
}
void Session::posture(double big, double small, double fold, double pitch) {
  for (double x : {big, small, fold, pitch})
    if (!std::isfinite(x)) throw std::runtime_error("Invalid posture");
  impl_->posture_target = std::array{big, small, fold, pitch};
}
void Session::clear_posture() { impl_->posture_target.reset(); }
void Session::freeze_patrol(bool enabled) {
  if (impl_->remote_active || !impl_->remote) return;
  impl_->hold_patrol = enabled;
  if (!enabled) impl_->remote->switch_c = RemoteInput::SwitchPosition::Up;
}
void Session::pitch_limit(bool) {
  throw std::runtime_error("Pitch protection belongs to firmware");
}
void Session::coupling(bool) { throw std::runtime_error("Feedforward belongs to firmware"); }
void Session::slope_compensation(bool) {
  throw std::runtime_error("Slope compensation belongs to firmware");
}
void Session::kinematic(bool enabled) {
  if (enabled) throw std::runtime_error("Kinematic playback bypasses firmware");
}
void Session::rotor(double spin, bool) {
  impl_->motion = spin == 0 ? Motion::Navigation : Motion::Rotor;
}
void Session::place_on_slope(double deg) {
  auto& p = *impl_;
  double a = deg * M_PI / 180;
  p.data->qpos[0] = p.config.ramp_start + p.config.gentle_length + p.config.main_length / 2;
  p.data->qpos[1] = p.config.ramp_y;
  p.data->qpos[2] = std::tan(p.config.gentle_deg * M_PI / 180) * p.config.gentle_length +
                    std::tan(a) * p.config.main_length / 2 + .037 / std::cos(a);
  p.data->qpos[3] = std::cos(a / 2);
  p.data->qpos[4] = 0;
  p.data->qpos[5] = -std::sin(a / 2);
  p.data->qpos[6] = 0;
  forward();
}
mjModel* Session::model() const { return impl_->model.get(); }
mjData* Session::data() const { return impl_->data.get(); }
const Mid360* Session::lidar() const { return impl_->lidar.get(); }
std::array<double, 3> Session::imu_linear_acceleration() const { return impl_->imu_accel; }
Sample Session::sample() const {
  auto& p = *impl_;
  Sample s;
  s.time = p.data->time;
  s.firmware_tasks = p.tasks;
  s.x = p.data->qpos[0];
  s.y = p.data->qpos[1];
  s.vx = p.data->qvel[0];
  s.vy = p.data->qvel[1];
  s.wz = p.data->qvel[5];
  s.pitch = -angle(p.sensor("gimbal_imu_quat"), 1);
  s.yaw = angle(p.sensor("gimbal_imu_quat"), 2);
  s.big_yaw = angle(p.sensor("big_yaw_imu_quat"), 2);
  s.roll = angle(p.sensor("chassis_imu_quat"), 0);
  s.tilt = angle(p.sensor("chassis_imu_quat"), 1);
  s.mass = p.mass;
  s.radius = kWheelRadius;
  s.slope_enabled = false;
  s.big_yaw_joint = p.data->qpos[p.model->jnt_qposadr[p.joints[0]]];
  s.relative_yaw = p.data->qpos[p.model->jnt_qposadr[p.joints[1]]];
  s.fold_joint = p.data->qpos[p.model->jnt_qposadr[p.joints[2]]];
  s.pitch_joint = p.data->qpos[p.model->jnt_qposadr[p.joints[3]]];
  s.pitch_linkage = s.fold_joint + s.pitch_joint;
  for (int i = 0; i < 8; ++i) s.torque[i] = p.data->actuator_force[i];
  for (int i = 0; i < 4; ++i) {
    s.joint_rate[i] = p.data->qvel[p.model->jnt_dofadr[p.joints[i]]];
    s.joint_torque[i] = p.data->actuator_force[p.actuators[i]];
    s.slip[i] = p.contact_values[10 + i];
    s.normal[i] = p.contact_values[14 + i];
  }
  double yaw = angle(p.sensor("chassis_imu_quat"), 2);
  s.request_vx = s.cmd_vx = std::cos(yaw) * p.velocity[0] - std::sin(yaw) * p.velocity[1];
  s.request_vy = s.cmd_vy = std::sin(yaw) * p.velocity[0] + std::cos(yaw) * p.velocity[1];
  s.cmd_wz = p.velocity[2];
  // Controller internals are not exported by the virtual hardware contract.
  const double unavailable = std::numeric_limits<double>::quiet_NaN();
  s.pitch_ref = s.yaw_ref = s.big_ref = s.relative_ref = unavailable;
  s.power_budget = s.power_requested = s.power_limited = unavailable;
  for (int i = 0; i < 4; ++i) s.power += p.data->actuator_force[i] * p.data->qvel[p.dofs[i]];
  return s;
}
}  // namespace sentry
