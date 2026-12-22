#include "app.hpp"
#include "runtime_number.hpp"
#include "model.hpp"

#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <vector>
namespace sentry {
namespace {
using Fields = std::map<std::string, double Config::*>;
const Fields fields = {{"big-yaw-c", &Config::big_c},
                       {"spawn-x", &Config::spawn_x},
                       {"spawn-y", &Config::spawn_y},
                       {"spawn-z", &Config::spawn_z},
                       {"spawn-yaw", &Config::spawn_yaw},
                       {"big-yaw-k", &Config::big_k},
                       {"big-yaw-epsilon", &Config::big_epsilon},
                       {"big-yaw-boundary", &Config::big_boundary},
                       {"small-yaw-c", &Config::small_c},
                       {"small-yaw-k", &Config::small_k},
                       {"small-yaw-epsilon", &Config::small_epsilon},
                       {"small-yaw-boundary", &Config::small_boundary},
                       {"smc-q", &Config::smc_q},
                       {"smc-p", &Config::smc_p},
                       {"pitch-angle-p", &Config::pitch_angle_p},
                       {"pitch-angle-limit", &Config::pitch_angle_limit},
                       {"pitch-rate-p", &Config::pitch_rate_p},
                       {"pitch-rate-i", &Config::pitch_rate_i},
                       {"pitch-integral-limit", &Config::pitch_integral_limit},
                       {"pitch-torque-limit", &Config::pitch_torque_limit},
                       {"big-torque-limit", &Config::big_torque_limit},
                       {"small-torque-limit", &Config::small_torque_limit},
                       {"fold-target", &Config::fold_target},
                       {"fold-kp", &Config::fold_kp},
                       {"fold-kd", &Config::fold_kd},
                       {"max-acceleration", &Config::max_acceleration},
                       {"max-angular-acceleration", &Config::max_angular_acceleration},
                       {"rotor-min", &Config::rotor_min},
                       {"rotor-max", &Config::rotor_max},
                       {"rotor-step", &Config::rotor_step},
                       {"rotor-accel", &Config::rotor_accel},
                       {"rotor-dwell-min", &Config::rotor_dwell_min},
                       {"rotor-dwell-max", &Config::rotor_dwell_max},
                       {"rotor-direction", &Config::rotor_direction},
                       {"pitch-min", &Config::pitch_min},
                       {"pitch-max", &Config::pitch_max},
                       {"coupling-filter", &Config::coupling_filter},
                       {"fold-limit", &Config::fold_limit},
                       {"pitch-accel-limit", &Config::pitch_accel_limit},
                       {"wheel-torque-limit", &Config::wheel_torque_limit},
                       {"wheel-speed-limit", &Config::wheel_speed_limit},
                       {"wheel-derate-start", &Config::wheel_derate_start},
                       {"rolling-resistance", &Config::rolling_resistance},
                       {"ramp-start", &Config::ramp_start},
                       {"ramp-y", &Config::ramp_y},
                       {"ramp-width", &Config::ramp_width},
                       {"gentle-length", &Config::gentle_length},
                       {"main-length", &Config::main_length},
                       {"platform-length", &Config::platform_length},
                       {"gentle-deg", &Config::gentle_deg},
                       {"main-deg", &Config::main_deg},

                       {"big-yaw-period", &Config::big_yaw_period},
                       {"small-yaw-amp-rad", &Config::small_yaw_amp},
                       {"small-yaw-period", &Config::small_yaw_period},
                       {"pitch-amp-rad", &Config::pitch_amp},
                       {"pitch-period", &Config::pitch_period},
                       {"pitch-turn-fraction", &Config::pitch_turn_fraction},
                       {"chassis-spin", &Config::spin},
                       {"move-speed", &Config::move_speed},
                       {"sprint-speed", &Config::sprint_speed},
                       {"move-accel", &Config::move_accel},
                       {"move-decel", &Config::move_decel},
                       {"pid-wheel-p", &Config::pid_wheel_p},
                       {"pid-velocity-p", &Config::pid_velocity_p},
                       {"pid-omega-p", &Config::pid_omega_p},
                       {"mu-long", &Config::mu_long},
                       {"mu-lat", &Config::mu_lat}};
// A simulation file may set only model and environment values. New shared
// fields must not silently become runtime overrides.
const std::set<std::string> simulation_fields = {
    "spawn-x", "spawn-y", "spawn-z", "spawn-yaw", "chassis-spin", "move-speed", "sprint-speed",
    "move-accel", "move-decel", "fold-target", "pitch-min", "pitch-max", "pitch-accel-limit",
    "wheel-torque-limit", "wheel-speed-limit", "wheel-derate-start",
    "rolling-resistance", "mu-long", "mu-lat", "ramp-start", "ramp-y",
    "ramp-width", "gentle-length", "main-length", "platform-length", "gentle-deg", "main-deg"};

uint16_t referee_value(const std::string& value) {
  size_t consumed = 0;
  const auto parsed = std::stoul(value, &consumed);
  if (consumed != value.size() || parsed > UINT16_MAX)
    throw std::runtime_error("Referee inputs must be integer values in [0, 65535]");
  return static_cast<uint16_t>(parsed);
}

void load(Config& cfg, const std::filesystem::path& path, std::set<std::string>& explicit_fields) {
  auto doc = YAML::LoadFile(path.string());
  for (auto& [name, member] : fields)
    if (doc[name] && simulation_fields.contains(name)) {
      cfg.*member = doc[name].as<double>();
      explicit_fields.insert(name);
    }
  if (doc["lidar-backend"]) cfg.lidar_backend = doc["lidar-backend"].as<std::string>();
  if (doc["lidar-enabled"]) cfg.lidar_enabled = doc["lidar-enabled"].as<bool>();
  if (doc["variable-rotor"]) cfg.variable_rotor = doc["variable-rotor"].as<bool>();
  if (doc["rotor-seed"]) cfg.rotor_seed = doc["rotor-seed"].as<uint32_t>();
}
}  // namespace
Options options(int argc, char** argv, bool use_firmware_control) {
  Options o;
  o.config.use_firmware_control = true;
  o.config.firmware_program = std::filesystem::canonical("/proc/self/exe").parent_path() / "sentry-firmware";
  if (use_firmware_control) {
    o.config.coupling_ff = true;
    o.config.power_clipping = true;
    o.config.pitch_limit = true;
  }
  std::optional<uint16_t> referee_power, referee_buffer;
  const auto mark_override = [&](const std::string& field) {
    throw std::runtime_error("Formal firmware parameter cannot be overridden: " + field);
  };
  const auto share = std::filesystem::canonical("/proc/self/exe").parent_path().parent_path() /
                     "share/sentry";
  o.assets = share / "assets";
  auto config_file = share / "config/simulation.yaml";
  // Resolve input paths before loading the file, then apply per-run overrides.
  for (int i = 1; i + 1 < argc; ++i) {
    const std::string key = argv[i];
    if (key == "--assets") o.assets = std::filesystem::absolute(argv[++i]);
    else if (key == "--config") config_file = argv[++i];
  }
  if (!std::filesystem::is_directory(o.assets))
    throw std::runtime_error("Missing simulation assets: " + o.assets.string());
  std::set<std::string> explicit_fields;
  load(o.config, config_file, explicit_fields);
  o.config.virtual_wiring = o.assets.parent_path() / "config/virtual_mc02.yaml";
  o.config.virtual_wiring_snapshot = YAML::Dump(YAML::LoadFile(o.config.virtual_wiring.string()));
  o.config.lidar_pattern = o.assets / "lidar/mid360.npy";
  o.config.lidar_worker = o.assets / "lidar/warp_worker.py";
  const char* home = std::getenv("HOME");
  if (home) o.config.lidar_python = std::filesystem::path(home) / ".local/opt/mujoco-lidar-venv/bin/python";
  if (const char* python = std::getenv("SENTRY_LIDAR_PYTHON")) o.config.lidar_python = python;
  if (const char* backend = std::getenv("SENTRY_LIDAR_BACKEND")) o.config.lidar_backend = backend;
  for (int i = 1; i < argc; ++i) {
    std::string key = argv[i];
    if (key == "--help" || key == "-h") {
      std::cout
          << "sentry-sim [--headless] [--duration SEC] [--csv FILE]\n"
             "  --lidar-backend warp|cpu --lidar-python PATH\n"
             "  --no-lidar --lidar-ply FILE (latest MID360 scan, world frame)\n"
             "  --model-dir DIR --xml FILE --rebuild-xml --full-mesh --generate-only\n"
             "  --scene template|flat|simple|simple-tunnel|rmuc-2026|FILE\n"
             "  --launch-config YAML (installed launcher: select navigation mode)\n"
             "  --config YAML (simulation settings)\n"
             "  --mode dynamics|kinematic --chassis-spin RAD/S --variable-rotor --rotor-seed N\n"
             "  --move-profile none|step|square|circle|sine --move-duration SEC\n"
             "  --coupling-ff|--no-coupling-ff --pitch-limit|--no-pitch-limit\n"
             "  --power-clipping|--no-power-clipping --no-slope-compensation\n"
             "  --referee-power-w W --referee-buffer-j J (both required; otherwise signal absent)\n"
             "  --snapshot-dir DIR --render-video FILE --camera iso|top|side|big_yaw --fps N\n"
             "  --viewer-fps N (window refresh target, default 60; independent of video FPS)\n"
             "  --slope-angle DEG --check --width N --height N --benchmark\n";
      for (const auto& [name, _] : fields) std::cout << "  --" << name << " VALUE\n";
      std::exit(0);
    }
    if (!key.starts_with("--")) throw std::runtime_error("Expected option: " + key);
    key = key.substr(2);
    auto value = [&]() -> std::string {
      if (++i >= argc) throw std::runtime_error("Missing value for --" + key);
      return argv[i];
    };
    if (fields.contains(key)) {
      o.config.*fields.at(key) = std::stod(value());
      explicit_fields.insert(key);
      if (!simulation_fields.contains(key)) mark_override(key);
      if (key == "fold-kp" || key == "fold-kd") {
        mark_override("fold-kp");
        mark_override("fold-kd");
      }
      continue;
    }
    if (key == "startup-model-fd")
      o.config.startup_model.fd = std::stoi(value());
    else if (key == "startup-wiring-fd")
      o.config.virtual_wiring_snapshot = YAML::Dump(YAML::LoadFile("/proc/self/fd/" + value()));
    else if (key == "startup-firmware-fd")
      o.config.firmware_program = "/proc/" + std::to_string(getpid()) + "/fd/" + value();
    else if (key == "experiment-file")
      o.experiment_file = value();
    else if (key == "nominal-wheel-radius")
      throw std::runtime_error("Nominal parameter overrides are no longer supported");
    else if (key == "lidar-backend")
      o.config.lidar_backend = value();
    else if (key == "lidar-python")
      o.config.lidar_python = value();
    else if (key == "no-lidar")
      o.config.lidar_enabled = false;
    else if (key == "lidar")
      o.config.lidar_enabled = true;
    else if (key == "lidar-ply")
      o.lidar_ply = value();
    else if (key == "benchmark")
      o.benchmark = true;
    else if (key == "headless")
      o.headless = true;
    else if (key == "gamepad" || key == "ros-handover")
      o.desktop_gamepad = true;
    else if (key == "wait-for-localization")
      o.wait_for_localization = true;
    else if (key == "generate-only")
      o.generate_only = true;
    else if (key == "rebuild-xml")
      o.rebuild = true;
    else if (key == "full-mesh")
      o.full_mesh = true;
    else if (key == "variable-rotor")
      o.config.variable_rotor = true;
    else if (key == "coupling-ff" || key == "no-coupling-ff") {
      o.config.coupling_ff = key == "coupling-ff";
      mark_override("coupling-ff");
    } else if (key == "pitch-limit" || key == "no-pitch-limit") {
      o.config.pitch_limit = key == "pitch-limit";
      mark_override("pitch-limit");
    } else if (key == "power-clipping" || key == "no-power-clipping") {
      o.config.power_clipping = key == "power-clipping";
      mark_override("power-clipping");
    } else if (key == "referee-power-w")
      referee_power = referee_value(value());
    else if (key == "referee-buffer-j")
      referee_buffer = referee_value(value());
    else if (key == "no-slope-compensation") {
      o.config.slope_compensation = false;
      mark_override("slope-compensation");
    } else if (key == "no-follow-cam")
      o.follow_camera = false;
    else if (key == "check")
      o.check = true;
    else if (key == "assets" || key == "config")
      (void)value();  // Already applied before loading the configuration.
    else if (key == "model-dir")
      o.model_dir = value();
    else if (key == "xml")
      o.xml = value();
    else if (key == "scene")
      o.scene = value();
    else if (key == "csv")
      o.csv = value();
    else if (key == "snapshot-dir")
      o.snapshot_dir = value();
    else if (key == "render-video")
      o.video = value();
    else if (key == "mode")
      o.mode = value();
    else if (key == "camera")
      o.camera = value();
    else if (key == "move-profile")
      o.move_profile = value();
    else if (key == "duration") {
      o.duration = std::stod(value());
      o.duration_set = true;
    } else if (key == "rate") {
      o.rate = finite_number<double>(value());
      if (!o.rate || *o.rate < 0)
        throw std::runtime_error("--rate must be finite and nonnegative (0 = unlimited)");
    } else if (key == "move-duration")
      o.move_duration = std::stod(value());
    else if (key == "slope-angle")
      o.slope_angle = std::stod(value());
    else if (key == "small-yaw-amp-deg") {
      o.config.small_yaw_amp = std::stod(value()) * M_PI / 180;
      mark_override("small-yaw-amp-rad");
    } else if (key == "pitch-amp-deg") {
      o.config.pitch_amp = std::stod(value()) * M_PI / 180;
      mark_override("pitch-amp-rad");
    } else if (key == "rotor-seed")
      o.config.rotor_seed = std::stoul(value());
    else if (key == "fps")
      o.fps = std::stoi(value());
    else if (key == "viewer-fps")
      o.viewer_fps = std::stoi(value());
    else if (key == "width")
      o.width = std::stoi(value());
    else if (key == "height")
      o.height = std::stoi(value());
    else
      throw std::runtime_error("Unknown option --" + key);
  }
  const auto scenes = YAML::LoadFile((o.assets / "worlds/scenes.yaml").string());
  const std::string scene_name = o.scene.empty() ? "template" : o.scene.string();
  if (const auto selected = scenes[scene_name]) {
    const auto file = selected["file"].as<std::string>();
    o.scene = file.empty() ? std::filesystem::path{} : o.assets / "worlds" / file;
    for (const char* axis : {"x", "y", "z", "yaw"}) {
      const auto field = std::string("spawn-") + axis;
      if (!explicit_fields.contains(field))
        o.config.*fields.at(field) = selected["spawn"][axis].as<double>();
    }
  }
  if (referee_power.has_value() != referee_buffer.has_value())
    throw std::runtime_error("Supply both --referee-power-w and --referee-buffer-j");
  if (referee_power) o.config.referee = RefereeInput{*referee_power, *referee_buffer};
  for (auto [name, member] : fields)
    if (!std::isfinite(o.config.*member)) throw std::runtime_error("Nonfinite --" + name);
  if (o.config.big_yaw_period <= 0 || o.config.small_yaw_period <= 0 ||
      o.config.pitch_period <= 0 || o.config.small_yaw_amp <= 0 ||
      o.config.pitch_turn_fraction <= 0 || o.config.pitch_turn_fraction > 1 ||
      o.config.move_accel <= 0 || o.config.move_decel <= 0 || o.duration < .001 ||
      !std::isfinite(o.duration) || o.fps < 1 || o.viewer_fps < 1 || o.width < 320 ||
      o.height < 240)
    throw std::runtime_error(
        "Periods, duration, acceleration and viewport dimensions must be positive; turn fraction "
        "must be (0,1]");
  if (!std::isfinite(o.move_duration) || o.move_duration < 0 || !std::isfinite(o.slope_angle) ||
      std::abs(o.slope_angle) >= 60 || o.fps > 240 || o.viewer_fps > 240 || o.width > 8192 ||
      o.height > 8192 || (o.width % 2 && !o.video.empty()) || (o.height % 2 && !o.video.empty()))
    throw std::runtime_error("Invalid duration, slope, frame rate or video dimensions");
  for (const char* name :
       {"wheel-torque-limit", "wheel-speed-limit", "ramp-width",
        "gentle-length", "main-length", "platform-length", "rotor-accel",
        "rotor-dwell-min", "rotor-step", "max-acceleration", "max-angular-acceleration"})
    if (o.config.*fields.at(name) <= 0)
      throw std::runtime_error(std::string("Must be positive: ") + name);
  if (o.config.wheel_derate_start < 0 ||
      o.config.wheel_derate_start >= o.config.wheel_speed_limit ||
      o.config.pitch_min >= o.config.pitch_max || o.config.rotor_min < 0 ||
      o.config.rotor_min > o.config.rotor_max ||
      o.config.rotor_dwell_min > o.config.rotor_dwell_max || std::abs(o.config.main_deg) >= 60 ||
      std::abs(o.config.gentle_deg) >= 60)
    throw std::runtime_error("Invalid ordered limits");
  if (!std::set<std::string>{"iso", "top", "side", "big_yaw"}.contains(o.camera))
    throw std::runtime_error("Invalid camera");
  if (!std::set<std::string>{"none", "step", "square", "circle", "sine"}.contains(o.move_profile))
    throw std::runtime_error("Invalid movement profile");
  if (o.mode != "dynamics" && o.mode != "kinematic")
    throw std::runtime_error("Invalid simulation mode");
  if (o.config.lidar_backend != "cpu" && o.config.lidar_backend != "warp")
    throw std::runtime_error("lidar-backend must be warp or cpu");
  if (!o.lidar_ply.empty() && !o.config.lidar_enabled)
    throw std::runtime_error("--lidar-ply requires lidar-enabled: true");
  o.config.kinematic = o.mode == "kinematic";
  if (o.model_dir.empty()) o.model_dir = o.assets / "cad";
  if (o.config.kinematic) throw std::runtime_error("Full firmware requires dynamics mode");
  // Keep the executable image alive across desktop Reset, even during a rebuild.
  // ROS supervisors already supply a sealed startup image.
  if (!o.config.firmware_program.string().starts_with("/proc/")) {
    const int fd = memfd_create("startup-firmware", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    if (fd < 0) throw std::runtime_error("Cannot snapshot the firmware executable");
    o.config.firmware_snapshot = std::shared_ptr<int>(new int(fd), [](int* handle) {
      close(*handle); delete handle;
    });
    std::ifstream executable(o.config.firmware_program, std::ios::binary);
    if (!executable) throw std::runtime_error("Cannot read firmware executable");
    char buffer[65536];
    while (executable) {
      executable.read(buffer, sizeof(buffer));
      const auto size = executable.gcount();
      ssize_t copied = 0;
      while (copied < size) {
        const auto count = write(fd, buffer + copied, size - copied);
        if (count < 0 && errno == EINTR) continue;
        if (count <= 0) throw std::runtime_error("Cannot copy firmware executable");
        copied += count;
      }
    }
    if (!executable.eof() || fchmod(fd, 0500) ||
        fcntl(fd, F_ADD_SEALS, F_SEAL_WRITE | F_SEAL_GROW | F_SEAL_SHRINK) < 0)
      throw std::runtime_error("Cannot seal firmware startup image");
    o.config.firmware_program = "/proc/" + std::to_string(getpid()) + "/fd/" + std::to_string(fd);
  }
  return o;
}
void prepare_model(Options& o) {
  if (o.slope_angle) o.config.main_deg = o.slope_angle;
  if (o.config.startup_model.ready()) return;
  Terrain terrain{o.config.ramp_start, o.config.ramp_y, o.config.ramp_width,
                  o.config.gentle_length, o.config.main_length, o.config.platform_length,
                  o.config.gentle_deg, o.config.main_deg};
  if (o.rebuild || !std::filesystem::exists(o.xml))
    build_model(o.assets, o.model_dir, o.xml, o.full_mesh, terrain, o.scene);
  else if (!o.scene.empty())
    throw std::runtime_error("Use --rebuild-xml when selecting a scene with an existing XML");
}
namespace {
std::vector<std::filesystem::path> provenance_paths(const Options& o) {
  std::vector<std::filesystem::path> targets;
  if (!o.csv.empty()) targets.push_back(o.csv.string() + ".run.txt");
  if (!o.video.empty()) targets.push_back(o.video.string() + ".run.txt");
  if (!o.snapshot_dir.empty()) targets.push_back(o.snapshot_dir / "run.txt");
  return targets;
}
}  // namespace
void record_provenance(const Options& o) {
  std::ostringstream text;
  text << "Sentry native run\nMuJoCo " << mj_versionString() << "\n";
  text << "configuration-mode: " << (o.experiment_file.empty() ? "baseline" : "experiment")
       << "\nconfiguration-source: embedded\n";
  if (!o.experiment_file.empty()) text << "experiment: " << o.experiment_file << '\n';
  text << "application-runtime: full-firmware-process\ncontrol-configuration: official-xrobot-entry\n";
  text << "physics_period_seconds: " << kSimulationPeriodSeconds << '\n';
  text << "virtual-wiring: " << o.config.virtual_wiring.string() << '\n';
  text << "firmware-program: " << o.config.firmware_program.string() << '\n';
  text << "wheel-contact: ellipsoid\nrolling-resistance-model: load-dependent-crr\n";
  for (auto [name, member] : fields)
    if (simulation_fields.contains(name)) text << name << ": " << o.config.*member << '\n';
  if (o.config.referee)
    text << "referee-input: scenario\nreferee-power-w: " << o.config.referee->power_limit_w
         << "\nreferee-buffer-j: " << o.config.referee->energy_buffer_j << '\n';
  else
    text << "referee-input: absent\n";
  text << "rotor-seed: " << o.config.rotor_seed << "\ncoupling-ff: " << o.config.coupling_ff
       << "\npitch-limit: " << o.config.pitch_limit
       << "\nvariable-rotor: " << o.config.variable_rotor << "\ngamepad: " << o.desktop_gamepad
       << "\nlidar-enabled: " << o.config.lidar_enabled
       << "\nlidar-backend: " << o.config.lidar_backend
       << "\nlidar-segments: " << o.config.lidar_segments
       << "\nlidar-python: " << o.config.lidar_python.string()
       << "\nlidar-pattern: " << o.config.lidar_pattern.string()
       << "\npower-clipping: " << o.config.power_clipping
       << "\nslope-compensation: " << o.config.slope_compensation << "\nmode: " << o.mode
       << "\nscene: " << o.scene.string() << "\nprofile: " << o.move_profile
       << "\nduration: " << o.duration << "\nmove-duration: " << o.move_duration
       << "\ncamera: " << o.camera << "\nfps: " << o.fps << "\nviewer-fps: " << o.viewer_fps
       << '\n';
  for (const auto& path : provenance_paths(o)) {
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    std::ofstream output(path);
    output << text.str();
    if (!output) throw std::runtime_error("Cannot write provenance: " + path.string());
  }
}
bool record_control_change(const Options&, double, const char* field, bool) {
  std::cerr << "Controlled by the formal firmware configuration: " << field << '\n';
  return false;
}
std::array<double, 2> move_profile(const Options& o, double t) {
  double v = o.config.move_speed, w = 2 * M_PI / 4;
  if (t >= o.move_duration) return {};
  if (o.move_profile == "step") {
    double phase = std::fmod(t, 6);
    return {phase >= 1 && phase < 3 ? v : phase >= 4 ? -v : 0, 0};
  }
  if (o.move_profile == "square") {
    int phase = int(std::fmod(t, 8) / 2);
    return std::array<std::array<double, 2>, 4>{{{v, 0}, {0, v}, {-v, 0}, {0, -v}}}[phase];
  }
  if (o.move_profile == "circle") return {v * std::cos(w * t), v * std::sin(w * t)};
  if (o.move_profile == "sine") return {v * std::sin(w * t), 0};
  return {};
}
Recorder::Recorder(const std::filesystem::path& path) {
  if (path.empty()) return;
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
  file_.open(path);
  if (!file_) throw std::runtime_error("Cannot create CSV: " + path.string());
  file_ << "t_s,cmd_vx_world_mps,cmd_vy_world_mps,meas_vx_world_mps,meas_vy_world_mps,speed_error_"
           "mps,roll_deg,pitch_deg,slip_rf,slip_lf,slip_lb,slip_rb,tau_rf_nm,tau_lf_nm,tau_lb_nm,"
           "tau_rb_nm,rotor_transition,power_w,force_saturated,yaw_torque_saturated,wheel_speed_"
           "saturated,slope_enabled,tilt_deg,slope_gain,gravity_forward_n,gravity_left_n,comp_"
           "forward_n,comp_left_n,comp_rf_nm,comp_lf_nm,comp_lb_nm,comp_rb_nm,chassis_x_m,chassis_"
           "y_m,model_mass_kg,model_wheel_radius_m,request_vx_world_mps,request_vy_world_mps,"
           "cmd_wz_rad_s,meas_wz_rad_s,power_budget_w,power_requested_predicted_w,"
           "power_limited_predicted_w,power_clipping_active,gimbal_pitch_rad,gimbal_pitch_ref_rad,"
           "gimbal_pitch_linkage_rad,big_yaw_joint_rad,"
           "small_yaw_joint_rad,fold_joint_rad,pitch_joint_rad,"
           "big_yaw_world_rad,aim_yaw_world_rad,aim_yaw_ref_world_rad,"
           "big_yaw_joint_rate_rad_s,small_yaw_joint_rate_rad_s,fold_joint_rate_rad_s,pitch_joint_rate_rad_s,"
           "big_yaw_joint_torque_nm,small_yaw_joint_torque_nm,fold_joint_torque_nm,pitch_joint_torque_nm,"
           "referee_power_online,normal_rf_n,normal_lf_n,normal_lb_n,normal_rb_n,firmware_tasks\n";
  // The desktop supervisor and each session share the same file offset.
  // Flush once so a new session never duplicates a buffered CSV header.
  file_ << std::setprecision(12) << std::flush;
}
void Recorder::append(const Sample& s) {
  if (!file_.is_open() || simulation_steps(s.time) % 5) return;
  file_ << s.time << ',' << s.cmd_vx << ',' << s.cmd_vy << ',' << s.vx << ',' << s.vy << ','
        << std::hypot(s.cmd_vx - s.vx, s.cmd_vy - s.vy) << ',' << s.roll * 180 / M_PI << ','
        << s.tilt * 180 / M_PI;
  for (double v : s.slip) file_ << ',' << v;
  for (int i = 0; i < 4; ++i) file_ << ',' << s.torque[i];
  file_ << ',' << s.rotor_transition << ',' << s.power << ',' << s.force_saturated << ','
        << s.yaw_torque_saturated << ',' << s.wheel_speed_saturated << ',' << s.slope_enabled << ','
        << std::hypot(s.roll, s.tilt) * 180 / M_PI << ',' << s.slope_gain << ','
        << s.gravity_forward << ',' << s.gravity_left << ',' << s.comp_forward << ','
        << s.comp_left;
  for (double v : s.compensation) file_ << ',' << v;
  file_ << ',' << s.x << ',' << s.y << ',' << s.mass << ',' << s.radius << ','
        << s.request_vx << ',' << s.request_vy << ',' << s.cmd_wz << ',' << s.wz << ','
        << s.power_budget << ',' << s.power_requested << ',' << s.power_limited << ','
        << s.power_clipping_active << ',' << s.pitch << ',' << s.pitch_ref << ','
        << s.pitch_linkage << ','
        << s.big_yaw_joint << ',' << s.relative_yaw << ',' << s.fold_joint << ',' << s.pitch_joint
        << ',' << s.big_yaw << ',' << s.yaw << ',' << s.yaw_ref;
  for (double rate : s.joint_rate) file_ << ',' << rate;
  for (double torque : s.joint_torque) file_ << ',' << torque;
  file_ << ',' << s.referee_power_online;
  for (double normal : s.normal) file_ << ',' << normal;
  file_ << ',' << s.firmware_tasks;
  file_ << '\n';
  if (!file_) throw std::runtime_error("CSV write failed");
}
}  // namespace sentry
