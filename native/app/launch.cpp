#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <cerrno>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "runtime_number.hpp"

namespace fs = std::filesystem;

namespace {
// Only runtime options cross the public boundary. The internal simulator also
// accepts controller tuning parameters, which must not become launch options.
const std::set<std::string_view> switches = {
    "--lidar", "--no-lidar",      "--generate-only",  "--rebuild-xml", "--full-mesh", "--benchmark",
    "--check", "--no-follow-cam", "--variable-rotor", "--ros-handover", "--preflight", "--rviz"};
const std::set<std::string_view> value_options = {"--assets",
                                                  "--model-dir",
                                                  "--xml",
                                                  "--mode",
                                                  "--csv",
                                                  "--snapshot-dir",
                                                  "--render-video",
                                                  "--camera",
                                                  "--width",
                                                  "--height",
                                                  "--fps",
                                                  "--viewer-fps",
                                                  "--lidar-backend",
                                                  "--lidar-python",
                                                  "--lidar-ply",
                                                  "--spawn-x",
                                                  "--spawn-y",
                                                  "--spawn-z",
                                                  "--spawn-yaw",
                                                  "--chassis-spin",
                                                  "--move-profile",
                                                  "--move-duration",
                                                  "--move-speed",
                                                  "--sprint-speed",
                                                  "--move-accel",
                                                  "--move-decel",
                                                  "--rotor-seed",
                                                  "--slope-angle",
                                                  "--mu-long",
                                                  "--mu-lat",
                                                  "--referee-power-w",
                                                  "--referee-buffer-j",
                                                  "--rate",
                                                  "--navigation-prefix",
                                                  "--navigation-workspace",
                                                  "--output",
                                                  "--phase"};

void help() {
  std::cout << "Usage: sentry-sim [--launch-config YAML] [--config YAML] "
               "[--headless | --gui] [--duration SEC]\n"
               "  --launch-config YAML  Startup settings (gui.enabled, navigation.enabled, "
               "gamepad.enabled, experiment.enabled, duration)\n"
               "  --gamepad | --no-gamepad  Enable or disable firmware chassis/gimbal gamepad input\n"
               "  --scene NAME          Scene selection (alias: --world)\n"
               "  --config YAML         Simulation settings (alias: --sentry-yaml)\n"
               "  --rate FACTOR         0 = unlimited, 1 = real time (headless standalone defaults "
               "to 0)\n"
               "Window: Space pause/resume, N single step, ,/. slower/faster, U unlimited/1x.\n"
               "R resets the session and reopens the window with the original settings.\n"
               "Exit and launch again to load configuration changes.\n"
               "Experiment: rmuc-navigation reads the adjacent experiment.yaml.\n"
               "Command-line options override the selected files for this run only.\n"
               "Additional runtime options:\n";
  for (auto name : switches) std::cout << "  " << name << '\n';
  for (auto name : value_options)
    if (name != "--rate") std::cout << "  " << name << " VALUE\n";
}

fs::path config_path(const fs::path& path) {
  if (!fs::is_regular_file(path) || access(path.c_str(), R_OK) != 0)
    throw std::runtime_error("Cannot read configuration: " + path.string());
  return fs::canonical(path);
}

bool enabled(const YAML::Node& config, const char* section, bool fallback) {
  if (!config[section]) return fallback;
  auto value = config[section]["enabled"];
  if (!value || !value.IsScalar() ||
      (value.Tag() != "?" && value.Tag() != "tag:yaml.org,2002:bool"))
    throw std::runtime_error(std::string("Expected boolean for ") + section + ".enabled");
  return value.as<bool>();
}

// Only this launcher reads the delta. Pass validated values to either backend,
// not a file to reinterpret after startup.
struct Experiment {
  std::optional<std::string> route;
};

Experiment read_experiment(const fs::path& path) try {
  const auto docs = YAML::LoadAllFromFile(config_path(path).string());
  if (docs.size() != 1 || !docs.front().IsMap())
    throw std::runtime_error("Expected one mapping of experiment fields");
  Experiment result;
  for (const auto& entry : docs.front()) {
    if (!entry.first.IsScalar()) throw std::runtime_error("Expected a field name");
    const auto& key = entry.first.Scalar();
    if (key == "rmuc-navigation") {
      const auto& route = entry.second;
      if (result.route || !route.IsMap() || route["profile"].as<std::string>("") != "tunnel-time-v1")
        throw std::runtime_error(key + ": expected one tunnel-time-v1 profile");
      std::set<std::string> fields;
      for (const auto& field : route) {
        if (!field.first.IsScalar() || !fields.insert(field.first.Scalar()).second)
          throw std::runtime_error(key + ": invalid or duplicate field");
      }
      // Forward a snapshot. The ROS launcher validates the navigation parameters.
      result.route = YAML::Dump(route);
      continue;
    }
    throw std::runtime_error(key + ": firmware parameter overrides are no longer supported");
  }
  return result;
} catch (const std::exception& error) {
  throw std::runtime_error("Invalid experiment " + path.string() + ": " + error.what());
}

void check_outputs(const std::vector<std::string>& arguments, const fs::path& launch,
                   const fs::path& simulation, const fs::path& experiment, bool navigation) {
  // ROS resolves relative file names inside --output rather than the caller's cwd.
  fs::path directory;
  if (navigation) {
    for (size_t i = 0; i < arguments.size(); ++i)
      if (arguments[i] == "--output") directory = arguments[i + 1];
  }
  auto check = [&](const fs::path& path) {
    std::error_code ignored;
    if (fs::absolute(path).lexically_normal() == experiment ||
        (fs::exists(path) && (fs::equivalent(path, launch) || fs::equivalent(path, simulation) ||
                              fs::equivalent(path, experiment, ignored))))
      throw std::runtime_error("Output would overwrite configuration: " + path.string());
  };
  if (navigation && !directory.empty()) {
    for (const auto* output :
         {"simulation.csv", "simulation.csv.run.txt", "sentry.xml", "sensor-contract.yaml",
          "point-lio.yaml", "navigation.yaml", "gicp.yaml", "map.yaml", "run.json",
          "navigation-before.json", "navigation-after.json", "audit-result.json", "lifecycle.json"})
      check(directory / output);
  }
  for (size_t i = 0; i < arguments.size(); ++i) {
    const auto& key = arguments[i];
    if (key == "--csv" || key == "--render-video" || key == "--xml" || key == "--lidar-ply") {
      const auto path = directory / arguments[i + 1];
      check(path);
      if (key == "--csv" || key == "--render-video") check(path.string() + ".run.txt");
    } else if (key == "--snapshot-dir") {
      check(directory / arguments[i + 1] / "run.txt");
    }
  }
}
}  // namespace

int main(int argc, char** argv) try {
  const auto root = fs::canonical("/proc/self/exe").parent_path().parent_path();
  auto launch = root / "share/sentry/config/launch.yaml";
  auto simulation = root / "share/sentry/config/simulation.yaml";
  std::optional<bool> gui, gamepad;
  bool interactive = true, handover = false;
  std::optional<std::string> duration, scene;
  std::string phase = "full";
  std::vector<std::string> arguments;
  for (int index = 1; index < argc; ++index) {
    const std::string_view argument = argv[index];
    auto value = [&]() -> std::string {
      if (index + 1 == argc || std::string_view(argv[index + 1]).starts_with("--"))
        throw std::runtime_error("Missing value for " + std::string(argument));
      return argv[++index];
    };
    if (argument == "--help" || argument == "-h") {
      help();
      return 0;
    }
    if (argument == "--launch-config")
      launch = value();
    else if (argument == "--config" || argument == "--sentry-yaml")
      simulation = value();
    else if (argument == "--gui" || argument == "--headless")
      gui = argument == "--gui";
    else if (argument == "--gamepad" || argument == "--no-gamepad")
      gamepad = argument == "--gamepad";
    else if (argument == "--ros-handover")
      handover = true;
    else if (argument == "--duration")
      duration = value();
    else if (argument == "--scene" || argument == "--world") {
      const auto selected = value();
      if (scene && *scene != selected)
        throw std::runtime_error("Conflicting --scene/--world selections");
      scene = selected;
    } else if (switches.contains(argument)) {
      if (argument == "--generate-only" || argument == "--preflight") interactive = false;
      arguments.emplace_back(argument);
    } else if (value_options.contains(argument)) {
      if (argument == "--snapshot-dir" || argument == "--render-video") interactive = false;
      arguments.emplace_back(argument);
      arguments.push_back(value());
      if (argument == "--phase") phase = arguments.back();
    } else {
      throw std::runtime_error(
          "Unsupported runtime option: " + std::string(argument) +
          ". See --help; shared parameters cannot be set on the command line.");
    }
  }

  launch = config_path(launch);
  simulation = config_path(simulation);
  bool navigation, experiment;
  try {
    const auto config = YAML::LoadFile(launch.string());
    if (!config.IsMap()) throw std::runtime_error("Expected a YAML mapping");
    experiment = enabled(config, "experiment", false);
    navigation = enabled(config, "navigation", false);
    if (!gui) gui = enabled(config, "gui", true);
    const bool default_gamepad = enabled(config, "gamepad", true);
    if (handover && (!navigation || gamepad == false))
      throw std::runtime_error("--ros-handover requires navigation and gamepad input");
    if ((handover || gamepad == true) && (!*gui || !interactive))
      throw std::runtime_error("Gamepad input requires an interactive window");
    if (handover) gamepad = true;
    if (*gui && interactive && gamepad.value_or(default_gamepad))
      arguments.emplace_back("--gamepad");
    if (!duration && config["duration"]) duration = config["duration"].as<std::string>();
  } catch (const std::exception& error) {
    throw std::runtime_error("Invalid launch configuration " + launch.string() + ": " +
                             error.what());
  }
  // Navigation requires a mapped course. Preserve the empty template for sensor-only runs.
  if (!scene && navigation && (phase == "full" || phase == "navigation")) scene = "rmuc-2026";
  arguments.insert(arguments.end(), {"--scene", scene.value_or("template")});
  const auto delta = launch.parent_path() / "experiment.yaml";
  check_outputs(arguments, launch, simulation, delta, navigation);
  Experiment overrides;
  if (experiment) {
    overrides = read_experiment(delta);
    if (overrides.route && (!navigation || scene != "rmuc-2026" || phase != "full")) {
      overrides.route.reset();
      experiment = false;
    }
    if (experiment) arguments.insert(arguments.end(), {"--experiment-file", delta.string()});
    if (overrides.route) arguments.insert(arguments.end(), {"--rmuc-navigation", *overrides.route});
  }
  if (duration) {
    const auto seconds = sentry::finite_number<double>(*duration);
    if (!seconds || *seconds < .001 || *seconds > std::numeric_limits<int>::max() / 1000.)
      throw std::runtime_error("Invalid duration in seconds: " + *duration);
    arguments.insert(arguments.end(), {"--duration", *duration});
  }
  arguments.insert(arguments.end(), {"--config", simulation.string()});
  // The ROS launcher defaults to headless; standalone defaults to a window.
  if (*gui && navigation) arguments.emplace_back("--gui");
  if (!*gui && !navigation) arguments.emplace_back("--headless");

  auto program = root / "libexec" / (navigation ? "sentry-ros-launch" : "sentry-standalone");
  if (!fs::is_regular_file(program) || access(program.c_str(), X_OK) != 0)
    throw std::runtime_error("Missing or non-executable launcher: " + program.string() +
                             ". Rebuild with ./build.bash.");
  std::cerr << "[launch] launch=" << launch << " simulation=" << simulation
            << " mode=" << (experiment ? "experiment" : "baseline") << " source=embedded"
            << " overrides=" << overrides.route.has_value();
  if (experiment) std::cerr << " experiment=" << delta;
  if (overrides.route) std::cerr << " rmuc-navigation=tunnel-time-v1";
  std::cerr << " gui=" << std::boolalpha << *gui << " navigation=" << navigation;
  if (duration) std::cerr << " duration=" << *duration << "s";
  std::cerr << '\n';

  auto executable = program.string();
  std::vector<char*> command{executable.data()};
  for (auto& argument : arguments) command.push_back(argument.data());
  command.push_back(nullptr);
  execv(executable.c_str(), command.data());
  throw std::system_error(errno, std::generic_category(), "Cannot start " + executable);
} catch (const std::exception& error) {
  std::cerr << "sentry-sim: " << error.what() << '\n';
  return 1;
}
