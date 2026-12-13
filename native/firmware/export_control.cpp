#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>

namespace {
std::string scalar(const YAML::Node& node, const std::string& path) {
  if (!node.IsScalar()) throw std::runtime_error("Expected a scalar at " + path);
  return node.Scalar();
}

YAML::Node module_args(const YAML::Node& root, const std::string& id) {
  YAML::Node args(YAML::NodeType::Map);
  bool found = false;
  for (const auto& item : root) {
    if (!item["id"] || item["id"].as<std::string>() != id) continue;
    if (found || !item["args"].IsSequence()) throw std::runtime_error("Invalid args for " + id);
    found = true;
    for (const auto& group : item["args"]) {
      if (!group.IsMap()) throw std::runtime_error("Invalid argument group for " + id);
      for (const auto& field : group) {
        const auto key = field.first.as<std::string>();
        if (args[key]) throw std::runtime_error("Duplicate argument: " + id + "." + key);
        args[key] = field.second;
      }
    }
  }
  if (!found) throw std::runtime_error("Missing module " + id);
  return args;
}

std::string literal(const std::string& text, const std::string& path) {
  static const std::regex number(R"([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?[fF]?)");
  if (text == "true" || text == "false") return text;
  if (std::regex_match(text, number)) {
    const auto last = text.back();
    const auto value = (last == 'f' || last == 'F') ? text.substr(0, text.size() - 1) : text;
    if (value.find_first_of(".eE") == std::string::npos) {
      return std::to_string(std::stoll(value));
    }
    return text;
  }
  throw std::runtime_error("Unsupported control value at " + path + ": " + text);
}

std::map<std::string, std::string> aggregate(const YAML::Node& node, const std::string& path,
                                             const std::string& type) {
  std::map<std::string, std::string> values;
  const auto add = [&](const std::string& field, const std::string& value) {
    if (!values.emplace(field, value).second)
      throw std::runtime_error("Duplicate field at " + path + "." + field);
  };
  if (node.IsMap()) {
    for (const auto& entry : node) {
      auto field = entry.first.as<std::string>();
      add(field, scalar(entry.second, path + "." + field));
    }
  } else {
    auto text = scalar(node, path);
    if (text.starts_with(type)) text.erase(0, type.size());
    const auto begin = text.find_first_not_of(" \t\n\r");
    const auto end = text.find_last_not_of(" \t\n\r");
    if (begin == std::string::npos || text[begin] != '{' || text[end] != '}')
      throw std::runtime_error("Expected a designated initializer at " + path);
    text = text.substr(begin + 1, end - begin - 1);
    static const std::regex member(R"(\s*\.([a-zA-Z_][a-zA-Z_0-9]*)\s*=\s*([^,\s]+)\s*)");
    std::istringstream members(text);
    std::string item;
    while (std::getline(members, item, ',')) {
      if (item.find_first_not_of(" \t\n\r") == std::string::npos) {
        if (members.eof()) break;
        throw std::runtime_error("Empty initializer member at " + path);
      }
      std::smatch match;
      if (!std::regex_match(item, match, member))
        throw std::runtime_error("Unsupported initializer member at " + path + ": " + item);
      add(match[1], match[2]);
    }
  }
  return values;
}

class Export {
 public:
  explicit Export(std::ostream& output) : output_(output) {}

  void assign(const std::string& destination, const std::string& value) {
    output_ << "  " << destination << " = " << value << ";\n";
    provenance_ << destination << ": " << value << '\n';
  }

  void fields(const std::string& destination, const YAML::Node& source,
              std::string_view keys) {
    std::istringstream names{std::string(keys)};
    for (std::string field; names >> field;) {
      const auto path = destination + "." + field;
      assign(path, literal(scalar(source[field], path), path));
    }
  }

  void object(const std::string& destination, const YAML::Node& source,
              const std::string& type, std::string_view keys, bool replace = true,
              std::string_view excluded = {}, std::string_view required = {}) {
    const auto has = [](std::string_view list, const std::string& field) {
      return (" " + std::string(list) + " ").find(" " + field + " ") != std::string::npos;
    };
    const auto values = aggregate(source, destination, type);
    std::istringstream required_names{std::string(required)};
    for (std::string field; required_names >> field;)
      if (!values.contains(field)) throw std::runtime_error("Missing control field " + destination + "." + field);
    if (replace) assign(destination, "{}");
    for (const auto& [field, value] : values) {
      const auto path = destination + "." + field;
      if (has(excluded, field)) continue;
      if (!has(keys, field)) throw std::runtime_error("Unsupported control field " + path);
      assign(path, literal(value, path));
    }
  }

  std::string provenance() const { return provenance_.str(); }

 private:
  std::ostream& output_;
  std::ostringstream provenance_;
};

void export_gimbal(Export& writer, const YAML::Node& source) {
  constexpr auto pid_fields = "k p i d i_limit out_limit cycle";
  constexpr auto smc_fields = "c k epsilon q p error_deadband_rad ftsmc_switch_rad sat_boundary ftsmc_enable";
  constexpr auto lqr_tuning = "k_position k_velocity k_integral integral_limit_nm antiwindup_rate_s "
                             "eso_bandwidth_rad_s eso_gain disturbance_limit_nm compensation_limit_nm "
                             "compensation_slew_nm_s velocity_error_filter_tau_s";
  constexpr auto lqr_config = "joint_margin_rad torque_slew_nm_s dt_min_s dt_max_s feedback_timeout_s "
                             "reference_timeout_s position_min_rad position_max_rad velocity_limit_rad_s tracking_error_limit_rad "
                             "parent_acceleration_filter_tau_s";
  constexpr auto lqr_required = "torque_slew_nm_s dt_min_s dt_max_s feedback_timeout_s reference_timeout_s "
                               "position_min_rad position_max_rad velocity_limit_rad_s tracking_error_limit_rad";
  std::set<std::string> lqr_axes;
  for (const std::string mode : {"manual", "auto_aim"}) {
    const auto group = source[mode];
    const auto destination = "gimbal." + mode + ".";
    const auto pitch_algorithm = scalar(group["pitch_algorithm"], destination + "pitch_algorithm");
    const auto syaw_algorithm = scalar(group["syaw_algorithm"], destination + "syaw_algorithm");
    for (const std::string pid : {"pid_pit_angle", "pid_pit_omega"}) {
      writer.object(destination + pid, group[pid], "LibXR::PID<float>::Param", pid_fields, true, {},
                    pitch_algorithm == "Gimbal::Algorithm::LEGACY" ? "p" : "");
    }
    for (const std::string smc : {"yaw_smc", "syaw_smc", "fold_smc"}) {
      const bool active = smc == "yaw_smc" || (smc == "fold_smc" && mode == "manual") ||
                          (smc == "syaw_smc" && syaw_algorithm == "Gimbal::Algorithm::LEGACY");
      writer.object(destination + smc, group[smc], "YawSmc::Param", smc_fields, true, {},
                    active ? "c k epsilon" : "");
    }
    for (const std::string axis : {"syaw", "pitch"}) {
      const auto key = axis + "_algorithm";
      const auto algorithm = scalar(group[key], destination + key);
      if (algorithm != "Gimbal::Algorithm::LEGACY" && algorithm != "Gimbal::Algorithm::LQR_ESO")
        throw std::runtime_error("Unsupported algorithm at " + destination + key);
      const bool lqr = algorithm == "Gimbal::Algorithm::LQR_ESO";
      if (lqr) lqr_axes.insert(axis);
      writer.assign(destination + key, algorithm);
      writer.object(destination + axis + "_lqr", group[axis + "_lqr"], "Gimbal::LqrTuning", lqr_tuning,
                    true, {}, lqr ? "k_position disturbance_limit_nm compensation_limit_nm compensation_slew_nm_s" : "");
    }
  }
  writer.fields("gimbal", source, "yaw_torque_limit_nm syaw_torque_limit_nm fold_torque_limit_nm "
                "fold_tolerance_rad yaw_follow_deadband_rad auto_aim_recenter_trigger_min_rad "
                "auto_aim_recenter_trigger_max_rad fold_ramp_rad_s manual_configuration_interlock "
                "pitch_lqr_torque_limit_nm lqr_prepare_timeout_s");
  writer.fields("gimbal.patrol", source["patrol"], "big_yaw_period_s small_yaw_amplitude_rad "
                "small_yaw_period_s pitch_amplitude_rad pitch_period_s pitch_turn_fraction");
  writer.fields("gimbal.yaw_disturbance", source["yaw_disturbance"], "enabled filter_time_constant_s");
  for (const std::string axis : {"syaw", "pitch"}) {
    const auto field = axis + "_lqr";
    writer.object("gimbal." + field, source[field], "Gimbal::LqrAxisParam", lqr_config, false,
                  "damping_nm_s_rad coulomb_nm coulomb_velocity_rad_s",
                  lqr_axes.contains(axis) ? lqr_required : "");
  }
}

std::string nominal_geometry(const YAML::Node& geometry) {
  const auto positive = [&](const char* key) {
    const auto value = geometry[key].as<double>(0);
    if (!std::isfinite(value) || value <= 0)
      throw std::runtime_error(std::string("Expected positive chassis.chassis_param.") + key);
    return value;
  };
  std::ostringstream header;
  header << std::setprecision(std::numeric_limits<double>::max_digits10)
         << "#pragma once\nnamespace sentry::nominal {\n"
         << "inline constexpr double wheel_radius = " << positive("wheel_radius") << ";\n"
         << "inline constexpr double wheel_to_center = " << positive("wheel_to_center") << ";\n}\n";
  return header.str();
}

void write_if_changed(const char* path, const std::string& content) {
  std::ifstream current(path);
  if (current && std::string(std::istreambuf_iterator<char>(current), {}) == content) return;
  std::ofstream output(path);
  output << content;
  output.close();
  if (!output) throw std::runtime_error(std::string("Cannot write generated header: ") + path);
}

void export_chassis(Export& writer, const YAML::Node& source) {
  writer.fields("chassis.chassis_param", source["chassis_param"],
                "rotor_speed_scale max_acceleration_mps2 max_angular_acceleration_rad_s2 "
                "wheel_resistance error_compensation rotor_omega_min_scale rotor_buffer_low_j "
                "rotor_buffer_high_j rotor_scale_lpf_alpha ff_max_force_n ff_max_torque_nm "
                "variable_rotor_omega_min_rad_s variable_rotor_omega_max_rad_s variable_rotor_min_step_rad_s "
                "variable_rotor_max_accel_rad_s2 variable_rotor_dwell_min_s variable_rotor_dwell_max_s "
                "variable_rotor_direction");
  for (const std::string field : {"pid_follow", "pid_velocity_x", "pid_velocity_y", "pid_omega",
                                  "pid_wheel_speed_0", "pid_wheel_speed_1", "pid_wheel_speed_2", "pid_wheel_speed_3"})
    writer.object("chassis." + field, source[field], "LibXR::PID<float>::Param", "k p i d i_limit out_limit cycle",
                  true, {}, "p");
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 4)
    throw std::runtime_error("Usage: sentry-export-control SENTRY_YAML CONTROL_HEADER GEOMETRY_HEADER");
  const auto root = YAML::LoadFile(argv[1])["modules"];
  if (!root.IsSequence()) throw std::runtime_error("Expected a list of firmware modules");
  const auto cmd = module_args(root, "cmd");
  const auto gimbal = module_args(root, "gimbal");
  const auto chassis = module_args(root, "chassis");
  const auto cmd_mode = scalar(cmd["mode"], "cmd.mode");
  if (cmd_mode != "CMD::Mode::CMD_OP_CTRL" && cmd_mode != "CMD::Mode::CMD_AUTO_CTRL")
    throw std::runtime_error("Unsupported cmd.mode: " + cmd_mode);
  std::ostringstream header;
  Export writer(header);
  header << "#pragma once\n\nnamespace sentry::imported_control {\n"
         << "inline constexpr auto cmd_mode = " << cmd_mode << ";\n"
         << "inline void apply(Gimbal::Param& gimbal) {\n";
  export_gimbal(writer, gimbal["param"]);
  header << "}\ninline void apply(Chassis<Omni>::Param& chassis) {\n";
  export_chassis(writer, chassis["param"]);
  header << "}\ninline constexpr auto description = R\"sentry(cmd.mode: " << cmd_mode
         << '\n' << writer.provenance() << ")sentry\";\n}\n";
  const auto geometry = nominal_geometry(chassis["param"]["chassis_param"]);
  write_if_changed(argv[2], header.str());
  write_if_changed(argv[3], geometry);
  return 0;
} catch (const std::exception& error) {
  std::cerr << "Cannot import firmware control configuration: " << error.what() << '\n';
  return 1;
}
