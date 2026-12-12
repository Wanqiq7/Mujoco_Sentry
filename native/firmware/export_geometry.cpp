#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
double positive(const YAML::Node& geometry, const char* key) {
  const auto value = geometry[key].as<double>(0);
  if (!std::isfinite(value) || value <= 0)
    throw std::runtime_error(std::string("Expected positive chassis.chassis_param.") + key);
  return value;
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 3) throw std::runtime_error("Expected firmware YAML and output header");
  const auto modules = YAML::LoadFile(argv[1])["modules"];
  YAML::Node geometry;
  for (const auto& module : modules) {
    if (module["id"].as<std::string>("") != "chassis") continue;
    for (const auto& argument : module["args"]) {
      if (!argument["param"]) continue;
      if (!geometry.IsNull()) throw std::runtime_error("Duplicate chassis parameters");
      geometry = argument["param"]["chassis_param"];
    }
  }
  const double radius = positive(geometry, "wheel_radius");
  const double offset = positive(geometry, "wheel_to_center");
  std::ofstream header(argv[2]);
  header << std::setprecision(std::numeric_limits<double>::max_digits10)
         << "#pragma once\nnamespace sentry::nominal {\n"
         << "inline constexpr double wheel_radius = " << radius << ";\n"
         << "inline constexpr double wheel_to_center = " << offset << ";\n}\n";
  header.close();
  if (!header) throw std::runtime_error("Cannot write nominal geometry header");
} catch (const std::exception& error) {
  std::cerr << "Cannot import nominal geometry: " << error.what() << '\n';
  return 1;
}
