#pragma once
#include <fstream>
#include <string>

#include "session.hpp"
namespace sentry {
struct Options {
  Config config;
  std::filesystem::path assets, model_dir, xml, csv, snapshot_dir, video, config_file;
  std::string move_profile = "none", mode = "dynamics", camera = "iso";
  double duration = 4.5, move_duration = 8, slope_angle = 0;
  int fps = 30, width = 1440, height = 900;
  bool benchmark = false;
  bool headless = false, generate_only = false, rebuild = false, full_mesh = false,
       follow_camera = true, check = false;
};
Options options(int argc, char** argv);
void record_provenance(const Options&);
std::array<double, 2> move_profile(const Options&, double time);
class Recorder {
 public:
  explicit Recorder(const std::filesystem::path& path);
  void append(const Sample&);

 private:
  std::ofstream file_;
};
void viewer(Session&, const Options&, Recorder&);
void media(Session&, const Options&, Recorder&);
}  // namespace sentry
