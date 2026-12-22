#pragma once
#include <fstream>
#include <optional>
#include <string>

#include "session.hpp"
namespace sentry {
struct Options {
  std::optional<double> rate;
  Config config;
  std::filesystem::path experiment_file;
  std::filesystem::path assets, model_dir, xml, csv, snapshot_dir, video, lidar_ply, scene;
  std::string move_profile = "none", mode = "dynamics", camera = "iso";
  double duration = 4.5, move_duration = 8, slope_angle = 0;
  int fps = 30, viewer_fps = 60, width = 1440, height = 900;
  bool desktop_gamepad = false;
  bool wait_for_localization = false;
  bool benchmark = false, duration_set = false, resuming = false;
  bool headless = false, generate_only = false, rebuild = false, full_mesh = false,
       follow_camera = true, check = false;
};
Options options(int argc, char** argv, bool use_firmware_control = true);
void prepare_model(Options&);
void record_provenance(const Options&);
bool record_control_change(const Options&, double time, const char* field, bool enabled);
std::array<double, 2> move_profile(const Options&, double time);
class Recorder {
 public:
  explicit Recorder(const std::filesystem::path& path);
  void append(const Sample&);

 private:
  std::ofstream file_;
};
// Private child-to-owner protocol, also consumed by the ROS launcher.
inline constexpr int kResetRequested = 75;
enum class ViewerExit { Closed, Reset };
ViewerExit viewer(Session&, const Options&, Recorder&);
void media(Session&, const Options&, Recorder&);
}  // namespace sentry
