#include <unistd.h>

#include <chrono>
#include <cmath>
#include <iostream>

#include "app.hpp"
#include "model.hpp"
int main(int argc, char** argv) try {
  auto o = sentry::options(argc, argv);
  std::filesystem::path temporary;
  struct TemporaryModel {
    std::filesystem::path& path;
    bool keep = false;
    ~TemporaryModel() {
      if (!keep && !path.empty()) {
        std::error_code error;
        std::filesystem::remove_all(path, error);
      }
    }
  } cleanup{temporary};
  if (o.xml.empty()) {
    char pattern[] = "/tmp/sentry-mujoco-XXXXXX";
    auto* path = mkdtemp(pattern);
    if (!path) throw std::runtime_error("Cannot create temporary model directory");
    temporary = path;
    o.xml = temporary / "sentry_real.xml";
  }
  if (o.slope_angle) o.config.main_deg = o.slope_angle;
  sentry::Terrain terrain{o.config.ramp_start,    o.config.ramp_y,      o.config.ramp_width,
                          o.config.gentle_length, o.config.main_length, o.config.platform_length,
                          o.config.gentle_deg,    o.config.main_deg};
  if (o.rebuild || !std::filesystem::exists(o.xml))
    sentry::build_model(o.assets, o.model_dir, o.xml, o.full_mesh, terrain);
  if (o.generate_only) {
    cleanup.keep = true;
    std::cout << o.xml << '\n';
    return 0;
  }
  sentry::record_provenance(o);
  sentry::Session sim(o.xml, o.config);
  if (o.slope_angle) sim.place_on_slope(o.slope_angle);
  sentry::Recorder recorder(o.csv);
  const double initial_x = sim.sample().x;
  auto start = std::chrono::steady_clock::now();
  if (!o.snapshot_dir.empty() || !o.video.empty())
    sentry::media(sim, o, recorder);
  else if (!o.headless)
    sentry::viewer(sim, o, recorder);
  else {
    double st = 0, sx = 0, stt = 0, stx = 0;
    int n = 0;
    for (int i = 0; i < std::llround(o.duration * 1000); ++i) {
      auto move = sentry::move_profile(o, sim.sample().time);
      sim.command(move[0], move[1]);
      sim.step();
      auto s = sim.sample();
      recorder.append(s);
      if (!std::isfinite(s.x) || std::abs(s.roll) > 1.5)
        throw std::runtime_error("Simulation became unstable");
      if (s.time > std::min(1., o.duration / 2)) {
        ++n;
        st += s.time;
        sx += s.x;
        stt += s.time * s.time;
        stx += s.time * s.x;
      }
    }
    auto s = sim.sample();
    double denominator = n * stt - st * st;
    double drift = denominator > 0 ? (n * stx - st * sx) / denominator : 0;
    std::cout << "{\"duration_s\":" << s.time << ",\"x_m\":" << s.x << ",\"y_m\":" << s.y
              << ",\"drift_rate_mps\":" << drift << ",\"pitch_rad\":" << s.pitch << "}\n";
    if (o.check && o.slope_angle && (std::abs(s.x - initial_x) > .04 || std::abs(drift) > .004))
      throw std::runtime_error("Slope drift exceeded acceptance bounds");
  }
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::cerr << "Simulation/wall throughput: " << sim.sample().time / wall << "x\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "sentry-sim: " << e.what() << '\n';
  return 1;
}
