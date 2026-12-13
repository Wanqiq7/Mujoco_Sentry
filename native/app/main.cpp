#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <iostream>
#include <optional>
#include <system_error>

#include "app.hpp"
#include "playback.hpp"
#include "model.hpp"

namespace {
// Fork only from the single-threaded startup state, before creating a Session,
// a window or sensor workers. The owner keeps the parsed options, generated
// model and recording open; no mutable simulation state survives an epoch.
std::optional<int> supervise_desktop() {
  const auto owner = getpid();
  for (;;) {
    const auto pid = fork();
    if (pid < 0) throw std::system_error(errno, std::generic_category(), "Cannot start session");
    if (pid == 0) {
      if (prctl(PR_SET_PDEATHSIG, SIGTERM) < 0 || getppid() != owner) _exit(1);
      return std::nullopt;
    }
    int status;
    while (waitpid(pid, &status, 0) < 0) {
      if (errno != EINTR) throw std::system_error(errno, std::generic_category(), "waitpid");
    }
    if (WIFSIGNALED(status)) return 128 + WTERMSIG(status);
    if (WEXITSTATUS(status) != sentry::kResetRequested) return WEXITSTATUS(status);
    std::cerr << "[reset] Starting a fresh session with the original configuration\n";
  }
}
}  // namespace

int main(int argc, char** argv) try {
  auto o = sentry::options(argc, argv);
  const bool media = !o.snapshot_dir.empty() || !o.video.empty();
  const bool desktop = !o.headless && !media;
  if (o.desktop_gamepad && (o.headless || media || o.config.kinematic))
    throw std::runtime_error("Gamepad input requires an interactive window in dynamics mode");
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
  sentry::prepare_model(o);
  if (o.generate_only) {
    cleanup.keep = true;
    std::cout << o.xml << '\n';
    return 0;
  }
  sentry::record_provenance(o);
  sentry::Recorder recorder(o.csv);
  if (desktop) {
    // This descriptor lives until the supervisor exits and is never inherited by exec.
    o.config.startup_model.fd = memfd_create("startup.mjb", MFD_CLOEXEC | MFD_ALLOW_SEALING);
    if (o.config.startup_model.fd < 0)
      throw std::system_error(errno, std::generic_category(), "Cannot allocate startup model");
    if (const auto result = supervise_desktop()) return *result;
    o.resuming = o.config.startup_model.ready();
    cleanup.keep = true;  // Only the owner removes the temporary model.
  }
  sentry::Session sim(o.xml, o.config);
  if (o.slope_angle) sim.place_on_slope(o.slope_angle);
  const double initial_x = sim.sample().x;
  auto start = std::chrono::steady_clock::now();
  if (media)
    sentry::media(sim, o, recorder);
  else if (desktop) {
    if (sentry::viewer(sim, o, recorder) == sentry::ViewerExit::Reset)
      return sentry::kResetRequested;
  } else {
    double st = 0, sx = 0, stt = 0, stx = 0;
    int n = 0;
    sentry::Playback playback(o.rate.value_or(0.));
    const auto steps = sentry::simulation_steps(o.duration);
    for (long long i = 0; i < steps; ++i) {
      while (!playback.take_step()) playback.idle();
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
    std::cout << "{\"duration_s\":" << s.time << ",\"steps\":" << steps
              << ",\"step_s\":" << sentry::kSimulationPeriodSeconds
              << ",\"x_m\":" << s.x << ",\"y_m\":" << s.y
              << ",\"drift_rate_mps\":" << drift << ",\"pitch_rad\":" << s.pitch << "}\n";
    if (o.check && o.slope_angle && (std::abs(s.x - initial_x) > .04 || std::abs(drift) > .004))
      throw std::runtime_error("Slope drift exceeded acceptance bounds");
  }
  if (const auto* lidar = sim.lidar()) {
    if (!o.lidar_ply.empty()) lidar->save(o.lidar_ply);
    std::cerr << "MID360 (" << lidar->backend() << "): " << lidar->scans() << " scans, latest "
              << lidar->points().size() << " hits at " << lidar->time() << " s\n";
  }
  double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::cerr << "Simulation/wall throughput: " << sim.sample().time / wall << "x\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << "sentry-sim: " << e.what() << '\n';
  return 1;
}
