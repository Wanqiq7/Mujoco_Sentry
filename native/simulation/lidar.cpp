// Native adaptation of MuJoCo-LiDAR (MIT). See assets/lidar/SOURCE and LICENSE.
#include "lidar.hpp"

#include <dlfcn.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <regex>
#include <stdexcept>

#include "lidar_warp_native.hpp"

namespace sentry {
namespace {
std::unique_ptr<WarpScanner> load_warp(const mjModel* model, int site,
                                       const std::filesystem::path& pattern) {
#ifdef SENTRY_MID360_GPU
  const auto bin = std::filesystem::canonical("/proc/self/exe").parent_path();
  const bool installed = bin.filename() == "libexec";
  const auto module = (installed ? bin.parent_path() / "lib" : bin) / "libmid360_gpu.so";
  const auto resources = installed ? bin.parent_path() / "share/sentry/lidar" : bin / "mid360-aot";
  // Warp owns process-wide CUDA state. Keep its module loaded across session restarts.
  static const auto create = [&] {
    void* library = dlopen(module.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!library) throw std::runtime_error(std::string("MID360 GPU module: ") + dlerror());
    auto factory =
        reinterpret_cast<decltype(&mid360_gpu_create)>(dlsym(library, "mid360_gpu_create"));
    if (!factory) throw std::runtime_error(dlerror());
    return factory;
  }();
  return std::unique_ptr<WarpScanner>(create(model, site, pattern.c_str(), resources.c_str()));
#else
  throw std::runtime_error(
      "MID360 GPU support was disabled at build time. Use --lidar-backend cpu");
#endif
}
}  // namespace

Mid360::Mid360(const mjModel* model, const std::filesystem::path& pattern,
               const std::string& backend, unsigned segments, bool publish_segments)
    : backend_(backend), segments_(segments), publish_segments_(publish_segments) {
  if (segments == 0 || 24000 % segments != 0)
    throw std::invalid_argument("MID360 segments must divide 24000");
  if (backend != "cpu" && backend != "warp")
    throw std::runtime_error("MID360 backend must be cpu or warp");
  site_ = mj_name2id(model, mjOBJ_SITE, "mid360_site");
  if (site_ < 0) throw std::runtime_error("Missing mid360_site; use --rebuild-xml");
  std::ifstream file(pattern, std::ios::binary);
  char prefix[10]{};
  file.read(prefix, 10);
  if (!file || std::memcmp(prefix, "\x93NUMPY\x01\x00", 8) != 0)
    throw std::runtime_error("Invalid MID360 NumPy v1 pattern: " + pattern.string());
  const auto length =
      static_cast<unsigned char>(prefix[8]) + 256 * static_cast<unsigned char>(prefix[9]);
  std::string header(length, '\0');
  file.read(header.data(), length);
  std::smatch shape;
  if (header.find("'<f4'") == std::string::npos ||
      header.find("'fortran_order': False") == std::string::npos ||
      !std::regex_search(header, shape, std::regex(R"('shape': \((\d+), 2\))")))
    throw std::runtime_error("Unsupported MID360 pattern layout");
  const size_t count = std::stoull(shape[1]);
  if (count < 24000 || count > 10000000) throw std::runtime_error("Invalid MID360 pattern size");
  std::vector<std::array<float, 2>> packed(count);
  file.read(reinterpret_cast<char*>(packed.data()), count * sizeof(packed[0]));
  if (!file) throw std::runtime_error("Truncated MID360 pattern");
  local_dirs_.resize(count);
  for (size_t i = 0; i < count; ++i) {
    const double theta = packed[i][0];
    const double phi = packed[i][1];
    if (!std::isfinite(theta) || !std::isfinite(phi))
      throw std::runtime_error("Nonfinite MID360 pattern");
    const double cos_phi = std::cos(phi);
    local_dirs_[i] = {cos_phi * std::cos(theta), cos_phi * std::sin(theta), std::sin(phi)};
  }
  returns_.reserve(24000);
  pending_returns_.reserve(24000);
  frame_segments_.reserve(segments_);
  pending_segments_.reserve(segments_);
  if (backend == "warp") {
    warp_ranges_.reserve(24000 / segments_);
    warp_ = load_warp(model, site_, pattern);
  }
}

Mid360::~Mid360() = default;

bool Mid360::consume_warp_reply(bool blocking) {
  uint64_t reply_epoch = 0;
  uint32_t reply_rays = 0;
  if (!warp_->receive(blocking, reply_epoch, reply_rays, warp_ranges_)) return false;
  // Discard replies belonging to an earlier reset epoch.
  if (reply_epoch != epoch_) return true;
  if (pending_jobs_.empty()) throw std::runtime_error("Unexpected MID360 Warp reply");
  const auto job = pending_jobs_.front();
  pending_jobs_.pop_front();
  if (reply_rays != job.rays) throw std::runtime_error("Mismatched MID360 Warp ray count");
  const size_t n_dirs = local_dirs_.size();
  for (uint32_t i = 0; i < reply_rays; ++i) {
    const float r = warp_ranges_[i];
    if (!std::isfinite(r)) throw std::runtime_error("Nonfinite MID360 Warp range");
    if (r < .1f || r > 40.f) continue;
    const auto& dir = local_dirs_[(job.cursor + i) % n_dirs];
    pending_returns_.push_back(
        {{static_cast<double>(r) * dir[0], static_cast<double>(r) * dir[1],
          static_cast<double>(r) * dir[2]},
         job.segment * job.rays + i,
         job.offset_ns});
  }
  pending_segments_.push_back({job.origin, job.rotation, pending_returns_.size()});
  return true;
}

void Mid360::drain_warp_replies() {
  while (warp_ && warp_->in_flight() > 0) {
    if (!consume_warp_reply(false)) break;
  }
}

void Mid360::finalize_frame() {
  segment_ = 0;
  returns_.swap(pending_returns_);
  frame_segments_.swap(pending_segments_);
  pending_returns_.clear();
  pending_segments_.clear();
  points_ready_ = false;
  time_ = frame_start_;
  ++scans_;
}

void Mid360::reset() {
  ++epoch_;
  cursor_ = scans_ = 0;
  time_ = -1;
  points_.clear();
  points_ready_ = true;
  returns_.clear();
  frame_segments_.clear();
  pending_returns_.clear();
  pending_segments_.clear();
  pending_jobs_.clear();
  segment_ = 0;
  last_sample_ = -1;
  while (warp_ && warp_->in_flight()) consume_warp_reply(true);
}

void Mid360::update(const mjModel* model, mjData* data) {
  if (last_sample_ >= 0 && data->time - last_sample_ < .1 / segments_ - 1e-9) return;
  last_sample_ = data->time;
  if (segment_ == 0) frame_start_ = data->time;
  // Refresh Cartesian poses after the physics integration, without rerunning control.
  mj_kinematics(model, data);
  mj_comPos(model, data);
  const int rays = 24000 / segments_;
  const uint32_t offset_ns = static_cast<uint32_t>(std::llround((data->time - frame_start_) * 1e9));
  std::array<double, 3> origin_arr{};
  std::array<double, 9> rotation_arr{};
  std::copy_n(data->site_xpos + 3 * site_, 3, origin_arr.data());
  std::copy_n(data->site_xmat + 9 * site_, 9, rotation_arr.data());

  if (warp_) {
    drain_warp_replies();
    while (warp_->in_flight() >= WarpScanner::kMaxInFlight) consume_warp_reply(true);
    pending_jobs_.push_back(
        {cursor_, static_cast<unsigned>(rays), segment_, offset_ns, origin_arr, rotation_arr});
    warp_->submit(data, epoch_, cursor_, rays);
    cursor_ = (cursor_ + rays) % local_dirs_.size();
    if (++segment_ == segments_ || publish_segments_) {
      while (!pending_jobs_.empty()) consume_warp_reply(true);
      finalize_frame();
    }
    return;
  }

  std::vector<mjtNum> directions(3 * rays), ranges(rays);
  std::vector<int> geoms(rays);
  const auto* origin = data->site_xpos + 3 * site_;
  const auto* rotation = data->site_xmat + 9 * site_;
  const size_t n_dirs = local_dirs_.size();
  for (int i = 0; i < rays; ++i) {
    const auto& local = local_dirs_[(cursor_ + i) % n_dirs];
    mju_mulMatVec3(directions.data() + 3 * i, rotation, local.data());
  }
  // Only visible scene geometry; collision proxies (group 3) are not optical surfaces.
  const mjtByte groups[6] = {1, 1, 1, 0, 0, 0};
  mj_multiRay(model, data, origin, directions.data(), groups, 1, model->site_bodyid[site_],
              geoms.data(), ranges.data(), nullptr, rays, 40.0);
  for (int i = 0; i < rays; ++i) {
    if (geoms[i] >= 0 && ranges[i] >= .1 && ranges[i] <= 40.0) {
      const auto& local = local_dirs_[(cursor_ + i) % n_dirs];
      pending_returns_.push_back(
          {{ranges[i] * local[0], ranges[i] * local[1], ranges[i] * local[2]},
           segment_ * rays + static_cast<uint32_t>(i),
           offset_ns});
    }
  }
  pending_segments_.push_back({origin_arr, rotation_arr, pending_returns_.size()});
  cursor_ = (cursor_ + rays) % n_dirs;
  if (++segment_ == segments_ || publish_segments_) finalize_frame();
}

const std::vector<std::array<double, 3>>& Mid360::points() const {
  if (!points_ready_) {
    points_.clear();
    points_.reserve(returns_.size());
    size_t index = 0;
    for (const auto& seg : frame_segments_) {
      for (; index < seg.return_end; ++index) {
        mjtNum world[3];
        mju_mulMatVec3(world, seg.rotation.data(), returns_[index].local.data());
        points_.push_back(
            {seg.origin[0] + world[0], seg.origin[1] + world[1], seg.origin[2] + world[2]});
      }
    }
    points_ready_ = true;
  }
  return points_;
}

void Mid360::save(const std::filesystem::path& path) const {
  const auto& pts = points();
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
  std::ofstream file(path);
  file << "ply\nformat ascii 1.0\ncomment MID360 world frame metres time " << time_
       << "\nelement vertex " << pts.size()
       << "\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
  file << std::setprecision(12);
  for (const auto& p : pts) file << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
  if (!file) throw std::runtime_error("Cannot write MID360 cloud: " + path.string());
}
}  // namespace sentry
