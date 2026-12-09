// Native adaptation of MuJoCo-LiDAR (MIT). See assets/lidar/SOURCE and LICENSE.
#include "lidar.hpp"

#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <regex>
#include <stdexcept>

#include "lidar_warp.hpp"

namespace sentry {
Mid360::Mid360(const mjModel* model, const std::filesystem::path& pattern,
               const std::string& backend, const std::filesystem::path& xml,
               const std::filesystem::path& python, const std::filesystem::path& worker,
               unsigned segments)
    : backend_(backend), segments_(segments) {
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
  angles_.resize(count);
  std::vector<std::array<float, 2>> packed(count);
  file.read(reinterpret_cast<char*>(packed.data()), count * sizeof(packed[0]));
  for (size_t i = 0; i < count; ++i) angles_[i] = {packed[i][0], packed[i][1]};
  if (!file) throw std::runtime_error("Truncated MID360 pattern");
  for (const auto& a : angles_)
    if (!std::isfinite(a[0]) || !std::isfinite(a[1]))
      throw std::runtime_error("Nonfinite MID360 pattern");
  if (backend == "warp") warp_ = std::make_unique<WarpLidar>(model, xml, pattern, python, worker);
}
Mid360::~Mid360() = default;
void Mid360::reset() {
  cursor_ = scans_ = 0;
  time_ = -1;
  points_.clear();
  returns_.clear();
  pending_returns_.clear();
  pending_points_.clear();
  segment_ = 0;
  last_sample_ = -1;
}
void Mid360::update(const mjModel* model, mjData* data) {
  if (last_sample_ >= 0 && data->time - last_sample_ < .1 / segments_ - 1e-9) return;
  last_sample_ = data->time;
  if (segment_ == 0) frame_start_ = data->time;
  // Refresh Cartesian poses after the last integration substep, without rerunning control.
  mj_kinematics(model, data);
  mj_comPos(model, data);
  const int rays = 24000 / segments_;
  std::vector<uint32_t> slots;
  std::vector<std::array<double, 3>> chunk;
  if (warp_) {
    warp_->scan(model, data, site_, cursor_, rays, chunk, slots);
  } else {
    std::vector<mjtNum> directions(3 * rays), ranges(rays);
    std::vector<int> geoms(rays);
    const auto* origin = data->site_xpos + 3 * site_;
    const auto* rotation = data->site_xmat + 9 * site_;
    for (int i = 0; i < rays; ++i) {
      const auto& a = angles_[(cursor_ + i) % angles_.size()];
      mjtNum local[3] = {std::cos(a[1]) * std::cos(a[0]), std::cos(a[1]) * std::sin(a[0]),
                         std::sin(a[1])};
      mju_mulMatVec3(directions.data() + 3 * i, rotation, local);
    }
    // Only visible scene geometry; collision proxies (group 3) are not optical surfaces.
    const mjtByte groups[6] = {1, 1, 1, 0, 0, 0};
    mj_multiRay(model, data, origin, directions.data(), groups, 1, model->site_bodyid[site_],
                geoms.data(), ranges.data(), nullptr, rays, 40.0);
    for (int i = 0; i < rays; ++i)
      if (geoms[i] >= 0 && ranges[i] >= .1 && ranges[i] <= 40.0) {
        chunk.push_back({origin[0] + ranges[i] * directions[3 * i],
                         origin[1] + ranges[i] * directions[3 * i + 1],
                         origin[2] + ranges[i] * directions[3 * i + 2]});
        slots.push_back(i);
      }
  }
  for (size_t i = 0; i < chunk.size(); ++i) {
    mjtNum relative[3], local[3];
    for (int axis = 0; axis < 3; ++axis)
      relative[axis] = chunk[i][axis] - data->site_xpos[3 * site_ + axis];
    mju_mulMatTVec3(local, data->site_xmat + 9 * site_, relative);
    pending_returns_.push_back(
        {{local[0], local[1], local[2]},
         segment_ * rays + slots[i],
         static_cast<uint32_t>(std::llround((data->time - frame_start_) * 1e9))});
  }
  pending_points_.insert(pending_points_.end(), chunk.begin(), chunk.end());
  cursor_ = (cursor_ + rays) % angles_.size();
  if (++segment_ == segments_) {
    segment_ = 0;
    points_.swap(pending_points_);
    returns_.swap(pending_returns_);
    pending_points_.clear();
    pending_returns_.clear();
    time_ = frame_start_;
    ++scans_;
  }
}
void Mid360::save(const std::filesystem::path& path) const {
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
  std::ofstream file(path);
  file << "ply\nformat ascii 1.0\ncomment MID360 world frame metres time " << time_
       << "\nelement vertex " << points_.size()
       << "\nproperty double x\nproperty double y\nproperty double z\nend_header\n";
  file << std::setprecision(12);
  for (const auto& p : points_) file << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
  if (!file) throw std::runtime_error("Cannot write MID360 cloud: " + path.string());
}
}  // namespace sentry
