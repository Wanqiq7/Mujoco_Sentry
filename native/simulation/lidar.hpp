#pragma once
#include <mujoco/mujoco.h>

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace sentry {
// MuJoCo-LiDAR's Livox pattern and CPU ray convention, in a native runtime.
class WarpLidar;
class Mid360 {
 public:
  struct Return {
    std::array<double, 3> local;
    uint32_t slot;
    uint32_t offset_ns = 0;
  };
  Mid360(const mjModel* model, const std::filesystem::path& pattern,
         const std::string& backend = "cpu", const std::filesystem::path& xml = {},
         const std::filesystem::path& python = {}, const std::filesystem::path& worker = {},
         unsigned segments = 1);
  ~Mid360();
  const std::string& backend() const { return backend_; }
  void update(const mjModel* model, mjData* data);
  void reset();
  void save(const std::filesystem::path& path) const;
  const std::vector<std::array<double, 3>>& points() const { return points_; }
  const std::vector<Return>& returns() const { return returns_; }
  double time() const { return time_; }
  size_t scans() const { return scans_; }

 private:
  std::unique_ptr<WarpLidar> warp_;
  std::string backend_;
  int site_;
  size_t cursor_ = 0, scans_ = 0;
  unsigned segments_ = 1, segment_ = 0;
  double last_sample_ = -1, frame_start_ = 0;
  double time_ = -1;
  std::vector<std::array<double, 2>> angles_;
  std::vector<std::array<double, 3>> points_;
  std::vector<Return> returns_;
  std::vector<Return> pending_returns_;
  std::vector<std::array<double, 3>> pending_points_;
};
}  // namespace sentry
