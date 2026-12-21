#pragma once
#include <mujoco/mujoco.h>

#include <array>
#include <cstdint>
#include <deque>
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
         unsigned segments = 1, bool publish_segments = false);
  ~Mid360();
  const std::string& backend() const { return backend_; }
  void update(const mjModel* model, mjData* data);
  void reset();
  void save(const std::filesystem::path& path) const;
  const std::vector<std::array<double, 3>>& points() const;
  const std::vector<Return>& returns() const { return returns_; }
  bool publishes_segments() const { return publish_segments_; }
  double time() const { return time_; }
  size_t scans() const { return scans_; }

 private:
  struct SegmentPose {
    std::array<double, 3> origin;
    std::array<double, 9> rotation;
    size_t return_end;
  };
  struct PendingJob {
    size_t cursor;
    unsigned rays;
    unsigned segment;
    uint32_t offset_ns;
    std::array<double, 3> origin;
    std::array<double, 9> rotation;
  };

  bool consume_warp_reply(bool blocking);
  void drain_warp_replies();
  void finalize_frame();

  std::unique_ptr<WarpLidar> warp_;
  std::string backend_;
  int site_;
  uint64_t epoch_ = 1;
  size_t cursor_ = 0, scans_ = 0;
  unsigned segments_ = 1, segment_ = 0;
  bool publish_segments_;
  double last_sample_ = -1, frame_start_ = 0;
  double time_ = -1;
  std::vector<std::array<double, 3>> local_dirs_;
  mutable std::vector<std::array<double, 3>> points_;
  mutable bool points_ready_ = true;
  std::vector<Return> returns_;
  std::vector<SegmentPose> frame_segments_;
  std::vector<Return> pending_returns_;
  std::vector<SegmentPose> pending_segments_;
  std::deque<PendingJob> pending_jobs_;
  std::vector<float> warp_ranges_;
};
}  // namespace sentry
