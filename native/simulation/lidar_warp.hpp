#pragma once
#include <mujoco/mujoco.h>
#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace sentry {
class WarpLidar {
 public:
  static constexpr size_t kMaxInFlight = 16;

  WarpLidar(const mjModel* model, const std::filesystem::path& xml,
            const std::filesystem::path& pattern, const std::filesystem::path& python,
            const std::filesystem::path& worker);
  ~WarpLidar();
  WarpLidar(const WarpLidar&) = delete;
  WarpLidar& operator=(const WarpLidar&) = delete;

  void submit(const mjModel* model, const mjData* data, int site, uint64_t epoch, size_t cursor,
              unsigned rays);
  bool try_receive(uint64_t& epoch, uint32_t& rays, std::vector<float>& ranges);
  void receive_one(uint64_t& epoch, uint32_t& rays, std::vector<float>& ranges);
  size_t in_flight() const { return in_flight_; }

 private:
  void send_all(const void* buffer, size_t bytes);
  void receive_all(void* buffer, size_t bytes);
  void close();

  int socket_ = -1;
  pid_t pid_ = -1;
  size_t in_flight_ = 0;
  std::vector<int32_t> active_geoms_;
  std::vector<char> send_buffer_;
};
}  // namespace sentry
