#pragma once
#include <mujoco/mujoco.h>
#include <sys/types.h>

#include <array>
#include <filesystem>
#include <vector>

namespace sentry {
class WarpLidar {
 public:
  WarpLidar(const mjModel* model, const std::filesystem::path& xml,
            const std::filesystem::path& pattern, const std::filesystem::path& python,
            const std::filesystem::path& worker);
  ~WarpLidar();
  WarpLidar(const WarpLidar&) = delete;
  void scan(const mjModel* model, const mjData* data, int site, size_t cursor, unsigned rays,
            std::vector<std::array<double, 3>>& points, std::vector<uint32_t>& slots);

 private:
  void send(const void* buffer, size_t bytes);
  void receive(void* buffer, size_t bytes);
  void close();
  int socket_ = -1;
  pid_t pid_ = -1;
};
}  // namespace sentry
