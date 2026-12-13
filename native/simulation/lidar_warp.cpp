#include "lidar_warp.hpp"

#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <stdexcept>
extern char** environ;

namespace sentry {
WarpLidar::WarpLidar(const mjModel* model, const std::filesystem::path& xml,
                     const std::filesystem::path& pattern, const std::filesystem::path& python,
                     const std::filesystem::path& worker) {
  if (!std::filesystem::is_regular_file(python) || !std::filesystem::is_regular_file(worker))
    throw std::runtime_error(
        "MID360 Warp requires its Python environment and worker; use "
        "--lidar-python PATH or --lidar-backend cpu");
  int sockets[2];
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, sockets))
    throw std::runtime_error("Cannot create MID360 worker socket");
  socket_ = sockets[0];
  // Move the child descriptor above standard descriptors before dup2 to fd 3.
  // The parent socket can itself be fd 3, so close it before duplicating.
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_addclose(&actions, sockets[0]);
  posix_spawn_file_actions_adddup2(&actions, sockets[1], 3);
  if (sockets[1] != 3) posix_spawn_file_actions_addclose(&actions, sockets[1]);
  std::string exe = python.string(), script = worker.string(), model_file = xml.string(),
              pattern_file = pattern.string();
  char* argv[] = {exe.data(), script.data(), model_file.data(), pattern_file.data(), nullptr};
  int error = posix_spawn(&pid_, exe.c_str(), &actions, nullptr, argv, environ);
  posix_spawn_file_actions_destroy(&actions);
  ::close(sockets[1]);
  if (error) {
    pid_ = -1;
    close();
    throw std::runtime_error("Cannot start MID360 Warp worker: " +
                             std::string(std::strerror(error)));
  }
  try {
    uint32_t ready[2];
    receive(ready, sizeof(ready));
    if (ready[0] != 0x4D494434 || ready[1] != static_cast<uint32_t>(model->ngeom))
      throw std::runtime_error("MID360 worker model/protocol mismatch");
  } catch (...) {
    close();
    throw;
  }
}
WarpLidar::~WarpLidar() { close(); }
void WarpLidar::close() {
  if (socket_ >= 0) {
    ::close(socket_);
    socket_ = -1;
  }
  if (pid_ > 0) {
    // A worker belongs to exactly one session; never leave a CUDA context behind.
    kill(pid_, SIGTERM);
    for (int attempt = 0; attempt < 100; ++attempt) {
      const auto result = waitpid(pid_, nullptr, WNOHANG);
      if (result == pid_ || (result < 0 && errno == ECHILD)) {
        pid_ = -1;
        return;
      }
      usleep(10000);
    }
    kill(pid_, SIGKILL);
    while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {
    }
    pid_ = -1;
  }
}
void WarpLidar::send(const void* buffer, size_t bytes) {
  const auto* p = static_cast<const char*>(buffer);
  while (bytes) {
    const auto n = ::send(socket_, p, bytes, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw std::runtime_error("MID360 Warp worker disconnected while sending poses");
    p += n;
    bytes -= n;
  }
}
void WarpLidar::receive(void* buffer, size_t bytes) {
  auto* p = static_cast<char*>(buffer);
  while (bytes) {
    pollfd descriptor{socket_, POLLIN, 0};
    int status = poll(&descriptor, 1, 120000);
    if (status < 0 && errno == EINTR) continue;
    if (status <= 0) throw std::runtime_error("MID360 Warp worker timed out");
    const auto n = recv(socket_, p, bytes, 0);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0)
      throw std::runtime_error("MID360 Warp worker stopped; check CUDA/Python errors above");
    p += n;
    bytes -= n;
  }
}
void WarpLidar::scan(const mjModel* model, const mjData* data, int site, size_t cursor,
                     unsigned rays, std::vector<std::array<double, 3>>& points,
                     std::vector<uint32_t>& slots) {
  uint64_t offset = cursor;
  send(&offset, sizeof(offset));
  send(&rays, sizeof(rays));
  send(data->geom_xpos, 3 * model->ngeom * sizeof(mjtNum));
  send(data->geom_xmat, 9 * model->ngeom * sizeof(mjtNum));
  send(data->site_xpos + 3 * site, 3 * sizeof(mjtNum));
  send(data->site_xmat + 9 * site, 9 * sizeof(mjtNum));
  uint32_t count;
  receive(&count, sizeof(count));
  if (count > rays) throw std::runtime_error("Invalid MID360 Warp return count");
  points.resize(count);
  receive(points.data(), count * sizeof(points[0]));
  slots.resize(count);
  receive(slots.data(), count * sizeof(slots[0]));
  for (size_t i = 0; i < slots.size(); ++i)
    if (slots[i] >= rays || (i && slots[i] <= slots[i - 1]))
      throw std::runtime_error("Invalid MID360 Warp acquisition slots");
  for (const auto& p : points)
    for (double v : p)
      if (!std::isfinite(v)) throw std::runtime_error("Nonfinite MID360 Warp point");
}
}  // namespace sentry
