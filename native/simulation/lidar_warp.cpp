#include "lidar_warp.hpp"

#include <poll.h>
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <stdexcept>
extern char** environ;

namespace sentry {
namespace {
constexpr uint32_t kProtocolMagic = 0x4D494435;  // "MID5"
constexpr unsigned kMaxRays = 24000;
constexpr size_t kRequestHeaderBytes = sizeof(uint64_t) + sizeof(uint64_t) + sizeof(uint32_t);
constexpr size_t kReplyHeaderBytes = sizeof(uint64_t) + sizeof(uint32_t);
}  // namespace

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
  const int buffer_bytes = 1 << 20;
  for (int fd : sockets) {
    (void)setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &buffer_bytes, sizeof(buffer_bytes));
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buffer_bytes, sizeof(buffer_bytes));
  }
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
    uint32_t ready[3];
    receive_all(ready, sizeof(ready));
    if (ready[0] != kProtocolMagic || ready[1] != static_cast<uint32_t>(model->ngeom) ||
        ready[2] > static_cast<uint32_t>(model->ngeom))
      throw std::runtime_error("MID360 worker model/protocol mismatch");
    active_geoms_.resize(ready[2]);
    if (!active_geoms_.empty())
      receive_all(active_geoms_.data(), active_geoms_.size() * sizeof(int32_t));
    for (int32_t gid : active_geoms_)
      if (gid < 0 || gid >= model->ngeom)
        throw std::runtime_error("MID360 worker returned invalid active geom id");
    send_buffer_.resize(kRequestHeaderBytes + (active_geoms_.size() + 1) * 12 * sizeof(float));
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
  in_flight_ = 0;
  if (pid_ > 0) {
    // Closing the socket signals EOF so the worker can release CUDA cleanly first.
    for (int attempt = 0; attempt < 20; ++attempt) {
      const auto result = waitpid(pid_, nullptr, WNOHANG);
      if (result == pid_ || (result < 0 && errno == ECHILD)) {
        pid_ = -1;
        return;
      }
      usleep(5000);
    }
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

void WarpLidar::send_all(const void* buffer, size_t bytes) {
  const auto* p = static_cast<const char*>(buffer);
  while (bytes) {
    const auto n = ::send(socket_, p, bytes, MSG_NOSIGNAL);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw std::runtime_error("MID360 Warp worker disconnected while sending poses");
    p += n;
    bytes -= n;
  }
}

void WarpLidar::receive_all(void* buffer, size_t bytes) {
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

void WarpLidar::submit(const mjModel* model, const mjData* data, int site, uint64_t epoch,
                       size_t cursor, unsigned rays) {
  (void)model;
  if (rays == 0 || rays > kMaxRays) throw std::invalid_argument("Invalid MID360 ray count");
  const uint64_t offset = cursor;
  const uint32_t count = rays;
  char* out = send_buffer_.data();
  std::memcpy(out, &epoch, sizeof(epoch));
  out += sizeof(epoch);
  std::memcpy(out, &offset, sizeof(offset));
  out += sizeof(offset);
  std::memcpy(out, &count, sizeof(count));
  out += sizeof(count);

  auto* poses = reinterpret_cast<float*>(out);
  for (int32_t gid : active_geoms_) {
    const mjtNum* pos = data->geom_xpos + 3 * gid;
    const mjtNum* mat = data->geom_xmat + 9 * gid;
    for (int i = 0; i < 3; ++i) *poses++ = static_cast<float>(pos[i]);
    for (int i = 0; i < 9; ++i) *poses++ = static_cast<float>(mat[i]);
  }
  const mjtNum* site_pos = data->site_xpos + 3 * site;
  const mjtNum* site_mat = data->site_xmat + 9 * site;
  for (int i = 0; i < 3; ++i) *poses++ = static_cast<float>(site_pos[i]);
  for (int i = 0; i < 9; ++i) *poses++ = static_cast<float>(site_mat[i]);

  send_all(send_buffer_.data(), send_buffer_.size());
  ++in_flight_;
}

bool WarpLidar::try_receive(uint64_t& epoch, uint32_t& rays, std::vector<float>& ranges) {
  if (in_flight_ == 0) return false;
  pollfd descriptor{socket_, POLLIN, 0};
  int status;
  do {
    status = poll(&descriptor, 1, 0);
  } while (status < 0 && errno == EINTR);
  if (status <= 0) return false;
  receive_one(epoch, rays, ranges);
  return true;
}

void WarpLidar::receive_one(uint64_t& epoch, uint32_t& rays, std::vector<float>& ranges) {
  if (in_flight_ == 0) throw std::logic_error("MID360 Warp receive with no in-flight request");
  char header[kReplyHeaderBytes];
  receive_all(header, sizeof(header));
  std::memcpy(&epoch, header, sizeof(epoch));
  std::memcpy(&rays, header + sizeof(epoch), sizeof(rays));
  if (rays == 0 || rays > kMaxRays) throw std::runtime_error("Invalid MID360 Warp return count");
  ranges.resize(rays);
  receive_all(ranges.data(), static_cast<size_t>(rays) * sizeof(float));
  --in_flight_;
}
}  // namespace sentry
