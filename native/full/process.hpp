#pragma once
#include <fcntl.h>
#include <spawn.h>
#include <sys/poll.h>
#include <sys/wait.h>
#include <unistd.h>

#include <filesystem>
#include <string>
#include <vector>

#include "protocol.hpp"
extern char** environ;
namespace sentry::full {
namespace fs = std::filesystem;
class Process {
 public:
  explicit Process(const fs::path& exe) {
    int pair[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, pair))
      throw std::runtime_error("Cannot create firmware socket");
    posix_spawn_file_actions_t actions;
    posix_spawn_file_actions_init(&actions);
    // Choose a child descriptor which is distinct from both socketpair ends.
    int target = 100;
    while (target == pair[0] || target == pair[1]) ++target;
    posix_spawn_file_actions_adddup2(&actions, pair[1], target);
    posix_spawn_file_actions_addclose(&actions, pair[0]);
    posix_spawn_file_actions_addclose(&actions, pair[1]);
    posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
    std::string program = exe.string(), descriptor = std::to_string(target);
    char* argv[] = {program.data(), descriptor.data(), nullptr};
    std::vector<std::string> environment;
    const auto libraries = fs::canonical("/proc/self/exe").parent_path().parent_path() / "lib";
    std::string loader = "LD_LIBRARY_PATH=" + libraries.string();
    for (char** entry = environ; *entry; ++entry) {
      const std::string value(*entry);
      if (fs::is_directory(libraries) && value.starts_with("LD_LIBRARY_PATH="))
        loader += ":" + value.substr(16);
      else
        environment.push_back(value);
    }
    if (fs::is_directory(libraries)) environment.push_back(loader);
    std::vector<char*> envp;
    for (auto& value : environment) envp.push_back(value.data());
    envp.push_back(nullptr);
    const int error = posix_spawn(&pid_, program.c_str(), &actions, nullptr, argv, envp.data());
    posix_spawn_file_actions_destroy(&actions);
    close(pair[1]);
    if (error) {
      close(pair[0]);
      throw std::runtime_error("Cannot spawn " + program);
    }
    fd_ = pair[0];
  }
  ~Process() {
    if (fd_ >= 0) close(fd_);
    if (pid_ > 0) {
      kill(pid_, SIGTERM);
      while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {
      }
    }
  }
  sentry::full::Output exchange(const sentry::full::Input& input) {
    // Fail stalled simulation, without charging this wall-clock limit to firmware time.
    pollfd p{fd_, POLLOUT, 0};
    if (poll(&p, 1, 10000) <= 0) throw std::runtime_error("Firmware send timeout");
    sentry::full::send(fd_, input);
    p.events = POLLIN;
    p.revents = 0;
    if (poll(&p, 1, 10000) <= 0) throw std::runtime_error("Firmware step timeout");
    sentry::full::Output result;
    if (!sentry::full::receive(fd_, result)) throw std::runtime_error("Firmware process exited");
    if (result.header.step != input.header.step || result.header.time_us != input.header.time_us)
      throw std::runtime_error("Wrong firmware step acknowledgement");
    return result;
  }
  void finish() {
    close(fd_);
    fd_ = -1;
    int status = 0;
    if (waitpid(pid_, &status, 0) != pid_) throw std::runtime_error("Firmware reap failed");
    pid_ = -1;
    if (!WIFEXITED(status) || WEXITSTATUS(status)) throw std::runtime_error("Firmware failed");
  }

 private:
  int fd_ = -1;
  pid_t pid_ = -1;
};
}  // namespace sentry::full
