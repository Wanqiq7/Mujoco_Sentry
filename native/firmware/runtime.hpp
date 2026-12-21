#pragma once
#include <pthread.h>
#include <ucontext.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace sentry {
// A single owner schedules firmware tasks at simulation boundaries. Each task
// retains its stack, including subscribers and wakeup state, between ticks.
class Runtime {
 public:
  explicit Runtime(uint64_t initial_time_us = 1000);
  ~Runtime();
  Runtime(const Runtime&) = delete;
  Runtime& operator=(const Runtime&) = delete;
  void tick(uint64_t time_us);
  // Drain ready work, including tasks created by the application entry.
  void settle(uint64_t time_us);
  void set_time(uint64_t time_us);
  void stop();
  void capture_threads(bool value) { capturing_ = value; }
  bool capturing() const { return capturing_; }
  bool executing() const { return current_ != nullptr; }
  uint64_t now() const { return time_us_; }
  std::size_t task_count() const { return tasks_.size(); }
  static Runtime* active();
  int capture(pthread_t* handle, void* (*entry)(void*), void* argument);
  void sleep_until(uint64_t deadline_us);
  long futex(uint32_t* word, int operation, int expected, const timespec* timeout);

 private:
  struct Task;
  struct Stop {};
  static void enter(uintptr_t raw);
  void suspend();
  uint64_t time_us_ = 1000;
  ucontext_t scheduler_{};
  std::vector<std::unique_ptr<Task>> tasks_;
  Task* current_ = nullptr;
  bool stopping_ = false;
  bool capturing_ = true;
};
}  // namespace sentry
