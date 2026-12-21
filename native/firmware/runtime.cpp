#include "runtime.hpp"

#include <linux/futex.h>
#include <sys/syscall.h>

#include <cerrno>
#include <cstdarg>
#include <exception>
#include <stdexcept>

namespace sentry {
namespace {
thread_local Runtime* owner = nullptr;
}
struct Runtime::Task {
  Runtime* runtime{};
  void* (*entry)(void*){};
  void* argument{};
  ucontext_t context{};
  std::vector<char> stack = std::vector<char>(1024 * 1024);
  uint64_t wake_at = 0;
  uint32_t* wait_word = nullptr;
  int wait_expected = 0;
  bool finished = false;
  std::exception_ptr failure;
};
Runtime::Runtime(uint64_t initial_time_us) {
  if (owner) throw std::logic_error("Only one firmware runtime may own this thread");
  time_us_ = initial_time_us;
  owner = this;
}
Runtime::~Runtime() {
  stop();
  owner = nullptr;
}
void Runtime::stop() {
  if (stopping_) return;
  stopping_ = true;
  for (auto& task : tasks_)
    if (!task->finished) {
      current_ = task.get();
      swapcontext(&scheduler_, &task->context);
    }
  current_ = nullptr;
}
Runtime* Runtime::active() { return owner; }
int Runtime::capture(pthread_t* handle, void* (*entry)(void*), void* argument) {
  auto task = std::make_unique<Task>();
  task->runtime = this;
  task->entry = entry;
  task->argument = argument;
  if (getcontext(&task->context) != 0) throw std::runtime_error("getcontext failed");
  task->context.uc_stack.ss_sp = task->stack.data();
  task->context.uc_stack.ss_size = task->stack.size();
  task->context.uc_link = &scheduler_;
  makecontext(&task->context, reinterpret_cast<void (*)()>(enter), 1,
              reinterpret_cast<uintptr_t>(task.get()));
  tasks_.push_back(std::move(task));
  *handle = pthread_self();
  return 0;
}
void Runtime::enter(uintptr_t raw) {
  auto& task = *reinterpret_cast<Task*>(raw);
  try {
    if (task.runtime->stopping_) throw Stop{};
    task.entry(task.argument);
  } catch (const Stop&) {
  } catch (...) {
    task.failure = std::current_exception();
  }
  task.finished = true;
}
void Runtime::tick(uint64_t time_us) {
  set_time(time_us);
  for (auto& task : tasks_) {
    if (task->finished) {
      if (task->failure) std::rethrow_exception(task->failure);
      continue;
    }
    if (task->wait_word && *task->wait_word != static_cast<uint32_t>(task->wait_expected))
      task->wake_at = time_us_;
    if (task->wake_at > time_us_) continue;
    current_ = task.get();
    swapcontext(&scheduler_, &task->context);
    current_ = nullptr;
    if (task->failure) std::rethrow_exception(task->failure);
  }
}
void Runtime::settle(uint64_t time_us) {
  set_time(time_us);
  for (std::size_t budget = 0; budget < 100000; ++budget) {
    bool progressed = false;
    for (std::size_t i = 0; i < tasks_.size(); ++i) {
      auto* task = tasks_[i].get();
      if (task->failure) std::rethrow_exception(task->failure);
      if (task->finished) continue;
      if (task->wait_word && *task->wait_word == static_cast<uint32_t>(task->wait_expected) &&
          task->wake_at > time_us_)
        continue;
      if (!task->wait_word && task->wake_at > time_us_) continue;
      progressed = true;
      current_ = task;
      swapcontext(&scheduler_, &task->context);
      current_ = nullptr;
      if (task->failure) std::rethrow_exception(task->failure);
    }
    if (!progressed) return;
  }
  throw std::runtime_error("Firmware failed to quiesce at a simulation boundary");
}
void Runtime::set_time(uint64_t time_us) {
  if (time_us < time_us_)
    throw std::invalid_argument("Simulation time cannot go backwards; reset the session instead");
  time_us_ = time_us;
}
void Runtime::suspend() {
  if (!current_) throw std::logic_error("Firmware wait outside a scheduled task");
  swapcontext(&current_->context, &scheduler_);
  if (stopping_) throw Stop{};
}
void Runtime::sleep_until(uint64_t deadline_us) {
  if (stopping_) throw Stop{};
  if (deadline_us <= time_us_) return;
  current_->wake_at = deadline_us;
  current_->wait_word = nullptr;
  suspend();
}
long Runtime::futex(uint32_t* word, int operation, int expected, const timespec* timeout) {
  if ((operation & FUTEX_CMD_MASK) == FUTEX_WAKE) return 0;
  if ((operation & FUTEX_CMD_MASK) != FUTEX_WAIT)
    throw std::runtime_error("Unsupported firmware futex operation");
  if (*word != static_cast<uint32_t>(expected)) {
    errno = EAGAIN;
    return -1;
  }
  if (!current_) throw std::logic_error("Blocking firmware wait on simulation owner");
  current_->wait_word = word;
  current_->wait_expected = expected;
  current_->wake_at =
      timeout ? time_us_ + uint64_t(timeout->tv_sec) * 1000000 + uint64_t(timeout->tv_nsec) / 1000
              : UINT64_MAX;
  suspend();
  current_->wait_word = nullptr;
  if (timeout && *word == static_cast<uint32_t>(expected)) {
    errno = ETIMEDOUT;
    return -1;
  }
  return 0;
}
}  // namespace sentry
extern "C" int __real_pthread_create(pthread_t*, const pthread_attr_t*, void* (*)(void*), void*);
extern "C" int __real_clock_nanosleep(clockid_t, int, const timespec*, timespec*);
extern "C" long __real_syscall(long, ...);
extern "C" int __wrap_pthread_create(pthread_t* handle, const pthread_attr_t* attributes,
                                     void* (*entry)(void*), void* argument) {
  if (auto* runtime = sentry::Runtime::active(); runtime && runtime->capturing())
    return runtime->capture(handle, entry, argument);
  return __real_pthread_create(handle, attributes, entry, argument);
}
extern "C" int __wrap_clock_nanosleep(clockid_t clock, int flags, const timespec* duration,
                                      timespec* remaining) {
  if (auto* runtime = sentry::Runtime::active(); runtime && runtime->executing()) {
    const uint64_t us = uint64_t(duration->tv_sec) * 1000000 + uint64_t(duration->tv_nsec) / 1000;
    runtime->sleep_until((flags & TIMER_ABSTIME) ? us : runtime->now() + us);
    return 0;
  }
  return __real_clock_nanosleep(clock, flags, duration, remaining);
}
extern "C" long __wrap_syscall(long number, ...) {
  if (number != SYS_futex) throw std::runtime_error("Unexpected syscall in firmware runtime");
  va_list args;
  va_start(args, number);
  auto* word = va_arg(args, uint32_t*);
  int op = va_arg(args, int);
  int expected = va_arg(args, int);
  auto* timeout = va_arg(args, const timespec*);
  va_end(args);
  if (auto* runtime = sentry::Runtime::active(); runtime && runtime->executing())
    return runtime->futex(word, op, expected, timeout);
  return __real_syscall(number, word, op, expected, timeout, nullptr, 0);
}
