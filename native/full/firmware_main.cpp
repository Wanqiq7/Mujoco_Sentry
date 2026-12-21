#include <time.h>
#include <unistd.h>

#include <cstdlib>
#include <iostream>
#include <limits>

#include "board.hpp"
#include "runtime.hpp"

extern "C" int __real_clock_gettime(clockid_t, timespec*);
extern "C" int __wrap_clock_gettime(clockid_t clock, timespec* t) {
  if (auto* runtime = sentry::Runtime::active(); runtime && clock == CLOCK_MONOTONIC) {
    t->tv_sec = runtime->now() / 1000000;
    t->tv_nsec = (runtime->now() % 1000000) * 1000;
    return 0;
  }
  return __real_clock_gettime(clock, t);
}
int main(int argc, char** argv) try {
  if (argc != 2) throw std::runtime_error("Usage: sentry-firmware SOCKET_FD");
  const int fd = std::stoi(argv[1]);
  sentry::Runtime runtime(0);
  sentry::full::Board board;
  pthread_t root;
  runtime.capture(
      &root, [](void* arg) -> void* { static_cast<sentry::full::Board*>(arg)->run(); }, &board);
  uint64_t next = 0;
  sentry::full::Input input;
  while (sentry::full::receive(fd, input)) {
    if (input.header.step != next || input.header.time_us != next * 1000)
      throw std::runtime_error("Out-of-order lockstep input");
    runtime.set_time(input.header.time_us);
    board.feed(input);
    runtime.settle(input.header.time_us);
    board.collect();
    board.output.task_count = runtime.task_count();
    sentry::full::send(fd, board.output);
    ++next;
  }
  // A new process reconstructs static application state on Reset.
  _exit(0);
} catch (const std::exception& e) {
  std::cerr << "firmware: " << e.what() << '\n';
  _exit(1);
}
