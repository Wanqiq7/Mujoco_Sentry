#include "runtime.hpp"

#include <time.h>

#include <iostream>
#include <stdexcept>
#include <vector>
struct Counter {
  int tag;
  std::vector<int>* events;
};
void* worker(void* raw) {
  auto& c = *static_cast<Counter*>(raw);
  int local = 0;
  for (;;) {
    c.events->push_back(c.tag + ++local);
    timespec duration{0, 1000000};
    clock_nanosleep(CLOCK_MONOTONIC, 0, &duration, nullptr);
  }
}
int main() try {
  sentry::Runtime runtime;
  std::vector<int> events;
  Counter a{10, &events}, b{20, &events};
  pthread_t handle{};
  pthread_create(&handle, nullptr, worker, &a);
  pthread_create(&handle, nullptr, worker, &b);
  for (uint64_t t = 1000; t <= 3000; t += 1000) runtime.tick(t);
  if (events != std::vector<int>{11, 21, 12, 22, 13, 23})
    throw std::runtime_error("task order/local state not retained");
  if (runtime.now() != 3000) throw std::runtime_error("simulation clock mismatch");
  std::cout << "persistent tasks advance in fixed order\n";
  return 0;
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
