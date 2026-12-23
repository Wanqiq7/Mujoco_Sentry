#pragma once
#include <mujoco/mujoco.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace sentry {
class WarpScanner {
 public:
  static constexpr unsigned kMaxInFlight = 16;
  virtual ~WarpScanner() = default;
  virtual void submit(const mjData* data, uint64_t epoch, size_t cursor, unsigned rays) = 0;
  virtual bool receive(bool blocking, uint64_t& epoch, uint32_t& rays,
                       std::vector<float>& ranges) = 0;
  virtual unsigned in_flight() const = 0;
};

extern "C" WarpScanner* mid360_gpu_create(const mjModel*, int site, const char* pattern,
                                          const char* resources);
}  // namespace sentry
