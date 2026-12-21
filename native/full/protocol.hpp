#pragma once
#include <sys/socket.h>

#include <cerrno>
#include <cstdint>
#include <stdexcept>
#include <type_traits>

namespace sentry::full {
// Private local-process protocol. Both peers are shipped in the same build.
inline constexpr uint32_t kMagic = 0x53494c31;
inline constexpr uint32_t kVersion = 1;
struct CanFrame {
  uint32_t id{};
  uint8_t bus{}, type{}, length{};
  uint8_t bytes[8]{};
};
struct Serial {
  uint32_t size{};
  uint8_t bytes[1024]{};
};
struct Header {
  uint32_t magic{kMagic}, version{kVersion};
  uint64_t step{}, time_us{};
};
struct Input {
  Header header;
  double bmi_gyro_rad_s[3]{}, bmi_accel_m_s2[3]{};
  uint32_t can_count{};
  CanFrame can[128]{};
  Serial uart[4];  // receiver, referee, vision, navigation
};
struct Output {
  Header header;
  uint32_t task_count{}, can_count{};
  CanFrame can[128]{};
  Serial uart[4];
};
template <class T>
bool receive(int fd, T& value) {
  static_assert(std::is_trivially_copyable_v<T>);
  ssize_t n;
  do {
    n = recv(fd, &value, sizeof(value), MSG_TRUNC);
  } while (n < 0 && errno == EINTR);
  if (n == 0) return false;
  if (n != sizeof(value)) throw std::runtime_error("Disconnected or malformed firmware packet");
  if (value.header.magic != kMagic || value.header.version != kVersion)
    throw std::runtime_error("Firmware protocol version mismatch");
  return true;
}
template <class T>
void send(int fd, const T& value) {
  ssize_t n;
  do {
    n = ::send(fd, &value, sizeof(value), MSG_NOSIGNAL);
  } while (n < 0 && errno == EINTR);
  if (n != sizeof(value)) throw std::runtime_error("Firmware packet send failed");
}
}  // namespace sentry::full
