// Observe Session's real device inputs, then forward them unchanged to the
// complete firmware. This is a test-only proxy, not an alternative controller.
#include <filesystem>
#include <iostream>
#include <stdexcept>

#include "process.hpp"

namespace {
unsigned channel(const sentry::full::Serial& frame, unsigned index) {
  unsigned value = 0;
  for (unsigned bit = 0; bit < 11; ++bit) {
    const unsigned offset = index * 11 + bit;
    value |= ((frame.bytes[1 + offset / 8] >> (offset % 8)) & 1U) << bit;
  }
  return value;
}
}  // namespace

int main(int argc, char** argv) try {
  if (argc != 2) throw std::runtime_error("Expected firmware socket descriptor");
  const int fd = std::stoi(argv[1]);
  sentry::full::Process firmware(
      std::filesystem::canonical("/proc/self/exe").parent_path() / "sentry-firmware");
  sentry::full::Input input;
  while (sentry::full::receive(fd, input)) {
    if (input.uart[2].size)
      throw std::runtime_error("Posture-only session generated a false vision target");
    const auto& receiver = input.uart[0];
    if (receiver.size) {
      if (receiver.size != 25 || receiver.bytes[0] != 0x0f || receiver.bytes[23] != 0)
        throw std::runtime_error("Invalid or offline default receiver frame");
      // SA up, SB middle, SC up, SD down: raised, FOLLOW, patrol/safe, AUTONAV.
      if (channel(receiver, 4) != 353 || channel(receiver, 5) != 1024 ||
          channel(receiver, 6) != 353 || channel(receiver, 7) != 1694)
        throw std::runtime_error("No-gamepad startup changed its formal receiver selection");
      for (unsigned i = 0; i < 4; ++i)
        if (channel(receiver, i) != 1024)
          throw std::runtime_error("No-gamepad startup generated stick motion");
    }
    sentry::full::send(fd, firmware.exchange(input));
  }
  firmware.finish();
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
