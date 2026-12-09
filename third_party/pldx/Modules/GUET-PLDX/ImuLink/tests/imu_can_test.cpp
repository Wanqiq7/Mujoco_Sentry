#include <cassert>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <limits>

#include "ImuLink.hpp"
#include "linux_timebase.hpp"

namespace {
uint64_t now_us = 0U;
using Pack = LibXR::CAN::ClassicPack;
using namespace Pldx::AtomImu;
void Near(float a, float b, float tolerance = 1e-4F) {
  if (!std::isfinite(a) || std::abs(a - b) > tolerance) {
    std::fprintf(stderr, "%f != %f\n", a, b);
    std::abort();
  }
}
class Bus : public LibXR::CAN {
 public:
  LibXR::ErrorCode SetConfig(const Configuration&) override {
    ++configs;
    return LibXR::ErrorCode::OK;
  }
  uint32_t GetClockFreq() const override { return 100000000U; }
  LibXR::ErrorCode AddMessage(const Pack&) override {
    ++transmits;
    return LibXR::ErrorCode::OK;
  }
  void Receive(Pack pack) { OnMessage(pack, true); }
  unsigned configs = 0, transmits = 0;
};
Pack Vector(uint32_t id = 0x31) {
  // Independently packed x=0, y=0x1fffff, z=0 and reserved MSB=1.
  return {.id = id,
          .type = LibXR::CAN::Type::STANDARD,
          .dlc = 8,
          .data = {0x00, 0x00, 0xe0, 0xff, 0xff, 0x03, 0x00, 0x80}};
}
Pack Identity() {
  return {.id = 0x34,
          .type = LibXR::CAN::Type::STANDARD,
          .dlc = 8,
          .data = {0xff, 0x7f, 0, 0, 0, 0, 0, 0}};
}
void Protocol() {
  CanData d;
  assert(CanProtocol::Decode(Vector(), 0x30, d));
  Near(d.vector[0], -2000.0F * std::numbers::pi_v<float> / 180.0F);
  Near(d.vector[1], 2000.0F * std::numbers::pi_v<float> / 180.0F);
  Near(d.vector[2], d.vector[0]);
  assert(CanProtocol::Decode(Vector(0x30), 0x30, d));
  Near(d.vector[0], -24);
  Near(d.vector[1], 24);
  assert(CanProtocol::Decode(Vector(0x33), 0x30, d));
  Near(d.vector[0], -std::numbers::pi_v<float>);
  Near(d.vector[1], std::numbers::pi_v<float>);
  auto q = Identity();
  q.data[0] = q.data[6] = 0x82;
  q.data[1] = q.data[7] = 0x5a;
  assert(CanProtocol::Decode(q, 0x30, d));
  Near(d.quaternion.w(), std::sqrt(0.5F));
  Near(d.quaternion.z(), std::sqrt(0.5F));
  q.data[6] = 0x7e;
  q.data[7] = 0xa5;  // negative Z, little-endian signed 16 bits
  assert(CanProtocol::Decode(q, 0x30, d));
  Near(d.quaternion.z(), -std::sqrt(0.5F));
  q = {.id = 0x34, .type = LibXR::CAN::Type::STANDARD, .dlc = 8, .data = {}};
  assert(!CanProtocol::Decode(q, 0x30, d));
  for (uint8_t n = 0; n < 10; ++n) {
    auto f = Vector();
    f.dlc = n;
    assert(CanProtocol::Decode(f, 0x30, d) == (n == 8));
  }
  auto f = Vector();
  f.type = LibXR::CAN::Type::EXTENDED;
  assert(!CanProtocol::Decode(f, 0x30, d));
  f = Vector(0x32);
  assert(!CanProtocol::Decode(f, 0x30, d));
  f = Vector(0x35);
  assert(!CanProtocol::Decode(f, 0x30, d));
}
void Driver() {
  Bus bus;
  ImuLink link(bus, {.rotation = {std::sqrt(0.5F), 0, 0, std::sqrt(0.5F)},
                     .gyro_topic_name = "gyro",
                     .accl_topic_name = "accl",
                     .quaternion_topic_name = "quat",
                     .euler_topic_name = "euler",
                     .can_id = 0x30,
                     .online_timeout_ms = 100});
  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro("gyro");
  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler("euler");
  gyro.StartWaiting();
  euler.StartWaiting();
  assert(!link.IsOnline());
  bus.Receive(Vector());
  now_us = 2000;
  link.OnMonitor();
  assert(gyro.Available());
  assert(uint64_t(gyro.GetTimestamp()) == 1000);
  auto v = gyro.GetData();
  Near(v.x(), -2000.0F * std::numbers::pi_v<float> / 180.0F);
  Near(v.y(), v.x());
  gyro.StartWaiting();
  assert(!link.IsOnline());
  assert(!euler.Available());
  bus.Receive(Identity());
  now_us = 3000;
  link.OnMonitor();
  assert(link.IsOnline());
  assert(euler.Available());
  assert(uint64_t(euler.GetTimestamp()) == 2000);
  Near(euler.GetData().Yaw(), -std::numbers::pi_v<float> / 2.0F);
  euler.StartWaiting();
  // Rx(90 deg) * Rz(-90 deg): reversing the mounting multiplication would
  // flip Y. Attitude-only traffic must preserve the last gyro measurement.
  auto tilted = Identity();
  tilted.data[0] = tilted.data[2] = 0x82;
  tilted.data[1] = tilted.data[3] = 0x5a;
  bus.Receive(tilted);
  now_us = 4000;
  link.OnMonitor();
  const auto& output = link.GetOutput();
  Near(output.quaternion.w(), 0.5F);
  Near(output.quaternion.x(), 0.5F);
  Near(output.quaternion.y(), 0.5F);
  Near(output.quaternion.z(), -0.5F);
  Near(output.gyro.x(), v.x());
  Near(output.gyro.y(), v.y());
  Near(output.gyro.z(), v.z());
  assert(euler.Available() && uint64_t(euler.GetTimestamp()) == 3000);
  Near(euler.GetData().Pitch(), std::numbers::pi_v<float> / 2.0F, 1e-3F);
  euler.StartWaiting();
  for (int i = 0; i < 10; ++i) link.OnMonitor();
  assert(!gyro.Available() && !euler.Available());
  now_us = 101000;
  assert(link.IsOnline());
  now_us = 101001;
  link.OnMonitor();
  assert(!link.IsOnline());
  // Quaternion traffic cannot renew an expired gyro. Invalid quaternions cannot
  // renew attitude.
  bus.Receive(Identity());
  link.OnMonitor();
  assert(!link.IsOnline());
  bus.Receive(Vector());
  link.OnMonitor();
  assert(link.IsOnline());
  now_us += 100001;
  auto invalid = Identity();
  invalid.data[0] = invalid.data[1] = 0;
  bus.Receive(invalid);
  bus.Receive(Vector());
  link.OnMonitor();
  assert(!link.IsOnline());
  for (int i = 0; i < 40; ++i) bus.Receive(Vector());
  assert(link.GetDroppedFrames() > 0);
  link.OnMonitor();
  assert(bus.transmits == 0 &&
         bus.configs == 0);  // Board owns bus setup; this driver only receives.
}
}  // namespace
extern "C" int __wrap_clock_gettime(clockid_t, timespec* ts) {
  ts->tv_sec = now_us / 1000000;
  ts->tv_nsec = (now_us % 1000000) * 1000;
  return 0;
}
int main() {
  LibXR::LinuxTimebase timebase;
  now_us = 1000;
  Protocol();
  Driver();
  std::puts(
      "PASS ATOM classic CAN decoding, rotation, timestamps and freshness");
}
