#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <vector>

#include "DmImu.hpp"

namespace {
uint64_t now_us = 1000U;
using Protocol = Pldx::DmImu::Protocol;
using Pack = LibXR::CAN::ClassicPack;

void Near(float actual, float expected, float tolerance = 1.0e-4F) {
  if (std::abs(actual - expected) > tolerance) {
    std::fprintf(stderr, "actual %f expected %f\n", actual, expected);
    std::abort();
  }
}

class FakeCan final : public LibXR::CAN {
 public:
  LibXR::ErrorCode SetConfig(const Configuration&) override {
    ++config_calls;
    return LibXR::ErrorCode::OK;
  }
  uint32_t GetClockFreq() const override { return 100000000U; }
  LibXR::ErrorCode AddMessage(const ClassicPack& pack) override {
    if (fail_after == sent.size()) {
      return LibXR::ErrorCode::FULL;
    }
    sent.push_back(pack);
    return LibXR::ErrorCode::OK;
  }
  void Receive(const Pack& pack) { OnMessage(pack, true); }
  size_t fail_after = SIZE_MAX;
  uint32_t config_calls = 0U;
  std::vector<Pack> sent;
};

Pack VectorFrame(uint8_t type, uint16_t x, uint16_t y, uint16_t z) {
  return {.id = 0x11U,
          .type = LibXR::CAN::Type::STANDARD,
          .dlc = 8U,
          .data = {type, 42U, uint8_t(x), uint8_t(x >> 8U), uint8_t(y),
                   uint8_t(y >> 8U), uint8_t(z), uint8_t(z >> 8U)}};
}

DmImu::Param Param() {
  return {.rotation = {1.0F, 0.0F, 0.0F, 0.0F},
          .gyro_topic_name = "test_gyro",
          .accl_topic_name = "test_accl",
          .quaternion_topic_name = "test_quaternion",
          .euler_topic_name = "test_euler",
          .temperature_topic_name = "test_temperature",
          .can_id = 1U,
          .mst_id = 0x11U,
          .poll_period_ms = 10U,
          .online_timeout_ms = 100U,
          .attitude_source = DmImu::AttitudeSource::EULER};
}

void TestProtocol() {
  Pldx::DmImu::Data data;
  assert(Protocol::DecodeData(VectorFrame(1, 0, 32768, 65535), data));
  Near(data.vector[0], -235.2F);
  Near(data.vector[2], 235.2F);
  Near(data.temperature, 42.0F);
  assert(Protocol::DecodeData(VectorFrame(2, 0, 32768, 65535), data));
  Near(data.vector[0], -34.88F);
  Near(data.vector[2], 34.88F);
  assert(Protocol::DecodeData(VectorFrame(3, 0, 65535, 0), data));
  Near(data.vector[0], -0.5F * 3.14159265F);
  Near(data.vector[1], 3.14159265F);
  Near(data.vector[2], -3.14159265F);

  // Independent golden bytes: W=0x2001, X=0x2002, Y=0x2003, Z=0x2004.
  // Nonzero low bits detect incorrect bit 2 masking in the vendor's old sample.
  Pack quaternion{.id = 0x11U,
                  .type = LibXR::CAN::Type::STANDARD,
                  .dlc = 8U,
                  .data = {4, 0x80, 0x06, 0x00, 0x28, 0x00, 0xE0, 0x04}};
  // This deliberately near-zero quaternion must be rejected.
  assert(!Protocol::DecodeData(quaternion, data));
  // W=0x3FFF, X=0x2000, Y=0x2000, Z=0x2000: identity within quantization.
  quaternion.data[1] = 0xFF;
  quaternion.data[2] = 0xFE;
  quaternion.data[3] = 0x00;
  quaternion.data[4] = 0x08;
  quaternion.data[5] = 0x00;
  quaternion.data[6] = 0x20;
  quaternion.data[7] = 0x00;
  assert(Protocol::DecodeData(quaternion, data));
  Near(data.quaternion.w(), 1.0F);
  Near(data.quaternion.x(), 1.0F / 16383.0F);
  // W=0x3001, X=0x1002, Y=0x3003, Z=0x1004, including every boundary.
  quaternion = {.id = 0x11U,
                .type = LibXR::CAN::Type::STANDARD,
                .dlc = 8U,
                .data = {4, 0xC0, 0x05, 0x00, 0x2C, 0x00, 0xD0, 0x04}};
  assert(Protocol::DecodeData(quaternion, data));
  LibXR::Quaternion<float> expected(8195.0F, -8187.0F, 8199.0F, -8183.0F);
  expected.normalize();
  assert(data.quaternion.coeffs().isApprox(expected.coeffs(), 1.0e-5F));

  auto malformed = VectorFrame(1, 0, 0, 0);
  for (uint8_t length = 0; length <= 9; ++length) {
    malformed.dlc = length;
    assert(Protocol::DecodeData(malformed, data) == (length == 8));
  }
  malformed.dlc = 8;
  malformed.type = LibXR::CAN::Type::REMOTE_STANDARD;
  assert(!Protocol::DecodeData(malformed, data));
  malformed.type = LibXR::CAN::Type::EXTENDED;
  assert(!Protocol::DecodeData(malformed, data));
  malformed = VectorFrame(5, 0, 0, 0);
  assert(!Protocol::DecodeData(malformed, data));

  auto request = Protocol::Request(0x70U, 0x23U, true, 0x12345678U);
  const uint8_t golden[] = {0xCC, 0x23, 1, 0xDD, 0x78, 0x56, 0x34, 0x12};
  assert(request.id == 0x70U && request.dlc == 8U);
  assert(std::memcmp(request.data, golden, 8) == 0);
  request = Protocol::Request(1, 0x31, false, 0xFFFFFFFFU);
  for (size_t i = 4; i < 8; ++i) assert(request.data[i] == 0);
  Pldx::DmImu::Response response;
  request.data[2] = 0xDD;
  request.data[3] = 2;
  request.data[4] = 0x78;
  assert(Protocol::DecodeResponse(request, response));
  assert(response.command == 0x31 && response.ack == 2 &&
         response.value == 0x78);
  assert(!Protocol::DecodeData(request, data));
  request.data[3] = 4;
  assert(!Protocol::DecodeResponse(request, response));
}

void TestModule() {
  FakeCan bus;
  auto param = Param();
  const float h = std::sqrt(0.5F);
  param.rotation = LibXR::Quaternion<float>(h, 0, 0, h);
  DmImu imu(bus, param);
  struct Observation {
    size_t count = 0;
    uint64_t timestamp = 0;
    Eigen::Matrix<float, 3, 1> value{};
  } observation;
  auto callback = LibXR::Topic::Callback::Create(
      [](bool in_isr, Observation* observed,
         const LibXR::Topic::MessageView<Eigen::Matrix<float, 3, 1>>& message) {
        assert(!in_isr);
        ++observed->count;
        observed->timestamp = static_cast<uint64_t>(message.timestamp);
        observed->value = *message.data;
      },
      &observation);
  LibXR::Topic(LibXR::Topic::Find("test_gyro")).RegisterCallback(callback);
  assert(bus.config_calls == 0);  // Shared CAN timing belongs to the BSP.
  assert(!imu.IsOnline());
  imu.OnMonitor();
  assert(bus.sent.size() == 3);
  assert(bus.sent[0].data[1] == 1 && bus.sent[1].data[1] == 2 &&
         bus.sent[2].data[1] == 3);
  imu.OnMonitor();
  assert(bus.sent.size() == 3);

  const uint64_t received_time = LibXR::Timebase::GetMicroseconds();
  bus.Receive(VectorFrame(1, 65535, 32768, 32768));
  bus.Receive(VectorFrame(2, 65535, 32768, 32768));
  bus.Receive(VectorFrame(3, 32768, 32768, 32768));
  assert(!imu.IsOnline());  // ISR must only enqueue.
  assert(observation.count == 0);
  now_us += 1000;
  imu.Update();
  assert(imu.IsOnline());
  assert(observation.count == 1 && observation.timestamp == received_time);
  Near(observation.value[1], 34.88F);
  Near(imu.GetOutput().accl[1], 235.2F / Protocol::GRAVITY);
  Near(imu.GetOutput().gyro[1], 34.88F);
  Near(imu.GetOutput().temperature, 42.0F);
  Near(imu.GetOutput().euler.Yaw(), -1.5707963F, 2.0e-4F);
  Near(imu.GetOutput().quaternion.norm(), 1.0F);

  now_us = 101000;
  assert(imu.IsOnline());
  ++now_us;
  assert(!imu.IsOnline());
  // Fresh gyro/accel cannot conceal a missing attitude stream.
  bus.Receive(VectorFrame(1, 0, 0, 0));
  bus.Receive(VectorFrame(2, 0, 0, 0));
  imu.Update();
  assert(!imu.IsOnline());
  bus.Receive(VectorFrame(3, 32768, 32768, 32768));
  imu.Update();
  assert(imu.IsOnline());

  auto bad = VectorFrame(1, 0, 0, 0);
  bad.id = 0x12;
  bus.Receive(bad);
  bad.id = 0x11;
  bad.dlc = 7;
  bus.Receive(bad);
  const float temperature = imu.GetOutput().temperature;
  imu.Update();
  Near(imu.GetOutput().temperature, temperature);

  auto ack = Protocol::Request(0x11, 0x23);
  ack.data[2] = 0xDD;
  ack.data[3] = 0;
  ack.data[4] = 0x01;
  ack.data[5] = 0x32;
  bus.Receive(ack);
  now_us += 100001U;
  imu.Update();
  assert(imu.GetResponseCount() == 1U);
  assert(imu.GetLastResponse().value == 0x3201U);
  assert(!imu.IsOnline());
  // Stale queued data retains its original receive time.
  bus.Receive(VectorFrame(1, 0, 0, 0));
  bus.Receive(VectorFrame(2, 0, 0, 0));
  bus.Receive(VectorFrame(3, 0, 0, 0));
  now_us += 100001U;
  imu.Update();
  assert(!imu.IsOnline());
  for (size_t i = 0; i < 20; ++i) bus.Receive(VectorFrame(2, 0, 0, 0));
  assert(imu.GetDroppedFrames() == 4);
  imu.Update();

  // Retry from the rejected command when the CAN driver is full.
  now_us += 10000U;
  const size_t before = bus.sent.size();
  bus.fail_after = before + 1;
  imu.Update();
  assert(bus.sent.size() == before + 1);
  const auto failures = imu.GetTxFailures();
  assert(failures > 0);
  bus.fail_after = SIZE_MAX;
  imu.Update();
  assert(bus.sent.size() == before + 3);
  assert(bus.sent[before].data[1] == 1 && bus.sent[before + 1].data[1] == 2 &&
         bus.sent[before + 2].data[1] == 3);
}

void TestPassiveQuaternion() {
  FakeCan bus;
  auto param = Param();
  param.gyro_topic_name = "passive_gyro";
  param.accl_topic_name = "passive_accl";
  param.quaternion_topic_name = "passive_quaternion";
  param.euler_topic_name = "passive_euler";
  param.temperature_topic_name = "passive_temperature";
  param.poll_period_ms = 0;
  param.attitude_source = DmImu::AttitudeSource::QUATERNION;
  DmImu imu(bus, param);
  bus.Receive(VectorFrame(1, 32768, 32768, 32768));
  bus.Receive(VectorFrame(2, 32768, 32768, 32768));
  bus.Receive(VectorFrame(3, 32768, 32768, 32768));
  imu.Update();
  assert(!imu.IsOnline());
  const Pack quaternion{.id = 0x11,
                        .type = LibXR::CAN::Type::STANDARD,
                        .dlc = 8,
                        .data = {4, 0xFF, 0xFE, 0, 8, 0, 0x20, 0}};
  bus.Receive(quaternion);
  imu.Update();
  assert(imu.IsOnline() && bus.sent.empty());
  Near(imu.GetOutput().quaternion.w(), 1.0F);
}

void TestActive1000Hz() {
  FakeCan bus;
  auto param = Param();
  param.gyro_topic_name = "active_1khz_gyro";
  param.accl_topic_name = "active_1khz_accl";
  param.quaternion_topic_name = "active_1khz_quaternion";
  param.euler_topic_name = "active_1khz_euler";
  param.temperature_topic_name = "active_1khz_temperature";
  param.can_id = 0x70U;
  param.mst_id = 0x71U;
  param.poll_period_ms = 0;
  DmImu imu(bus, param);
  struct Observation {
    size_t count = 0;
    uint64_t timestamp = 0;
  } gyro, attitude;
  auto gyro_callback = LibXR::Topic::Callback::Create(
      [](bool in_isr, Observation* observed,
         const LibXR::Topic::MessageView<Eigen::Matrix<float, 3, 1>>& message) {
        assert(!in_isr);
        ++observed->count;
        observed->timestamp = static_cast<uint64_t>(message.timestamp);
      },
      &gyro);
  auto attitude_callback = LibXR::Topic::Callback::Create(
      [](bool in_isr, Observation* observed,
         const LibXR::Topic::MessageView<LibXR::EulerAngle<float>>& message) {
        assert(!in_isr);
        ++observed->count;
        observed->timestamp = static_cast<uint64_t>(message.timestamp);
      },
      &attitude);
  LibXR::Topic(LibXR::Topic::Find(param.gyro_topic_name))
      .RegisterCallback(gyro_callback);
  LibXR::Topic(LibXR::Topic::Find(param.euler_topic_name))
      .RegisterCallback(attitude_callback);
  imu.OnMonitor();
  assert(bus.sent.empty());
  // Four streams at 1 kHz, including the unused quaternion stream. Drain every
  // third sample to exercise a 3 ms monitor delay without changing timestamps.
  for (size_t sample = 1; sample <= 1000U; ++sample) {
    now_us += 1000U;
    const uint64_t received_time = LibXR::Timebase::GetMicroseconds();
    for (uint8_t type = 1; type <= 3U; ++type) {
      auto frame = VectorFrame(type, 32768, 32768, 32768);
      frame.id = param.mst_id;
      bus.Receive(frame);
    }
    const Pack quaternion{.id = param.mst_id,
                          .type = LibXR::CAN::Type::STANDARD,
                          .dlc = 8,
                          .data = {4, 0xFF, 0xFE, 0, 8, 0, 0x20, 0}};
    bus.Receive(quaternion);
    if (sample % 3U == 0U || sample == 1000U) {
      imu.OnMonitor();
      assert(imu.IsOnline());
      assert(gyro.count == sample && attitude.count == sample);
      assert(gyro.timestamp == received_time &&
             attitude.timestamp == received_time);
    }
  }
  assert(bus.sent.empty() && imu.GetDroppedFrames() == 0U);
  assert(imu.GetTxFailures() == 0U);
  // Silence must still expire each stream in receive-only mode.
  now_us += 100001U;
  imu.OnMonitor();
  assert(!imu.IsOnline() && bus.sent.empty());
}
}  // namespace

extern "C" int __wrap_clock_gettime(clockid_t, timespec* time) {
  time->tv_sec = static_cast<time_t>(now_us / 1000000U);
  time->tv_nsec = static_cast<long>((now_us % 1000000U) * 1000U);
  return 0;
}

int main() {
  TestProtocol();
  TestModule();
  TestPassiveQuaternion();
  TestActive1000Hz();
  std::puts("PASS: DM-IMU-L1 CAN protocol, rotation, polling and freshness");
}
