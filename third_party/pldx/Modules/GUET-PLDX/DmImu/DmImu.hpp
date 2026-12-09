#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: DM-IMU-L1 classic CAN driver and LibXR Topic bridge
depends: []
=== END MANIFEST === */
// clang-format on

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "can.hpp"
#include "libxr.hpp"

namespace Pldx::DmImu {

enum class DataType : uint8_t {
  ACCELERATION = 1,
  GYROSCOPE = 2,
  EULER = 3,
  QUATERNION = 4,
};

struct Data {
  DataType type = DataType::ACCELERATION;
  Eigen::Matrix<float, 3, 1> vector = Eigen::Matrix<float, 3, 1>::Zero();
  LibXR::Quaternion<float> quaternion{};
  float temperature = 0.0F;
};

struct Output {
  Eigen::Matrix<float, 3, 1> gyro = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> accl = Eigen::Matrix<float, 3, 1>::Zero();
  LibXR::Quaternion<float> quaternion{};
  LibXR::EulerAngle<float> euler{};
  float temperature = 0.0F;
};

struct Response {
  uint8_t command = 0;
  uint8_t ack = 0;
  uint32_t value = 0;
};

/** DM-IMU-L1 manual V1.4, firmware 2.1.0.0, appendices C and F. */
class Protocol {
 public:
  static constexpr float DEG_TO_RAD = 0.017453292519943295F;
  static constexpr float GRAVITY = 9.80665F;

  static bool DecodeData(const LibXR::CAN::ClassicPack& pack, Data& data) {
    if (pack.type != LibXR::CAN::Type::STANDARD || pack.dlc != 8U ||
        pack.data[0] < 1U || pack.data[0] > 4U) {
      return false;
    }

    Data decoded{};
    decoded.type = static_cast<DataType>(pack.data[0]);
    if (decoded.type == DataType::QUATERNION) {
      // Consecutive W, X, Y, Z 14-bit fields, MSB first in DATA[1..7].
      // Explicit shifts avoid compiler bit-field layout and unaligned loads.
      const auto* p = pack.data;
      const uint16_t w = (uint16_t(p[1]) << 6U) | (p[2] >> 2U);
      const uint16_t x = (uint16_t(p[2] & 0x03U) << 12U) |
                         (uint16_t(p[3]) << 4U) | (p[4] >> 4U);
      const uint16_t y = (uint16_t(p[4] & 0x0FU) << 10U) |
                         (uint16_t(p[5]) << 2U) | (p[6] >> 6U);
      const uint16_t z = (uint16_t(p[6] & 0x3FU) << 8U) | p[7];
      decoded.quaternion = LibXR::Quaternion<float>(
          Scale(w, 2.0F, -1.0F, 16383.0F), Scale(x, 2.0F, -1.0F, 16383.0F),
          Scale(y, 2.0F, -1.0F, 16383.0F), Scale(z, 2.0F, -1.0F, 16383.0F));
      const float norm = decoded.quaternion.squaredNorm();
      if (norm < 0.25F || norm > 2.25F) {
        return false;
      }
      decoded.quaternion.normalize();
    } else {
      for (size_t axis = 0; axis < 3U; ++axis) {
        const uint16_t raw = ReadU16(pack.data + 2U + 2U * axis);
        if (decoded.type == DataType::ACCELERATION) {
          decoded.vector[axis] = Scale(raw, 470.4F, -235.2F);
        } else if (decoded.type == DataType::GYROSCOPE) {
          decoded.vector[axis] = Scale(raw, 69.76F, -34.88F);
        } else {
          decoded.vector[axis] = Scale(raw, axis == 0U ? 180.0F : 360.0F,
                                       axis == 0U ? -90.0F : -180.0F) *
                                 DEG_TO_RAD;
        }
      }
      if (decoded.type == DataType::ACCELERATION) {
        decoded.temperature = pack.data[1];
      } else if (decoded.type == DataType::EULER) {
        // CAN stores pitch, yaw, roll; LibXR uses roll, pitch, yaw (ZYX).
        decoded.quaternion = LibXR::Quaternion<float>(
            LibXR::EulerAngle<float>(decoded.vector[2], decoded.vector[0],
                                     decoded.vector[1])
                .ToQuaternion());
      }
    }
    data = decoded;
    return true;
  }

  static bool DecodeResponse(const LibXR::CAN::ClassicPack& pack,
                             Response& response) {
    if (pack.type != LibXR::CAN::Type::STANDARD || pack.dlc != 8U ||
        pack.data[0] != 0xCCU || pack.data[2] != 0xDDU || pack.data[3] > 3U) {
      return false;
    }
    response = {pack.data[1], pack.data[3],
                uint32_t(pack.data[4]) | (uint32_t(pack.data[5]) << 8U) |
                    (uint32_t(pack.data[6]) << 16U) |
                    (uint32_t(pack.data[7]) << 24U)};
    return true;
  }

  static LibXR::CAN::ClassicPack Request(uint32_t id, uint8_t command,
                                         bool write = false,
                                         uint32_t value = 0U) {
    LibXR::CAN::ClassicPack pack{};
    pack.id = id;
    pack.type = LibXR::CAN::Type::STANDARD;
    pack.dlc = 8U;
    pack.data[0] = 0xCCU;
    pack.data[1] = command;
    pack.data[2] = write ? 1U : 0U;
    pack.data[3] = 0xDDU;
    if (write) {
      for (size_t byte = 0; byte < 4U; ++byte) {
        pack.data[4U + byte] = static_cast<uint8_t>(value >> (8U * byte));
      }
    }
    return pack;
  }

 private:
  static uint16_t ReadU16(const uint8_t* p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8U);
  }

  static float Scale(uint16_t raw, float span, float minimum,
                     float maximum_raw = 65535.0F) {
    return static_cast<float>(raw) / maximum_raw * span + minimum;
  }
};

}  // namespace Pldx::DmImu

/**
 * Classic CAN sensor bridge. OnMonitor() runs Update() in the XRobot task.
 * CAN callbacks only enqueue timestamped frames; decoding and Topic publication
 * happen in Update(). Call getters and register commands from that same task.
 * Like other XRobot modules, the instance must outlive its CAN subscription.
 */
class DmImu {
 public:
  enum class AttitudeSource : uint8_t { EULER, QUATERNION };

  struct Param {
    LibXR::Quaternion<float> rotation;
    const char* gyro_topic_name;
    const char* accl_topic_name;
    const char* quaternion_topic_name;
    const char* euler_topic_name;
    const char* temperature_topic_name;
    uint32_t can_id;
    uint32_t mst_id;
    uint32_t poll_period_ms;
    uint32_t online_timeout_ms;
    AttitudeSource attitude_source;
  };

  DmImu(LibXR::CAN& can,
        const Param& param = {.rotation = {1.0F, 0.0F, 0.0F, 0.0F},
                              .gyro_topic_name = "dm_gyro",
                              .accl_topic_name = "dm_accl",
                              .quaternion_topic_name = "dm_quaternion",
                              .euler_topic_name = "dm_euler",
                              .temperature_topic_name = "dm_temperature",
                              .can_id = 0x001U,
                              .mst_id = 0x011U,
                              .poll_period_ms = 10U,
                              .online_timeout_ms = 100U,
                              .attitude_source = AttitudeSource::EULER})
      : param_(param),
        can_(&can),
        gyro_topic_(LibXR::Topic::CreateTopic<decltype(output_.gyro)>(
            param.gyro_topic_name)),
        accl_topic_(LibXR::Topic::CreateTopic<decltype(output_.accl)>(
            param.accl_topic_name)),
        quaternion_topic_(
            LibXR::Topic::CreateTopic<decltype(output_.quaternion)>(
                param.quaternion_topic_name)),
        euler_topic_(LibXR::Topic::CreateTopic<decltype(output_.euler)>(
            param.euler_topic_name)),
        temperature_topic_(
            LibXR::Topic::CreateTopic<float>(param.temperature_topic_name)) {
    REQUIRE(param_.can_id >= 1U && param_.can_id <= 0x7FFU &&
            param_.mst_id >= 1U && param_.mst_id <= 0x7FFU &&
            param_.can_id != param_.mst_id);
    const float norm = param_.rotation.squaredNorm();
    REQUIRE(std::isfinite(norm) && norm > 1.0e-12F);
    REQUIRE(param_.online_timeout_ms > 0U);
    REQUIRE(param_.attitude_source == AttitudeSource::EULER ||
            param_.attitude_source == AttitudeSource::QUATERNION);
    param_.rotation.normalize();
    auto callback = LibXR::CAN::Callback::Create(
        [](bool, DmImu* self, const LibXR::CAN::ClassicPack& pack) {
          if (pack.type != LibXR::CAN::Type::STANDARD || pack.dlc != 8U ||
              pack.id != self->param_.mst_id) {
            return;
          }
          const ReceivedFrame frame{pack, LibXR::Timebase::GetMicroseconds()};
          if (self->rx_frames_.Put(frame) != LibXR::ErrorCode::OK) {
            self->dropped_frames_.fetch_add(1U, std::memory_order_relaxed);
          }
        },
        this);
    can_->Register(callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, param_.mst_id,
                   param_.mst_id);
  }

  void OnMonitor() { Update(); }

  void Update() {
    ReceivedFrame frame{};
    // Bound the work even if CAN interrupts keep producing frames.
    for (size_t count = 0; count < RX_CAPACITY; ++count) {
      if (rx_frames_.Get(frame) != LibXR::ErrorCode::OK) {
        break;
      }
      OnFrame(frame);
    }
    online_ = IsOnline();
    Poll();
  }

  /** All three required streams must be fresh; ACKs cannot keep the IMU online.
   */
  bool IsOnline() const {
    const auto now = LibXR::Timebase::GetMicroseconds();
    for (size_t stream = 0; stream < received_.size(); ++stream) {
      if (!received_[stream] ||
          (now - received_time_[stream]).ToMicrosecond() >
              uint64_t(param_.online_timeout_ms) * 1000U) {
        return false;
      }
    }
    return true;
  }

  const Pldx::DmImu::Output& GetOutput() const { return output_; }
  const Pldx::DmImu::Response& GetLastResponse() const {
    return last_response_;
  }
  uint32_t GetResponseCount() const { return response_count_; }
  uint32_t GetDroppedFrames() const {
    return dropped_frames_.load(std::memory_order_relaxed);
  }
  uint32_t GetTxFailures() const { return tx_failures_; }

  // A successful return means the local CAN driver accepted the request.
  // Read GetLastResponse()/GetResponseCount() for the device's application ACK.
  LibXR::ErrorCode ReadRegister(uint8_t command) {
    return Send(Pldx::DmImu::Protocol::Request(param_.can_id, command));
  }

  LibXR::ErrorCode WriteRegister(uint8_t command, uint32_t value) {
    return Send(
        Pldx::DmImu::Protocol::Request(param_.can_id, command, true, value));
  }

 private:
  static constexpr size_t RX_CAPACITY = 16U;
  struct ReceivedFrame {
    LibXR::CAN::ClassicPack pack;
    LibXR::MicrosecondTimestamp timestamp;
  };

  void OnFrame(const ReceivedFrame& frame) {
    Pldx::DmImu::Data data{};
    if (!Pldx::DmImu::Protocol::DecodeData(frame.pack, data)) {
      if (Pldx::DmImu::Protocol::DecodeResponse(frame.pack, last_response_)) {
        ++response_count_;
      }
      return;
    }

    using Type = Pldx::DmImu::DataType;
    size_t stream = 0U;
    switch (data.type) {
      case Type::ACCELERATION:
        output_.accl = param_.rotation * data.vector;
        output_.accl /= Pldx::DmImu::Protocol::GRAVITY;
        output_.temperature = data.temperature;
        accl_topic_.Publish(output_.accl, frame.timestamp);
        temperature_topic_.Publish(output_.temperature, frame.timestamp);
        break;
      case Type::GYROSCOPE:
        stream = 1U;
        output_.gyro = param_.rotation * data.vector;
        gyro_topic_.Publish(output_.gyro, frame.timestamp);
        break;
      case Type::EULER:
      case Type::QUATERNION:
        if ((data.type == Type::EULER) !=
            (param_.attitude_source == AttitudeSource::EULER)) {
          return;
        }
        stream = 2U;
        // Sensor attitude is world-from-sensor; rotation is app-from-sensor.
        output_.quaternion = data.quaternion * param_.rotation.conjugate();
        output_.quaternion.normalize();
        output_.euler =
            LibXR::EulerAngle<float>(output_.quaternion.ToEulerAngle());
        quaternion_topic_.Publish(output_.quaternion, frame.timestamp);
        euler_topic_.Publish(output_.euler, frame.timestamp);
        break;
    }
    received_[stream] = true;
    received_time_[stream] = frame.timestamp;
  }

  LibXR::ErrorCode Send(const LibXR::CAN::ClassicPack& pack) {
    const auto result = can_->AddMessage(pack);
    if (result != LibXR::ErrorCode::OK) {
      ++tx_failures_;
    }
    return result;
  }

  void Poll() {
    if (param_.poll_period_ms == 0U) {
      return;  // Device already configured for active reporting.
    }
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    if (poll_started_ && poll_index_ == 0U &&
        uint32_t(now - last_poll_time_ms_) < param_.poll_period_ms) {
      return;
    }
    const uint8_t attitude_command =
        param_.attitude_source == AttitudeSource::EULER ? 3U : 4U;
    const std::array<uint8_t, 3> commands{1U, 2U, attitude_command};
    while (poll_index_ < commands.size()) {
      if (ReadRegister(commands[poll_index_]) != LibXR::ErrorCode::OK) {
        return;  // Retry this command next monitor round, without spinning.
      }
      ++poll_index_;
    }
    poll_index_ = 0U;
    poll_started_ = true;
    last_poll_time_ms_ = now;
  }

  bool online_ = false;
  std::array<bool, 3> received_{};
  std::array<LibXR::MicrosecondTimestamp, 3> received_time_{};
  bool poll_started_ = false;
  uint32_t last_poll_time_ms_ = 0U;
  Pldx::DmImu::Output output_{};
  Pldx::DmImu::Response last_response_{};
  uint32_t response_count_ = 0U;
  std::atomic<uint32_t> dropped_frames_{0U};
  uint32_t tx_failures_ = 0U;
  size_t poll_index_ = 0U;
  Param param_;
  LibXR::CAN* can_;
  LibXR::SlotPool<ReceivedFrame> rx_frames_{RX_CAPACITY};
  LibXR::Topic gyro_topic_;
  LibXR::Topic accl_topic_;
  LibXR::Topic quaternion_topic_;
  LibXR::Topic euler_topic_;
  LibXR::Topic temperature_topic_;
};
