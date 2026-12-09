#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: ATOM-IMU V5.3 classic CAN driver and LibXR Topic bridge
depends: []
=== END MANIFEST === */
// clang-format on

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <numbers>

#include "can.hpp"
#include "libxr.hpp"
#include "thread.hpp"
#include "transform.hpp"
#include "uart.hpp"

namespace Pldx::AtomImu {

/**
 * @brief Decoded ATOM-IMU UART payload.
 *
 * The wire format stores both timestamps as little-endian 40-bit values. The
 * floating-point fields are copied without relying on compiler bit-field
 * layout.
 */
struct Data {
  uint64_t time = 0;
  uint64_t sync = 0;

  struct Quaternion {
    float q0 = 1.0F;
    float q1 = 0.0F;
    float q2 = 0.0F;
    float q3 = 0.0F;
  } quat_;

  struct Vector3 {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
  } gyro_, accl_;  // gyro: rad/s, accl: g

  struct EulerAngles {
    float rol = 0.0F;
    float pit = 0.0F;
    float yaw = 0.0F;
  } eulr_;  // radians
};

struct TimeSync {
  uint64_t time = 0;
  uint64_t sync = 0;
};

struct Output {
  Eigen::Matrix<float, 3, 1> gyro = Eigen::Matrix<float, 3, 1>::Zero();
  Eigen::Matrix<float, 3, 1> accl = Eigen::Matrix<float, 3, 1>::Zero();
  LibXR::Quaternion<float> quaternion{};
  LibXR::EulerAngle<float> euler{};
};

// The caller validates both quaternions and normalizes the mounting rotation.
inline void TransformAttitude(const LibXR::Quaternion<float>& attitude,
                              const LibXR::Quaternion<float>& rotation,
                              Output& output) {
  // ATOM reports world-from-sensor; remove app-from-sensor on the right.
  output.quaternion = attitude * rotation.conjugate();
  output.quaternion.normalize();
  output.euler = LibXR::EulerAngle<float>(output.quaternion.ToEulerAngle());
}

inline bool Transform(const Data& data, LibXR::Quaternion<float> rotation,
                      Output& output) {
  const float rotation_norm = rotation.squaredNorm();
  const LibXR::Quaternion<float> input_quaternion(data.quat_.q0, data.quat_.q1,
                                                  data.quat_.q2, data.quat_.q3);
  const float quaternion_norm = input_quaternion.squaredNorm();
  if (!std::isfinite(rotation_norm) || rotation_norm <= 1.0e-12F ||
      !std::isfinite(quaternion_norm) || quaternion_norm <= 1.0e-12F) {
    return false;
  }

  rotation.normalize();
  output.gyro = rotation * Eigen::Matrix<float, 3, 1>(
                               data.gyro_.x, data.gyro_.y, data.gyro_.z);
  output.accl = rotation * Eigen::Matrix<float, 3, 1>(
                               data.accl_.x, data.accl_.y, data.accl_.z);

  TransformAttitude(input_quaternion, rotation, output);
  return true;
}

/**
 * @brief Parser for the 64-byte ATOM-IMU UART stream.
 *
 * Feed() accepts arbitrary chunks and resynchronizes on the 0xA5 prefix after
 * noise, truncated frames, or a CRC failure. Callbacks run synchronously in the
 * context that calls Feed().
 */
class PacketParser {
 public:
  static constexpr uint8_t PREFIX = 0xA5;
  static constexpr size_t FRAME_SIZE = 64;
  static constexpr size_t PAYLOAD_SIZE = FRAME_SIZE - 1;

  using Callback = LibXR::Callback<const Data&>;

  explicit PacketParser(Callback callback = {}) : callback_(callback) {}

  /**
   * @brief Calculate the ATOM-IMU CRC-8/MAXIM checksum.
   * @param bytes Bytes covered by the checksum.
   * @param size Number of bytes in bytes.
   * @param initial Initial CRC value; the device uses 0xFF.
   */
  static uint8_t CalculateCRC8(const uint8_t* bytes, size_t size,
                               uint8_t initial = 0xFF) {
    uint8_t crc = initial;
    while (size-- != 0U) {
      crc ^= *bytes++;
      for (uint8_t bit = 0; bit < 8U; ++bit) {
        crc = (crc & 1U) != 0U ? static_cast<uint8_t>((crc >> 1U) ^ 0x8CU)
                               : static_cast<uint8_t>(crc >> 1U);
      }
    }
    return crc;
  }

  /**
   * @brief Decode and validate one complete ATOM-IMU frame.
   * @return true when prefix, CRC, and all floating-point fields are valid.
   */
  static bool DecodeFrame(const uint8_t* frame, Data& data) {
    if (frame == nullptr || frame[0] != PREFIX ||
        CalculateCRC8(frame, PAYLOAD_SIZE) != frame[PAYLOAD_SIZE]) {
      return false;
    }

    data.time = ReadU40(frame + 1U);
    data.sync = ReadU40(frame + 6U);
    ReadFloat(frame + 11U, data.quat_.q0);
    ReadFloat(frame + 15U, data.quat_.q1);
    ReadFloat(frame + 19U, data.quat_.q2);
    ReadFloat(frame + 23U, data.quat_.q3);
    ReadFloat(frame + 27U, data.gyro_.x);
    ReadFloat(frame + 31U, data.gyro_.y);
    ReadFloat(frame + 35U, data.gyro_.z);
    ReadFloat(frame + 39U, data.accl_.x);
    ReadFloat(frame + 43U, data.accl_.y);
    ReadFloat(frame + 47U, data.accl_.z);
    ReadFloat(frame + 51U, data.eulr_.rol);
    ReadFloat(frame + 55U, data.eulr_.pit);
    ReadFloat(frame + 59U, data.eulr_.yaw);

    return IsFinite(data.quat_.q0) && IsFinite(data.quat_.q1) &&
           IsFinite(data.quat_.q2) && IsFinite(data.quat_.q3) &&
           IsFinite(data.gyro_.x) && IsFinite(data.gyro_.y) &&
           IsFinite(data.gyro_.z) && IsFinite(data.accl_.x) &&
           IsFinite(data.accl_.y) && IsFinite(data.accl_.z) &&
           IsFinite(data.eulr_.rol) && IsFinite(data.eulr_.pit) &&
           IsFinite(data.eulr_.yaw) && QuaternionValid(data);
  }

  /**
   * @brief Feed a byte stream into the parser.
   * @param bytes Input bytes; null data is ignored.
   * @param in_isr Whether the caller is in an interrupt context.
   */
  void Feed(LibXR::ConstRawData bytes, bool in_isr = false) {
    if (bytes.addr_ == nullptr) {
      return;
    }

    const auto* data = static_cast<const uint8_t*>(bytes.addr_);
    for (size_t index = 0; index < bytes.size_; ++index) {
      if (size_ == 0U && data[index] != PREFIX) {
        continue;
      }

      buffer_[size_++] = data[index];
      if (size_ != FRAME_SIZE) {
        continue;
      }

      Data decoded{};
      if (DecodeFrame(buffer_.data(), decoded)) {
        callback_.Run(in_isr, decoded);
        size_ = 0U;
      } else {
        Resynchronize();
      }
    }
  }

 private:
  static uint64_t ReadU40(const uint8_t* bytes) {
    return static_cast<uint64_t>(bytes[0]) |
           (static_cast<uint64_t>(bytes[1]) << 8U) |
           (static_cast<uint64_t>(bytes[2]) << 16U) |
           (static_cast<uint64_t>(bytes[3]) << 24U) |
           (static_cast<uint64_t>(bytes[4]) << 32U);
  }

  static void ReadFloat(const uint8_t* bytes, float& value) {
    static_assert(sizeof(float) == sizeof(uint32_t));
    const uint32_t bits = static_cast<uint32_t>(bytes[0]) |
                          (static_cast<uint32_t>(bytes[1]) << 8U) |
                          (static_cast<uint32_t>(bytes[2]) << 16U) |
                          (static_cast<uint32_t>(bytes[3]) << 24U);
    std::memcpy(&value, &bits, sizeof(value));
  }

  static bool IsFinite(float value) { return std::isfinite(value); }

  static bool QuaternionValid(const Data& data) {
    const float norm =
        data.quat_.q0 * data.quat_.q0 + data.quat_.q1 * data.quat_.q1 +
        data.quat_.q2 * data.quat_.q2 + data.quat_.q3 * data.quat_.q3;
    return std::isfinite(norm) && norm > 1.0e-12F;
  }

  void Resynchronize() {
    size_t next_prefix = 1U;
    while (next_prefix < FRAME_SIZE && buffer_[next_prefix] != PREFIX) {
      ++next_prefix;
    }

    if (next_prefix == FRAME_SIZE) {
      size_ = 0U;
      return;
    }

    size_ = FRAME_SIZE - next_prefix;
    std::memmove(buffer_.data(), buffer_.data() + next_prefix, size_);
  }

  std::array<uint8_t, FRAME_SIZE> buffer_{};
  size_t size_ = 0U;
  Callback callback_;
};

// ATOM SDK 08c1787: standard CAN, DLC 8. Offsets are relative to set_can_id.
enum class CanKind : uint8_t {
  ACCELERATION = 0,
  GYROSCOPE = 1,
  EULER = 3,
  QUATERNION = 4
};
struct CanData {
  CanKind kind = CanKind::GYROSCOPE;
  Eigen::Matrix<float, 3, 1> vector = Eigen::Matrix<float, 3, 1>::Zero();
  LibXR::Quaternion<float> quaternion{};
};

struct CanProtocol {
  static constexpr uint32_t MAX_21 = (1U << 21U) - 1U;
  static bool Decode(const LibXR::CAN::ClassicPack& pack, uint16_t base_id,
                     CanData& decoded) {
    if (pack.type != LibXR::CAN::Type::STANDARD || pack.dlc != 8U ||
        pack.id < base_id || pack.id > base_id + 4U)
      return false;
    const uint32_t offset = pack.id - base_id;
    decoded.kind = static_cast<CanKind>(offset);
    if (offset == static_cast<uint32_t>(CanKind::QUATERNION)) {
      float q[4]{};
      for (size_t i = 0U; i < 4U; ++i) {
        const uint16_t raw = uint16_t(pack.data[2U * i]) |
                             (uint16_t(pack.data[2U * i + 1U]) << 8U);
        const int32_t signed_raw =
            raw < 0x8000U ? int32_t(raw) : int32_t(raw) - 0x10000;
        q[i] = float(signed_raw) / 32767.0F;
      }
      decoded.quaternion = LibXR::Quaternion<float>(q[0], q[1], q[2], q[3]);
      const float norm = decoded.quaternion.squaredNorm();
      if (!std::isfinite(norm) || norm <= 1.0e-12F) return false;
      decoded.quaternion.normalize();
      return true;
    }
    float range;
    switch (decoded.kind) {
      case CanKind::ACCELERATION:
        range = 24.0F;
        break;  // g
      case CanKind::GYROSCOPE:
        range = 2000.0F * std::numbers::pi_v<float> / 180.0F;
        break;
      case CanKind::EULER:
        range = std::numbers::pi_v<float>;
        break;  // pitch, roll, yaw
      default:
        return false;  // base+2 is reserved, not a timestamp.
    }
    uint64_t raw = 0U;
    for (size_t i = 0U; i < 8U; ++i) raw |= uint64_t(pack.data[i]) << (8U * i);
    for (size_t i = 0U; i < 3U; ++i) {
      const uint32_t value = (raw >> (21U * i)) & MAX_21;
      decoded.vector[i] =
          -range + (float(value) / float(MAX_21)) * (2.0F * range);
    }
    return true;
  }
};

}  // namespace Pldx::AtomImu

/** ATOM V5.3 classic CAN receiver. Configure the device for gyro + quaternion.
 * Each Topic keeps the receive timestamp of its own frame. CAN carries no
 * device timestamp; repeated monitor calls never republish cached samples.
 */
class ImuLink {
 public:
  struct Param {
    LibXR::Quaternion<float> rotation;
    const char* gyro_topic_name;
    const char* accl_topic_name;
    const char* quaternion_topic_name;
    const char* euler_topic_name;
    uint16_t can_id;
    uint32_t online_timeout_ms;
  };

  ImuLink(LibXR::CAN& can,
          const Param& param = {.rotation = {1.0F, 0.0F, 0.0F, 0.0F},
                                .gyro_topic_name = "atom_gyro",
                                .accl_topic_name = "atom_accl",
                                .quaternion_topic_name = "atom_quaternion",
                                .euler_topic_name = "atom_euler",
                                .can_id = 0x30U,
                                .online_timeout_ms = 100U})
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
            param.euler_topic_name)) {
    ASSERT(param_.can_id <= 0x7FBU && param_.online_timeout_ms > 0U);
    const float norm = param_.rotation.squaredNorm();
    ASSERT(std::isfinite(norm) && norm > 1.0e-12F);
    param_.rotation.normalize();
    auto callback = LibXR::CAN::Callback::Create(
        [](bool, ImuLink* self, const LibXR::CAN::ClassicPack& pack) {
          if (pack.type != LibXR::CAN::Type::STANDARD || pack.dlc != 8U ||
              pack.id < self->param_.can_id ||
              pack.id > self->param_.can_id + 4U)
            return;
          const ReceivedFrame frame{pack, LibXR::Timebase::GetMicroseconds()};
          if (self->rx_frames_.Put(frame) != LibXR::ErrorCode::OK)
            self->dropped_frames_.fetch_add(1U, std::memory_order_relaxed);
        },
        this);
    can_->Register(callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, param_.can_id,
                   param_.can_id + 4U);
  }

  void OnMonitor() {
    ReceivedFrame frame{};
    for (size_t count = 0U; count < RX_CAPACITY; ++count) {
      if (rx_frames_.Get(frame) != LibXR::ErrorCode::OK) break;
      OnFrame(frame);
    }
    online_ = IsOnline();
  }

  bool IsOnline() const {
    const auto now = LibXR::Timebase::GetMicroseconds();
    for (size_t i = 0U; i < received_.size(); ++i) {
      if (!received_[i] || (now - received_time_[i]).ToMicrosecond() >
                               uint64_t(param_.online_timeout_ms) * 1000U)
        return false;
    }
    return true;
  }
  const Pldx::AtomImu::Output& GetOutput() const { return output_; }
  uint32_t GetDroppedFrames() const {
    return dropped_frames_.load(std::memory_order_relaxed);
  }

 private:
  static constexpr size_t RX_CAPACITY = 32U;
  struct ReceivedFrame {
    LibXR::CAN::ClassicPack pack;
    LibXR::MicrosecondTimestamp timestamp;
  };
  void OnFrame(const ReceivedFrame& frame) {
    Pldx::AtomImu::CanData data{};
    if (!Pldx::AtomImu::CanProtocol::Decode(frame.pack, param_.can_id, data))
      return;
    size_t stream = 0U;
    switch (data.kind) {
      case Pldx::AtomImu::CanKind::ACCELERATION:
        output_.accl = param_.rotation * data.vector;
        accl_topic_.Publish(output_.accl, frame.timestamp);
        return;  // Optional; acceleration cannot refresh required stream ages.
      case Pldx::AtomImu::CanKind::GYROSCOPE:
        output_.gyro = param_.rotation * data.vector;
        gyro_topic_.Publish(output_.gyro, frame.timestamp);
        break;
      case Pldx::AtomImu::CanKind::QUATERNION:
        stream = 1U;
        Pldx::AtomImu::TransformAttitude(data.quaternion, param_.rotation,
                                       output_);
        quaternion_topic_.Publish(output_.quaternion, frame.timestamp);
        euler_topic_.Publish(output_.euler, frame.timestamp);
        break;
      default:
        return;  // Euler output is disabled on this product.
    }
    received_[stream] = true;
    received_time_[stream] = frame.timestamp;
  }

  bool online_ = false;
  std::array<bool, 2> received_{};
  std::array<LibXR::MicrosecondTimestamp, 2> received_time_{};
  Pldx::AtomImu::Output output_{};
  std::atomic<uint32_t> dropped_frames_{0U};
  Param param_;
  LibXR::CAN* can_;
  LibXR::SlotPool<ReceivedFrame> rx_frames_{RX_CAPACITY};
  LibXR::Topic gyro_topic_;
  LibXR::Topic accl_topic_;
  LibXR::Topic quaternion_topic_;
  LibXR::Topic euler_topic_;
};
