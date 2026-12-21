#include "host_wire.hpp"

#include <cstring>
#include <stdexcept>

#include "NavLink.hpp"
#include "Referee.hpp"
#include "message.hpp"

namespace sentry::full {
namespace {
template <typename T>
void pack(Serial& output, const char* name, const T& value, uint64_t time) {
  const auto topic = LibXR::Topic::FindOrCreate<T>(name);
  const auto size = sizeof(value) + LibXR::Topic::PACK_BASE_SIZE;
  if (size > sizeof(output.bytes) - output.size)
    throw std::runtime_error("Host serial packet overflow");
  LibXR::Topic mutable_topic(topic);
  if (mutable_topic.PackRaw({&value, sizeof(value)}, {output.bytes + output.size, size},
                            LibXR::MicrosecondTimestamp(time)) != LibXR::ErrorCode::OK)
    throw std::runtime_error("Cannot encode formal host packet");
  output.size += size;
}
}  // namespace
void navigation_packet(Serial& output, uint64_t time_us, float vx, float vy, float wz, bool valid) {
  const Pldx::HostDataLink::ChassisTarget value{vx, vy, wz, valid};
  pack(output, Pldx::HostDataLink::CHASSIS_TARGET_TOPIC, value, time_us);
}
void behavior_packet(Serial& output, uint64_t time_us, bool folded, bool rotor) {
  Pldx::HostDataLink::BehaviorData value{};
  value.desire_lifter_pos = folded ? 1 : 0;
  value.use_gyro_mode = rotor;
  pack(output, Pldx::HostDataLink::DECISION_COMMAND_TOPIC, value, time_us);
}
void referee_packet(Serial& output, uint8_t sequence, uint16_t power_w, uint16_t buffer_j) {
  const auto frame = [&]<typename T>(uint16_t command, const T& value) {
    const size_t size = sizeof(Referee::Header) + 2 + sizeof(value) + 2;
    if (size > sizeof(output.bytes) - output.size)
      throw std::runtime_error("Referee input overflow");
    auto* dst = output.bytes + output.size;
    Referee::Header header{};
    header.data_length = sizeof(value);
    header.seq = sequence++;
    header.crc8 = LibXR::CRC8::Calculate(&header, sizeof(header) - 1);
    std::memcpy(dst, &header, sizeof(header));
    dst[5] = command & 255;
    dst[6] = command >> 8;
    std::memcpy(dst + 7, &value, sizeof(value));
    auto crc = LibXR::CRC16::Calculate(dst, size - 2);
    dst[size - 2] = crc & 255;
    dst[size - 1] = crc >> 8;
    output.size += size;
  };
  Referee::RobotStatus status{};
  status.robot_id = 7;
  status.robot_level = 1;
  status.chassis_power_limit = power_w;
  status.power_gimbal_output = status.power_chassis_output = status.power_launcher_output = 1;
  frame(0x0201, status);
  Referee::PowerHeat heat{};
  heat.chassis_pwr_buff = buffer_j;
  frame(0x0202, heat);
}
}  // namespace sentry::full
