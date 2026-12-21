#pragma once
#include "protocol.hpp"
namespace sentry::full {
void navigation_packet(Serial& output, uint64_t time_us, float vx, float vy, float wz, bool valid);
void behavior_packet(Serial& output, uint64_t time_us, bool folded, bool rotor);
void referee_packet(Serial& output, uint8_t sequence, uint16_t power_w, uint16_t buffer_j);
}  // namespace sentry::full
