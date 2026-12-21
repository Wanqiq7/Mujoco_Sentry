#include "plant.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <tuple>

namespace sentry::full {
namespace {
int id(mjModel* model, mjtObj type, const std::string& name) {
  int result = mj_name2id(model, type, name.c_str());
  if (result < 0) throw std::runtime_error("Virtual hardware model lacks " + name);
  return result;
}
unsigned encode(double x, double range, unsigned max) {
  return static_cast<unsigned>(std::clamp((x + range) / (2 * range), 0., 1.) * max);
}
double decode(unsigned x, double range, unsigned max) { return (double(x) / max * 2 - 1) * range; }
void big16(uint8_t* p, int x) {
  p[0] = (x >> 8) & 255;
  p[1] = x & 255;
}
void little16(uint8_t* p, int x) {
  p[0] = x & 255;
  p[1] = (x >> 8) & 255;
}
CanFrame& frame(Input& input, unsigned bus, unsigned id) {
  if (input.can_count == std::size(input.can)) throw std::runtime_error("CAN input overflow");
  auto& f = input.can[input.can_count++];
  f.bus = bus;
  f.id = id;
  f.length = 8;
  return f;
}
void sbus(Serial& serial, int sc) {
  unsigned channels[16];
  std::fill_n(channels, 16, 1024);
  channels[4] = 353;  // unfolded
  channels[5] = 353;  // chassis relaxed in this bench
  channels[6] = sc;
  channels[7] = 353;  // manual receiver
  serial.size = 25;
  serial.bytes[0] = 15;
  for (int i = 0; i < 16; ++i)
    for (int bit = 0; bit < 11; ++bit)
      if ((channels[i] >> bit) & 1)
        serial.bytes[1 + (i * 11 + bit) / 8] |= 1 << ((i * 11 + bit) % 8);
}
}  // namespace
void encode_receiver(Serial& serial, const RemoteInput& input) {
  unsigned channels[16];
  std::fill_n(channels, 16, 1024);
  const auto raw = [](float x) {
    if (!std::isfinite(x)) throw std::runtime_error("Non-finite receiver input");
    return static_cast<unsigned>(1024 + std::clamp(x, -1.f, 1.f) * (x < 0 ? 671 : 670));
  };
  channels[0] = raw(-input.yaw);
  channels[1] = raw(input.forward);
  channels[2] = raw(input.pitch);
  channels[3] = raw(input.lateral);
  channels[4] = input.folded ? 1694 : 353;
  channels[5] = input.motion == RemoteInput::Motion::Relax    ? 353
                : input.motion == RemoteInput::Motion::Follow ? 1024
                                                              : 1694;
  channels[6] = input.switch_c == RemoteInput::SwitchPosition::Up ? 353
                : input.switch_c == RemoteInput::SwitchPosition::Middle ? 1024
                                                                        : 1694;
  channels[7] = input.autonomy ? 1694 : 353;
  serial = {};
  serial.size = 25;
  serial.bytes[0] = 15;
  for (int i = 0; i < 16; ++i)
    for (int bit = 0; bit < 11; ++bit)
      if ((channels[i] >> bit) & 1)
        serial.bytes[1 + (i * 11 + bit) / 8] |= 1 << ((i * 11 + bit) % 8);
}
Input Plant::sense(uint64_t step, const std::optional<RemoteInput>& receiver) {
  auto input = sense(step, false);
  if (receiver && step % 10 == 0) encode_receiver(input.uart[0], *receiver);
  return input;
}
Plant::Plant(mjModel* model, mjData* data, const std::filesystem::path& path,
             const std::string& snapshot)
    : model_(model), data_(data) {
  const auto root = snapshot.empty() ? YAML::LoadFile(path) : YAML::Load(snapshot);
  std::set<std::pair<unsigned, unsigned>> occupied;
  for (const auto& item : root["motors"]) {
    const auto kind = item["model"].as<std::string>();
    int type = kind == "m3508"    ? 0
               : kind == "m2006"  ? 1
               : kind == "gm6020" ? 2
               : kind == "dm4310" ? 3
                                  : -1;
    if (type < 0) throw std::runtime_error("Unsupported virtual motor: " + kind);
    Motor m{item["bus"].as<unsigned>(),
            item["feedback"].as<unsigned>(0),
            item["command"].as<unsigned>(0),
            type,
            id(model, mjOBJ_JOINT, item["joint"].as<std::string>()),
            id(model, mjOBJ_ACTUATOR, item["actuator"].as<std::string>()),
            item["gear"].as<double>(1),
            item["sign"].as<double>(1),
            item["offset"].as<double>(0)};
    if (m.kind == 3) m.feedback = m.command + 0x10;
    if (m.bus < 1 || m.bus > 3 || m.feedback > 0x7ff || m.gear <= 0 || std::abs(m.sign) != 1 ||
        !occupied.emplace(m.bus, m.feedback).second)
      throw std::runtime_error("Invalid or duplicate virtual motor wiring");
    motors_.push_back(m);
  }
}
const double* Plant::sensor(const char* name) {
  return data_->sensordata + model_->sensor_adr[id(model_, mjOBJ_SENSOR, name)];
}
void Plant::motor_feedback(Input& input, Motor& m) {
  const double position = m.sign * data_->qpos[model_->jnt_qposadr[m.joint]] * m.gear + m.offset;
  const double omega = m.sign * data_->qvel[model_->jnt_dofadr[m.joint]] * m.gear;
  auto& f = frame(input, m.bus, m.feedback);
  if (m.kind == 3) {
    const double encoder =
        model_->jnt_limited[m.joint] ? position : std::remainder(position, 2 * M_PI);
    const unsigned p = encode(encoder, 2 * M_PI, 65535);
    const unsigned v = encode(omega, 30, 4095);
    const unsigned t = encode(m.torque, 10, 4095);
    f.bytes[0] = m.enabled ? 0x10 : 0;
    big16(f.bytes + 1, p);
    f.bytes[3] = v >> 4;
    f.bytes[4] = (v << 4) | (t >> 8);
    f.bytes[5] = t & 255;
    f.bytes[6] = f.bytes[7] = 30;
  } else {
    double angle = std::fmod(position, 2 * M_PI);
    if (angle < 0) angle += 2 * M_PI;
    big16(f.bytes, static_cast<unsigned>(angle / (2 * M_PI) * 8192) % 8192);
    big16(f.bytes + 2, static_cast<int>(std::clamp(omega * 30 / M_PI, -32768., 32767.)));
    const double scale = m.kind == 0 ? .0156224 * 20 : m.kind == 1 ? .005 * 10 : .741 * 3;
    big16(f.bytes + 4, static_cast<int>(std::clamp(m.torque / scale, -1., 1.) * 16384));
    f.bytes[6] = 30;
  }
}
Input Plant::sense(uint64_t step, bool receiver_online, int sc) {
  Input input{};
  input.header.step = step;
  input.header.time_us = step * 1000;
  for (auto& m : motors_) motor_feedback(input, m);
  // BMI088's physical mounting: +90 deg about Z relative to application axes.
  auto gyro = sensor("gimbal_imu_gyro");
  auto acc = sensor("gimbal_imu_accel");
  input.bmi_gyro_rad_s[0] = -gyro[1];
  input.bmi_gyro_rad_s[1] = gyro[0];
  input.bmi_gyro_rad_s[2] = gyro[2];
  input.bmi_accel_m_s2[0] = -acc[1];
  input.bmi_accel_m_s2[1] = acc[0];
  input.bmi_accel_m_s2[2] = acc[2];
  auto cg = sensor("chassis_imu_gyro");
  auto& f = frame(input, 1, 0x31);
  uint64_t bits = 0;
  for (int i = 0; i < 3; ++i)
    bits |= uint64_t(encode(cg[i], 2000 * M_PI / 180, 2097151)) << (21 * i);
  for (int i = 0; i < 8; ++i) f.bytes[i] = (bits >> (8 * i)) & 255;
  auto q = sensor("chassis_imu_quat");
  auto& fq = frame(input, 1, 0x34);
  for (int i = 0; i < 4; ++i) little16(fq.bytes + 2 * i, static_cast<int>(q[i] * 32767));
  auto bg = sensor("big_yaw_imu_gyro");
  auto ba = sensor("big_yaw_imu_accel");
  auto bq = sensor("big_yaw_imu_quat");
  const double roll =
      std::atan2(2 * (bq[0] * bq[1] + bq[2] * bq[3]), 1 - 2 * (bq[1] * bq[1] + bq[2] * bq[2]));
  const double pitch = std::asin(std::clamp(2 * (bq[0] * bq[2] - bq[3] * bq[1]), -1., 1.));
  const double yaw =
      std::atan2(2 * (bq[0] * bq[3] + bq[1] * bq[2]), 1 - 2 * (bq[2] * bq[2] + bq[3] * bq[3]));
  for (int type = 1; type <= 3; ++type) {
    auto& im = frame(input, 3, 0x71);
    im.bytes[0] = type;
    im.bytes[1] = 30;
    for (int i = 0; i < 3; ++i) {
      double lo, hi, x;
      if (type == 1) {
        lo = -235.2;
        hi = 235.2;
        x = ba[i];
      } else if (type == 2) {
        lo = -34.88;
        hi = 34.88;
        x = bg[i];
      } else {
        lo = i == 0 ? -M_PI / 2 : -M_PI;
        hi = -lo;
        x = i == 0 ? pitch : i == 1 ? yaw : roll;
      }
      little16(im.bytes + 2 + 2 * i, std::clamp((x - lo) / (hi - lo), 0., 1.) * 65535);
    }
  }
  if (receiver_online && step % 10 == 0) sbus(input.uart[0], sc);
  return input;
}
void Plant::actuate(const Output& output) {
  if (output.can_count > std::size(output.can)) throw std::runtime_error("CAN output overflow");
  for (unsigned n = 0; n < output.can_count; ++n) {
    const auto& f = output.can[n];
    if (f.length > 8) throw std::runtime_error("Malformed outgoing CAN frame");
    for (auto& m : motors_) {
      if (m.bus != f.bus) continue;
      if (m.kind == 3) {
        if (f.id != m.command || f.length != 8) continue;
        const auto* b = f.bytes;
        if (std::all_of(b, b + 7, [](uint8_t c) { return c == 255; })) {
          if (b[7] == 0xfc)
            m.enabled = true;
          else if (b[7] == 0xfd) {
            m.enabled = false;
            m.torque = 0;
          } else if (b[7] != 0xfb)
            throw std::runtime_error("Unsupported DM configuration command");
          continue;
        }
        const double p = decode((b[0] << 8) | b[1], 2 * M_PI, 65535);
        const double v = decode((b[2] << 4) | (b[3] >> 4), 30, 4095);
        const double kp = double(((b[3] & 15) << 8) | b[4]) / 4095 * 500;
        const double kd = double((b[5] << 4) | (b[6] >> 4)) / 4095 * 5;
        const double t = decode(((b[6] & 15) << 8) | b[7], 10, 4095);
        const double pos = m.sign * data_->qpos[model_->jnt_qposadr[m.joint]] + m.offset;
        const double vel = m.sign * data_->qvel[model_->jnt_dofadr[m.joint]];
        m.torque = m.enabled ? std::clamp(t + kp * (p - pos) + kd * (v - vel), -10., 10.) : 0;
      } else {
        unsigned group, slot;
        if (m.kind == 2) {
          group = m.feedback < 0x209 ? 0x1fe : 0x2fe;
          slot = m.feedback - (m.feedback < 0x209 ? 0x205 : 0x209);
        } else {
          group = m.feedback < 0x205 ? 0x200 : 0x1ff;
          slot = m.feedback - (m.feedback < 0x205 ? 0x201 : 0x205);
        }
        if (f.id != group || slot >= 4 || f.length != 8) continue;
        int raw = int16_t((f.bytes[2 * slot] << 8) | f.bytes[2 * slot + 1]);
        const double scale = m.kind == 0   ? .0156224 * 20 / 16384
                             : m.kind == 1 ? .005 * 10 / 10000
                                           : .741 * 3 / 16384;
        m.torque = raw * scale;
      }
    }
  }
  for (const auto& m : motors_) data_->ctrl[m.actuator] = m.sign * m.gear * m.torque;
}
}  // namespace sentry::full
