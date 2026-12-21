#include "board.hpp"

#include <algorithm>
#include <cmath>

namespace sentry::full {
namespace {
void little16(uint8_t* dst, double value) {
  const auto n = static_cast<int16_t>(std::clamp(std::round(value), -32768., 32767.));
  dst[0] = n & 255;
  dst[1] = static_cast<uint16_t>(n) >> 8;
}
}  // namespace
SerialPort::SerialPort() : UART(&rx_, &tx_) {
  tx_ = [](LibXR::WritePort&, bool) {};
}
void SerialPort::inject(const Serial& data) {
  if (data.size > sizeof(data.bytes)) throw std::runtime_error("Invalid UART packet length");
  if (!data.size) return;
  auto q = rx_.GetReadQueue(false);
  if (q.PushBatch(data.bytes, data.size) != ErrorCode::OK)
    throw std::runtime_error("Virtual UART receive overflow");
  q.Publish();
}
void SerialPort::drain(Serial& data) {
  for (;;) {
    auto q = tx_.GetWriteQueue(false);
    if (q.Empty()) break;
    const auto n = q.AvailableSize();
    if (n > sizeof(data.bytes) - data.size) throw std::runtime_error("Virtual UART send overflow");
    q.PopAll(data.bytes + data.size);
    data.size += n;
  }
}
ErrorCode Spi::complete(OperationRW& op, bool isr) {
  op.UpdateStatus(isr, ErrorCode::OK);
  if (op.type == OperationRW::OperationType::BLOCK)
    return op.data.sem_info.sem->Wait(op.data.sem_info.timeout);
  return ErrorCode::OK;
}
ErrorCode Spi::ReadAndWrite(LibXR::RawData rd, LibXR::ConstRawData wr, OperationRW& op, bool isr) {
  // The second SPI controller is a write-only WS2812 strip.
  if (accel_ || gyro_) throw std::runtime_error("Unsupported BMI088 raw SPI transaction");
  if (rd.size_) std::memset(rd.addr_, 0, rd.size_);
  (void)wr;
  return complete(op, isr);
}
ErrorCode Spi::MemWrite(uint16_t reg, LibXR::ConstRawData data, OperationRW& op, bool isr) {
  if (!accel_ || (accel_->high && gyro_->high) || (!accel_->high && !gyro_->high))
    throw std::runtime_error("Invalid SPI chip select");
  auto& registers = !accel_->high ? acc_regs_ : gyro_regs_;
  if (reg >= registers.size() || data.size_ > registers.size() - reg)
    throw std::runtime_error("BMI088 register write out of range");
  std::memcpy(registers.data() + reg, data.addr_, data.size_);
  return complete(op, isr);
}
ErrorCode Spi::MemRead(uint16_t reg, LibXR::RawData data, OperationRW& op, bool isr) {
  if (!accel_ || (accel_->high && gyro_->high) || (!accel_->high && !gyro_->high))
    throw std::runtime_error("Invalid SPI chip select");
  const bool acc = !accel_->high;
  const auto& registers = acc ? acc_regs_ : gyro_regs_;
  reg &= 0x7f;
  const size_t skip = acc ? 1 : 0;
  if (data.size_ < skip || data.size_ - skip > registers.size() - reg)
    throw std::runtime_error("BMI088 register read out of range");
  auto* p = static_cast<uint8_t*>(data.addr_);
  if (skip) *p++ = 0;
  std::memcpy(p, registers.data() + reg, data.size_ - skip);
  return complete(op, isr);
}
void Spi::sample(const Input& input) {
  acc_regs_[0] = 0x1e;
  gyro_regs_[0] = 0x0f;
  acc_regs_[0x22] = 22;
  acc_regs_[0x23] = 0;  // 45 degrees C
  const double acc_range = 3. * (1 << (acc_regs_[0x41] & 3));
  const double gyro_range = 2000. / (1 << std::min<int>(gyro_regs_[0x0f], 4));
  for (int i = 0; i < 3; ++i) {
    little16(&acc_regs_[0x12 + 2 * i], input.bmi_accel_m_s2[i] / 9.80665 * 32768 / acc_range);
    little16(&gyro_regs_[2 + 2 * i], input.bmi_gyro_rad_s[i] * 180 / M_PI * 32768 / gyro_range);
  }
}
void Board::feed(const Input& input) {
  output = {};
  output.header = input.header;
  imu.sample(input);
  if (input.can_count > std::size(input.can)) throw std::runtime_error("CAN receive overflow");
  for (size_t i = 0; i < input.can_count; ++i) {
    const auto& f = input.can[i];
    switch (f.bus) {
      case 1:
        can1.inject(f);
        break;
      case 2:
        can2.inject(f);
        break;
      case 3:
        can3.inject(f);
        break;
      default:
        throw std::runtime_error("Unknown CAN bus");
    }
  }
  for (size_t i = 0; i < serial.size(); ++i) serial[i].inject(input.uart[i]);
  gyro_int.pulse();
}
void Board::collect() {
  for (size_t i = 0; i < serial.size(); ++i) serial[i].drain(output.uart[i]);
}
}  // namespace sentry::full
