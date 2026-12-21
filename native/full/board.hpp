#pragma once
#include <array>
#include <cstring>
#include <stdexcept>

#include "can.hpp"
#include "gpio.hpp"
#include "protocol.hpp"
#include "pwm.hpp"
#include "spi.hpp"
#include "uart.hpp"

namespace sentry::full {
using LibXR::ErrorCode;
class Pin final : public LibXR::GPIO {
 public:
  bool high = true, enabled = false;
  bool Read() override { return high; }
  void Write(bool value) override { high = value; }
  ErrorCode EnableInterrupt() override {
    enabled = true;
    return ErrorCode::OK;
  }
  ErrorCode DisableInterrupt() override {
    enabled = false;
    return ErrorCode::OK;
  }
  ErrorCode SetConfig(Configuration) override { return ErrorCode::OK; }
  void pulse() {
    if (enabled) callback_.Run(false);
  }
};
class Pwm final : public LibXR::PWM {
 public:
  float duty{};
  bool enabled{};
  Configuration config{};
  ErrorCode SetDutyCycle(float value) override {
    duty = value;
    return ErrorCode::OK;
  }
  ErrorCode SetConfig(Configuration value) override {
    config = value;
    return ErrorCode::OK;
  }
  ErrorCode Enable() override {
    enabled = true;
    return ErrorCode::OK;
  }
  ErrorCode Disable() override {
    enabled = false;
    return ErrorCode::OK;
  }
};
class Bus final : public LibXR::CAN {
 public:
  Bus(uint8_t number, Output& output) : number_(number), output_(output) {}
  ErrorCode SetConfig(const Configuration&) override { return ErrorCode::OK; }
  uint32_t GetClockFreq() const override { return 1000000; }
  ErrorCode AddMessage(const ClassicPack& p) override {
    if (p.dlc > 8 || output_.can_count == std::size(output_.can))
      throw std::runtime_error("Virtual CAN transmit overflow");
    auto& f = output_.can[output_.can_count++];
    f.id = p.id;
    f.bus = number_;
    f.type = static_cast<uint8_t>(p.type);
    f.length = p.dlc;
    std::memcpy(f.bytes, p.data, p.dlc);
    return ErrorCode::OK;
  }
  void inject(const CanFrame& f) {
    if (f.length > 8 || f.type >= static_cast<uint8_t>(Type::TYPE_NUM))
      throw std::runtime_error("Invalid virtual CAN receive frame");
    ClassicPack p{};
    p.id = f.id;
    p.type = static_cast<Type>(f.type);
    p.dlc = f.length;
    std::memcpy(p.data, f.bytes, f.length);
    OnMessage(p, false);
  }

 private:
  uint8_t number_;
  Output& output_;
};
class SerialPort final : public LibXR::UART {
 public:
  SerialPort();
  ErrorCode SetConfig(Configuration c, bool = false) override {
    config = c;
    return ErrorCode::OK;
  }
  void inject(const Serial& data);
  void drain(Serial& data);
  Configuration config{};

 private:
  LibXR::ReadPort rx_{16384};
  LibXR::WritePort tx_{32, 16384};
};
class Spi final : public LibXR::SPI {
 public:
  Spi(Pin* accel, Pin* gyro)
      : SPI({rx_.data(), rx_.size()}, {tx_.data(), tx_.size()}), accel_(accel), gyro_(gyro) {}
  ErrorCode ReadAndWrite(LibXR::RawData rd, LibXR::ConstRawData wr, OperationRW& op,
                         bool isr = false) override;
  ErrorCode SetConfig(Configuration value) override {
    GetConfig() = value;
    return ErrorCode::OK;
  }
  uint32_t GetMaxBusSpeed() const override { return 80000000; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
  ErrorCode Transfer(size_t n, OperationRW& op, bool isr = false) override {
    if (n > rx_.size()) throw std::runtime_error("Virtual SPI transfer too large");
    return ReadAndWrite({rx_.data(), n}, {tx_.data(), n}, op, isr);
  }
  ErrorCode MemWrite(uint16_t reg, LibXR::ConstRawData data, OperationRW& op,
                     bool isr = false) override;
  ErrorCode MemRead(uint16_t reg, LibXR::RawData data, OperationRW& op, bool isr = false) override;
  void sample(const Input& input);

 private:
  static ErrorCode complete(OperationRW& op, bool isr);
  std::array<uint8_t, 2048> rx_{}, tx_{};
  std::array<uint8_t, 128> acc_regs_{}, gyro_regs_{};
  Pin *accel_, *gyro_;
};
struct Board {
  Output output;
  Pin accel_cs, gyro_cs, gyro_int;
  Pwm buzzer, heater;
  Spi imu{&accel_cs, &gyro_cs}, leds{nullptr, nullptr};
  Bus can1{1, output}, can2{2, output}, can3{3, output};
  std::array<SerialPort, 4> serial;
  void feed(const Input& input);
  void collect();
  [[noreturn]] void run();
};
}  // namespace sentry::full
