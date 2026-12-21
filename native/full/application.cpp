#include <algorithm>

#include "board.hpp"
#include "database.hpp"
#include "flash.hpp"
#include "ramfs.hpp"
#include "xrobot_main.hpp"
namespace sentry::full {
namespace {
class MemoryFlash final : public LibXR::Flash {
 public:
  explicit MemoryFlash(std::array<uint8_t, 65536>& bytes)
      : Flash(4096, 8, {bytes.data(), bytes.size()}), bytes_(bytes) {
    bytes_.fill(255);
  }
  ErrorCode Erase(size_t start, size_t n) override {
    if (start > bytes_.size() || n > bytes_.size() - start) return ErrorCode::OUT_OF_RANGE;
    std::fill_n(bytes_.data() + start, n, 255);
    return ErrorCode::OK;
  }
  ErrorCode Write(size_t start, LibXR::ConstRawData data) override {
    if (start > bytes_.size() || data.size_ > bytes_.size() - start) return ErrorCode::OUT_OF_RANGE;
    std::memcpy(bytes_.data() + start, data.addr_, data.size_);
    return ErrorCode::OK;
  }

 private:
  std::array<uint8_t, 65536>& bytes_;
};
}  // namespace
[[noreturn]] void Board::run() {
  LibXR::PlatformInit();
  std::array<uint8_t, 65536> storage{};
  MemoryFlash flash(storage);
  LibXR::DatabaseRaw<8> database(flash);
  LibXR::RamFS ramfs("VirtualMC02");
  // These are board resource names, not a second application assembly.
  auto& ACC_CS = accel_cs;
  auto& GYRO_CS = gyro_cs;
  auto& GYRO_INT = gyro_int;
  auto& pwm_tim12_ch2 = buzzer;
  auto& pwm_tim3_ch4 = heater;
  auto& spi2 = imu;
  auto& spi6 = leds;
  auto& uart5 = serial[0];
  auto& usart1 = serial[1];
  auto& usb_vision_cdc = serial[2];
  auto& usb_navigation_cdc = serial[3];
  XROBOT_MAIN();
}
}  // namespace sentry::full
