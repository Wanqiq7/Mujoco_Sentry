#pragma once

/* === MODULE MANIFEST V2 ===
module_description: ET08A and RF206S SBUS receiver
depends:
- id: GUET-PLDX/CMD
  ref: 7f52461fd181e9d101a587afe5b3a7da36ba5a1e
=== END MANIFEST === */

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "CMD.hpp"
#include "semaphore.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "uart.hpp"

/** @brief ET08A 通道端点与中位死区。 */
#define ET08A_CH_VALUE_MIN (353u)  /* 通道最小值 */
#define ET08A_CH_VALUE_MID (1024u) /* 通道中间值 */
#define ET08A_CH_VALUE_MAX (1694u) /* 通道最大值 */
#define ET08A_CH_DEADBAND (0.01f)  /* 归一化输入死区 */

/* ET08A switch raw value: up = 353, middle = 1024, down = 1694. */
#define ET08A_SW_VALUE_UP (353u)    /* Switch top position */
#define ET08A_SW_VALUE_DOWN (1694u) /* Switch bottom position */
#define ET08A_SW_VALUE_MID (1024u)  /* Switch middle position */

#define ET08A_SIGNAL_TIMEOUT_MS (100u) /* 遥控失联时间，ms */

namespace ET08AProtocol {

enum class LinkState : uint8_t { NO_SIGNAL, ONLINE, FRAME_LOST, FAILSAFE };

struct Frame {
  std::array<uint16_t, 16> channels{};
  bool channel_17{};
  bool channel_18{};
  bool frame_lost{};
  bool failsafe{};

  [[nodiscard]] LinkState GetLinkState() const {
    if (failsafe) {
      return LinkState::FAILSAFE;
    }
    return frame_lost ? LinkState::FRAME_LOST : LinkState::ONLINE;
  }
};

class SbusDecoder {
 public:
  bool Push(uint8_t byte, Frame& frame) {
    if (size_ == 0 && byte != HEADER) {
      return false;
    }
    buffer_[size_++] = byte;
    if (size_ != buffer_.size()) {
      return false;
    }

    const uint8_t flags = buffer_[FLAGS_INDEX];
    if (buffer_.back() != FOOTER || (flags & 0xf0U) != 0) {
      const auto next_header =
          std::find(buffer_.begin() + 1, buffer_.end(), HEADER);
      size_ = static_cast<std::size_t>(buffer_.end() - next_header);
      std::memmove(buffer_.data(), buffer_.data() + (buffer_.size() - size_),
                   size_);
      return false;
    }

    std::size_t channel = 0;
    uint32_t packed = 0;
    unsigned int bits = 0;
    for (std::size_t index = 1; index < FLAGS_INDEX; ++index) {
      packed |= static_cast<uint32_t>(buffer_[index]) << bits;
      bits += 8;
      if (bits >= 11) {
        frame.channels[channel++] = static_cast<uint16_t>(packed & 0x07ffU);
        packed >>= 11;
        bits -= 11;
      }
    }
    frame.channel_17 = (flags & 0x01U) != 0;
    frame.channel_18 = (flags & 0x02U) != 0;
    frame.frame_lost = (flags & 0x04U) != 0;
    frame.failsafe = (flags & 0x08U) != 0;
    Reset();
    return true;
  }

  void Reset() { size_ = 0; }

 private:
  static constexpr uint8_t HEADER = 0x0f;
  static constexpr uint8_t FOOTER = 0x00;
  static constexpr std::size_t FLAGS_INDEX = 23;

  std::array<uint8_t, 25> buffer_{};
  std::size_t size_{};
};

}  // namespace ET08AProtocol

/**
 * @brief ET08A 遥控器 SBUS 接收与解析。
 * @details UART 线程完成解码、CMD 提交、拨杆事件和失联处理。
 */
class ET08A {
 public:
  enum class SwitchEvent : uint8_t {
    SC_UP,
    SC_MIDDLE,
    SC_DOWN,
    SD_UP,
    SD_DOWN
  };

  /** @brief 只接码，用于台架观察原始通道和链路状态。 */
  explicit ET08A(LibXR::UART& uart) : ET08A(uart, nullptr) {}

  /** @brief 配置 100000 8E2 串口并创建接收线程。 */
  explicit ET08A(LibXR::UART& uart, CMD* cmd) : cmd_(cmd), uart_(&uart) {
    uart_config_result_ =
        uart_->SetConfig({100000, LibXR::UART::Parity::EVEN, 8, 2});
    if (uart_config_result_ == LibXR::ErrorCode::OK) {
      thread_uart_.Create(this, ThreadET08A, "uart_et08a", 2048,
                          LibXR::Thread::Priority::HIGH);
    }
  }

  /** @brief 获取拨杆事件对象。 */
  LibXR::Event& GetEvent() { return et08a_event_; }

  /** @brief 装配完成后允许 UART 线程提交输入和拨杆事件。 */
  void OnMonitor() { events_ready_.store(true); }

  /** @brief UART 接收线程：拼帧、解析、提交命令并检查失联。 */
  static void ThreadET08A(ET08A* et08a) {
    LibXR::Semaphore ready{0};
    LibXR::ReadOperation operation{ready, 10};
    ET08AProtocol::SbusDecoder decoder;
    ET08AProtocol::Frame frame;
    std::array<uint8_t, 64> rx_buffer;
    CMD::Data rc_data{};

    while (true) {
      const auto count = std::clamp(et08a->uart_->read_port_->Size(),
                                    std::size_t{1}, rx_buffer.size());
      const auto result =
          et08a->uart_->Read({rx_buffer.data(), count}, operation);
      if (result == LibXR::ErrorCode::OK) {
        for (std::size_t index = 0; index < count; ++index) {
          if (!decoder.Push(rx_buffer[index], frame)) continue;
          et08a->last_frame_ = frame;
          et08a->last_frame_time_ms_ = LibXR::Timebase::GetMilliseconds();
          ++et08a->received_frames_;
          et08a->link_state_ = frame.GetLinkState();
          if (!et08a->cmd_ || !et08a->events_ready_.load()) continue;
          SwitchPosition sc, sd;
          if (et08a->ParseRC(frame, rc_data, sc, sd) == LibXR::ErrorCode::OK) {
            et08a->cmd_->FeedRC(CMD::RCInputSource::RC_INPUT_ET08A, rc_data);
            et08a->ActivateChangedEvents(sc, sd);
          } else {
            et08a->Offline();
          }
        }
      } else {
        decoder.Reset();
        if (result != LibXR::ErrorCode::TIMEOUT) LibXR::Thread::Sleep(1);
      }
      et08a->CheckoutOffline();
    }
  }

 private:
  enum class SwitchPosition : uint8_t { INVALID, UP, MIDDLE, DOWN };

  ET08AProtocol::LinkState link_state_{ET08AProtocol::LinkState::NO_SIGNAL};
  ET08AProtocol::Frame last_frame_{}; /* 最近一帧原始通道与链路标志 */
  uint32_t last_frame_time_ms_{};     /* 最近一次完整帧时间 */
  uint32_t received_frames_{};        /* 完整帧计数，含丢帧与失控保护帧 */
  bool input_valid_ = false;
  std::atomic<bool> events_ready_{false};
  SwitchPosition switch_sc_ = SwitchPosition::INVALID;
  SwitchPosition switch_sd_ = SwitchPosition::INVALID;
  LibXR::ErrorCode uart_config_result_{};
  CMD* const cmd_;
  LibXR::UART* uart_;
  LibXR::Event et08a_event_;
  LibXR::Thread thread_uart_;

  /** @brief 通道已校验范围，按中位两侧量程归一化并应用死区。 */
  static float NormalizeChannel(uint16_t raw) {
    const float value =
        (static_cast<float>(raw) - ET08A_CH_VALUE_MID) /
        (raw >= ET08A_CH_VALUE_MID ? ET08A_CH_VALUE_MAX - ET08A_CH_VALUE_MID
                                   : ET08A_CH_VALUE_MID - ET08A_CH_VALUE_MIN);
    return std::fabs(value) <= ET08A_CH_DEADBAND ? 0.0f : value;
  }

  /** @brief SBUS 通道判档；两档拨杆的中间区域视为无效。 */
  static SwitchPosition ReadSwitchPosition(uint16_t raw, bool three_positions) {
    if (raw < ET08A_SW_VALUE_UP || raw > ET08A_SW_VALUE_DOWN)
      return SwitchPosition::INVALID;
    if (raw < (ET08A_SW_VALUE_UP + ET08A_SW_VALUE_MID) / 2U)
      return SwitchPosition::UP;
    if (raw > (ET08A_SW_VALUE_MID + ET08A_SW_VALUE_DOWN) / 2U)
      return SwitchPosition::DOWN;
    return three_positions ? SwitchPosition::MIDDLE : SwitchPosition::INVALID;
  }

  /** @brief 校验并映射一帧遥控输入；提交完成后再同步 SC/SD 事件。 */
  LibXR::ErrorCode ParseRC(const ET08AProtocol::Frame& frame,
                           CMD::Data& output_data, SwitchPosition& sc,
                           SwitchPosition& sd) {
    if (frame.GetLinkState() != ET08AProtocol::LinkState::ONLINE)
      return LibXR::ErrorCode::CHECK_ERR;
    /* CH1: Yaw；CH2: 前后；CH3: Pitch（待实机核对）；CH4: 横移。 */
    for (std::size_t channel = 0; channel < 4; ++channel) {
      if (frame.channels[channel] < ET08A_CH_VALUE_MIN ||
          frame.channels[channel] > ET08A_CH_VALUE_MAX)
        return LibXR::ErrorCode::CHECK_ERR;
    }
    const auto sa = ReadSwitchPosition(frame.channels[4], false);
    const auto sb = ReadSwitchPosition(frame.channels[5], true);
    sc = ReadSwitchPosition(frame.channels[6], true);
    sd = ReadSwitchPosition(frame.channels[7], false);
    if (sa == SwitchPosition::INVALID || sb == SwitchPosition::INVALID ||
        sc == SwitchPosition::INVALID || sd == SwitchPosition::INVALID)
      return LibXR::ErrorCode::CHECK_ERR;

    output_data = CMD::Data{};
    output_data.chassis.vx = NormalizeChannel(frame.channels[3]);
    output_data.chassis.vy = NormalizeChannel(frame.channels[1]);
    output_data.chassis.wz = -NormalizeChannel(frame.channels[0]);
    output_data.gimbal.yaw = -NormalizeChannel(frame.channels[0]);
    output_data.gimbal.pit = NormalizeChannel(frame.channels[2]);
    output_data.chassis_online = output_data.gimbal_online = true;
    output_data.ctrl_source = CMD::ControlSource::CTRL_SOURCE_RC;
    output_data.launcher.isfire = sc != SwitchPosition::MIDDLE;
    output_data.remote = {
        .enabled = true,
        .mode = sd == SwitchPosition::UP ? CMD::Mode::CMD_OP_CTRL
                                         : CMD::Mode::CMD_AUTO_CTRL,
        .gimbal_mode = sc == SwitchPosition::DOWN ? CMD::Mode::CMD_AUTO_CTRL
                                                  : CMD::Mode::CMD_OP_CTRL,
        .motion = sb == SwitchPosition::UP       ? CMD::ChassisMotion::RELAX
                  : sb == SwitchPosition::MIDDLE ? CMD::ChassisMotion::FOLLOW
                                                 : CMD::ChassisMotion::ROTOR,
        .folded = sa == SwitchPosition::DOWN};
    return LibXR::ErrorCode::OK;
  }

  /** @brief 首次、恢复或换档时同步 SC/SD；保持原档时不重复触发。 */
  void ActivateChangedEvents(SwitchPosition sc, SwitchPosition sd) {
    if (!input_valid_ || switch_sc_ != sc) {
      et08a_event_.Active(static_cast<uint32_t>(sc) -
                          static_cast<uint32_t>(SwitchPosition::UP));
    }
    if (!input_valid_ || switch_sd_ != sd) {
      et08a_event_.Active(static_cast<uint32_t>(sd == SwitchPosition::UP
                                                    ? SwitchEvent::SD_UP
                                                    : SwitchEvent::SD_DOWN));
    }
    input_valid_ = true;
    switch_sc_ = sc;
    switch_sd_ = sd;
  }

  /** @brief 撤销遥控输入，恢复后的首帧重新同步当前拨杆档位。 */
  void Offline() {
    if (!input_valid_) return;
    input_valid_ = false;
    CMD::Data offline{};
    cmd_->FeedRC(CMD::RCInputSource::RC_INPUT_ET08A, offline);
  }

  /** @brief 完整帧超过 100 ms 未更新时标记无信号并撤销输入。 */
  void CheckoutOffline() {
    const uint32_t now = LibXR::Timebase::GetMilliseconds();
    if (now - last_frame_time_ms_ >= ET08A_SIGNAL_TIMEOUT_MS) {
      link_state_ = ET08AProtocol::LinkState::NO_SIGNAL;
      Offline();
    }
  }
};
