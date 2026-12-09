#pragma once

/* clang-format off */
/* === MODULE MANIFEST V2 ===
module_description: 控制命令模块
depends: []
=== END MANIFEST === */
/* clang-format on */

/**
 * @file CMD.hpp
 * @brief 控制命令处理模块
 * @details 负责处理来自不同控制源的命令，并将其转发到相应的执行单元
 */

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>

#include "event.hpp"
#include "libxr_def.hpp"
#include "message.hpp"
#include "mutex.hpp"

namespace Pldx {

enum class LifterPosition : uint8_t { TOP = 0, BOTTOM = 1, MIDDLE = 2 };

struct LifterFeedback {
  LifterPosition position = LifterPosition::MIDDLE;
  bool is_transformable = false;
  float transform_percent = 0.0f;
};

inline constexpr char LIFTER_TARGET_TOPIC[] = "lifter_target";
inline constexpr char LIFTER_FEEDBACK_TOPIC[] = "lifter_feedback";

enum class FoldAction : uint8_t { RELEASE, HOLD, TOP, BOTTOM };

struct ConfigurationFoldCommand {
  FoldAction action = FoldAction::RELEASE;
  uint32_t stamp_ms = 0U;
  uint32_t control_revision = 0U;
};

struct ConfigurationFeedback {
  LifterPosition position = LifterPosition::MIDDLE;
  float yaw_rad = 0.0F;
  bool fold_valid = false;
  bool yaw_valid = false;
  uint64_t fold_sample_us = 0U;
  uint64_t yaw_sample_us = 0U;
};

inline constexpr char CONFIGURATION_FOLD_COMMAND_TOPIC[] =
    "configuration_fold_command";
inline constexpr char CONFIGURATION_FEEDBACK_TOPIC[] = "configuration_feedback";
inline constexpr uint32_t CONFIGURATION_COMMAND_TIMEOUT_MS = 100U;

}  // namespace Pldx

/**
 * @class CMD
 * @brief 控制命令处理类
 * @details 负责处理来自不同控制源的命令，并将其转发到相应的执行单元
 */
class CMD {
 public:
  /**
   * @brief 控制源枚举
   */
  enum class ControlSource : uint8_t {
    CTRL_SOURCE_RC,  /* 遥控器控制源 */
    CTRL_SOURCE_AI,  ///< 上位机 / 自动控制 Host / automatic control
    CTRL_SOURCE_NUM  /* 控制源数量 */
  };

  /**
   * @brief 遥控链路输入源枚举
   */
  enum class RCInputSource : uint8_t {
    RC_INPUT_ET08A,
    RC_INPUT_REFEREE,
    RC_INPUT_NUM
  };

  /**
   * @brief 控制模式枚举
   */
  enum class Mode : uint8_t {
    CMD_OP_CTRL,   /* 操作员控制模式 */
    CMD_AUTO_CTRL, /* 自动控制模式 */
  };

  struct ControlSelection {
    Mode mode;
    uint32_t revision;
    ControlSource chassis_source;
  };

  /** 遥控只产生 RELAX/FOLLOW/ROTOR；导航只产生 NAVIGATION/NAVIGATION_ROTOR。 */
  enum class ChassisMotion : uint8_t {
    RELAX,
    FOLLOW,
    ROTOR,
    NAVIGATION,
    NAVIGATION_ROTOR
  };

  struct RemoteControl {
    bool enabled = false;
    Mode mode = Mode::CMD_OP_CTRL;         // 底盘遥控 / AUTONAV 选择。
    Mode gimbal_mode = Mode::CMD_OP_CTRL;  // 云台遥控 / 自瞄选择。
    ChassisMotion motion = ChassisMotion::RELAX;
    bool folded = false;
  };

  /**
   * @brief 底盘小模式枚举
   */
  enum class ChasStat : int8_t {
    NONE = 0,  /*无模式*/
    BOOST = 1, /*加速*/
  };

  /**
   * @brief 底盘复合命令：运动目标与动力学前馈（N、N、N·m）。
   */
  typedef struct ChassisCMD {
    float vx = 0.0F;
    float vy = 0.0F;
    float wz = 0.0F;
    float fx_n = 0.0F;
    float fy_n = 0.0F;
    float mz_nm = 0.0F;
    bool ff_valid = false;
    ChasStat self_define = ChasStat::NONE;
  } ChassisCMD;

  /**
   * @brief 云台控制命令结构体
   * @details 遥控 yaw/pit 为归一化输入，由云台按控制周期积分；
   *          AI yaw/pit 为绝对角，导数使用 rad/s 和 rad/s^2。
   */
  enum class YawReferenceKind : uint8_t { DIRECTION, CONTINUOUS };

  typedef struct GimbalCMD {
    float yaw;      /* 遥控归一化输入 / AI 偏航角 rad */
    float pit;      /* 遥控归一化输入 / AI 俯仰角 rad */
    float rol;      /* 翻滚角设定值，单位 rad */
    float yaw_dot;  /* yaw 角速度，单位 rad/s */
    float yaw_ddot; /* yaw 角加速度，单位 rad/s^2 */
    float pit_dot;  /* pit 角速度，单位 rad/s */
    float pit_ddot; /* pit 角加速度，单位 rad/s^2 */
    float rol_dot;  /* roll 角速度，单位 rad/s */
    float rol_ddot; /* roll 角加速度，单位 rad/s^2 */
    Mode control_mode = Mode::CMD_OP_CTRL; /* 同次仲裁的输入解释方式 */
    bool ai_online = false; /* 同次仲裁的视觉在线状态 */
    // Local monotonic source times, preserved when a cached target is
    // republished.
    uint64_t yaw_source_time_us = 0;
    uint64_t pit_source_time_us = 0;
    // Internal reference semantics; Talos frames retain DIRECTION by default.
    YawReferenceKind yaw_reference_kind = YawReferenceKind::DIRECTION;
  } GimbalCMD;

  /**
   * @brief 发射控制命令结构体
   */
  typedef struct {
    bool isfire;
  } LauncherCMD;

  /**
   * @brief 完整控制命令数据结构体
   */
  typedef struct Data {
    GimbalCMD gimbal;          /* 云台控制命令 */
    ChassisCMD chassis;        /* 底盘控制命令 */
    LauncherCMD launcher;      /* 发射控制命令 */
    bool chassis_online;       /* 底盘在线状态 */
    bool gimbal_online;        /* 云台在线状态 */
    ControlSource ctrl_source; /* 控制源 */
    RemoteControl remote;
    /* AI 底盘运动方式；首个导航行为帧前按 NAVIGATION 处理。 */
    ChassisMotion chassis_motion = ChassisMotion::NAVIGATION;
  } Data;

  /**
   * @brief 控制事件ID
   */
  enum {
    CMD_EVENT_START_CTRL = 0x13212508, /* 开始控制事件ID */
    CMD_EVENT_LOST_CTRL = 0x13212509   /* 丢失控制事件ID */
  };

  /**
   * @brief 获取当前控制模式
   * @return 当前控制模式
   */
  Mode GetCtrlMode() const { return GetControlSelection().mode; }

  bool ChassisRelaxRequested() const { return chassis_relax_requested_.load(); }

  ControlSelection GetControlSelection() const {
    const auto revision = control_revision_.load();
    return {ModeForRevision(revision), revision,
            (revision & 2U) ? ControlSource::CTRL_SOURCE_AI
                            : ControlSource::CTRL_SOURCE_RC};
  }

  Mode GetGimbalCtrlMode() const { return gimbal_control_mode_.load(); }

  bool GetAIGimbalStatus() const { return ai_gimbal_online_.load(); }

  /**
   * @brief 获取CMD模块的事件处理器
   * @return 事件处理器引用
   * @details 用于其他模块绑定事件或激活事件
   */
  LibXR::Event& GetEvent() { return cmd_event_; }

  /**
   * @brief 获取在线状态
   * @return 是否在线
   */
  bool Online() const { return this->online_; }

  /**
   * @brief 写入遥控器控制数据并同步发布
   * @details 默认按 ET08A 输入源写入
   */
  void FeedRC(const Data& rc_data) {
    this->FeedRC(RCInputSource::RC_INPUT_ET08A, rc_data);
  }

  /**
   * @brief 按遥控输入源写入控制数据并同步发布
   */
  void FeedRC(RCInputSource source, const Data& rc_data) {
    LibXR::Mutex::LockGuard guard(input_mutex_);
    const auto source_index = static_cast<size_t>(source);
    if (source_index >= static_cast<size_t>(RCInputSource::RC_INPUT_NUM)) {
      return;
    }

    this->rc_input_data_[source_index] = rc_data;
    this->rc_input_seq_[source_index] = ++this->rc_update_seq_;
    if (rc_data.chassis_online && IsRCInputActive(rc_data)) {
      this->active_rc_input_ = source;
    }
    ProcessAndPublish(GetCtrlMode(), GetGimbalCtrlMode());
  }

  /** HostData 提交完整 AI 快照；CMD 整体替换后同步仲裁和发布。 */
  void FeedAI(const Data& ai_data) {
    LibXR::Mutex::LockGuard guard(input_mutex_);
    data_[static_cast<size_t>(ControlSource::CTRL_SOURCE_AI)] = ai_data;
    ProcessAndPublish(GetCtrlMode(), GetGimbalCtrlMode());
  }

  /** 同次仲裁的来源、命令与两路原始运动请求；执行模式由控制侧选择。 */
  struct ChassisControl {
    ChassisCMD command{};
    ControlSource source = ControlSource::CTRL_SOURCE_RC;
    ChassisMotion remote_motion = ChassisMotion::RELAX;
    ChassisMotion navigation_motion = ChassisMotion::NAVIGATION;
    bool rc_online = false;
    uint32_t control_revision = 0U;
    bool folded_request = false;
  };

  /**
   * @brief CMD构造函数
   * @param mode 控制模式，默认为操作员控制模式
   * @param chassis_cmd_topic_name Chassis command topic name.
   * @param gimbal_cmd_topic_name Gimbal command topic name.
   * @param launcher_cmd_topic_name Launcher command topic name.
   * @param control_state_topic_name Coherent chassis command and mode topic.
   */
  CMD(Mode mode = CMD::Mode::CMD_OP_CTRL,
      const char* chassis_cmd_topic_name = "chassis_cmd",
      const char* gimbal_cmd_topic_name = "gimbal_cmd",
      const char* launcher_cmd_topic_name = "launcher_cmd",
      const char* control_state_topic_name = "control_state")
      : control_revision_(static_cast<uint32_t>(mode)),
        gimbal_control_mode_(mode),
        chassis_data_tp_(LibXR::Topic::CreateTopic<ChassisCMD>(
            chassis_cmd_topic_name, nullptr, true)),
        gimbal_data_tp_(LibXR::Topic::CreateTopic<GimbalCMD>(
            gimbal_cmd_topic_name, nullptr, true)),
        fire_data_tp_(LibXR::Topic::CreateTopic<LauncherCMD>(
            launcher_cmd_topic_name, nullptr, true)),
        control_state_tp_(LibXR::Topic::CreateTopic<ChassisControl>(
            control_state_topic_name, nullptr, true)) {
    /* 创建事件回调函数 */
    auto callback = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, CMD* cmd, uint32_t event_id) {
          UNUSED(in_isr);
          cmd->EventHandler(event_id);
        },
        this);
    /* 注册控制模式事件处理回调 */
    this->cmd_event_.Register(static_cast<uint32_t>(Mode::CMD_OP_CTRL),
                              callback);
    this->cmd_event_.Register(static_cast<uint32_t>(Mode::CMD_AUTO_CTRL),
                              callback);
  }

  /**
   * @brief 设置控制模式
   * @param mode 要设置的控制模式
   * @details 有效模式变化时立即更新状态、重新仲裁并发布
   */
  void SetCtrlMode(Mode mode) {
    LibXR::Mutex::LockGuard guard(input_mutex_);
    if (mode != Mode::CMD_OP_CTRL && mode != Mode::CMD_AUTO_CTRL) return;
    ProcessAndPublish(mode, mode);
  }

  /**
   * @brief 事件处理器
   * @param event_id 事件ID
   * @details 处理来自事件系统的控制模式切换请求
   */
  void EventHandler(uint32_t event_id) {
    if (event_id > static_cast<uint32_t>(Mode::CMD_AUTO_CTRL)) return;
    this->SetCtrlMode(static_cast<Mode>(event_id));
  }

 private:
  void UpdateSelection(Mode mode, bool ai_chassis) {
    const auto previous = control_revision_.load();
    const uint32_t selection =
        static_cast<uint32_t>(mode) | (ai_chassis ? 2U : 0U);
    // All writers hold input_mutex_; readers get mode and source atomically.
    if ((previous & 3U) != selection) {
      control_revision_.store(((previous + 4U) & ~3U) | selection);
    }
  }

  static Mode ModeForRevision(uint32_t revision) {
    static_assert(static_cast<uint32_t>(Mode::CMD_OP_CTRL) == 0U &&
                  static_cast<uint32_t>(Mode::CMD_AUTO_CTRL) == 1U);
    return static_cast<Mode>(revision & 1U);
  }

  std::atomic<uint32_t> control_revision_;
  std::atomic<Mode> gimbal_control_mode_;
  std::atomic<bool> online_{false};
  std::atomic<bool> chassis_relax_requested_{false};
  std::atomic<bool> ai_gimbal_online_{false};
  RCInputSource active_rc_input_ =
      RCInputSource::RC_INPUT_ET08A; /* 当前活动遥控输入源 */
  uint32_t rc_update_seq_ = 0;       /* 遥控输入数据更新序号 */

  std::array<Data, static_cast<size_t>(ControlSource::CTRL_SOURCE_NUM)>
      data_{}; /* 各控制源的数据 */
  std::array<Data, static_cast<size_t>(RCInputSource::RC_INPUT_NUM)>
      rc_input_data_{}; /* 各遥控输入源的数据 */
  std::array<uint32_t, static_cast<size_t>(RCInputSource::RC_INPUT_NUM)>
      rc_input_seq_{}; /* 各遥控输入源的数据序号 */

  LibXR::Mutex input_mutex_; /* 串行化各输入线程的仲裁和发布 */
  LibXR::Event cmd_event_;   /* 事件处理器 */
  LibXR::Topic chassis_data_tp_; /* 底盘命令主题 */
  LibXR::Topic gimbal_data_tp_;  /* 云台命令主题 */
  LibXR::Topic fire_data_tp_;    /* 开火命令主题 */
  LibXR::Topic control_state_tp_;
  /*--------------------------工具函数-------------------------------------------------*/
  static bool IsRCInputOnline(const Data& rc_data) {
    return rc_data.chassis_online;
  }

  static bool IsRCInputActive(const Data& rc_data) {
    constexpr float RC_ACTIVITY_EPS = 0.05f;

    return std::fabs(rc_data.chassis.vx) > RC_ACTIVITY_EPS ||
           std::fabs(rc_data.chassis.vy) > RC_ACTIVITY_EPS ||
           std::fabs(rc_data.chassis.wz) > RC_ACTIVITY_EPS ||
           std::fabs(rc_data.gimbal.yaw) > RC_ACTIVITY_EPS ||
           std::fabs(rc_data.gimbal.pit) > RC_ACTIVITY_EPS ||
           std::fabs(rc_data.gimbal.rol) > RC_ACTIVITY_EPS ||
           (rc_data.chassis.self_define != ChasStat::NONE) ||
           rc_data.launcher.isfire;
  }

  static Data MakeOfflineRCData() {
    Data rc_data{};
    rc_data.chassis_online = false;
    rc_data.gimbal_online = false;
    rc_data.ctrl_source = ControlSource::CTRL_SOURCE_RC;
    return rc_data;
  }

  Data SelectRCData() {
    const auto active_index = static_cast<size_t>(this->active_rc_input_);

    // 当前活动源在线则持续使用
    if (active_index < static_cast<size_t>(RCInputSource::RC_INPUT_NUM) &&
        this->IsRCInputOnline(this->rc_input_data_[active_index])) {
      return this->rc_input_data_[active_index];
    }

    // 活动源离线后寻找在线输入，优先检查 ET08A。
    for (size_t index = 0; index < rc_input_data_.size(); ++index) {
      if (IsRCInputOnline(rc_input_data_[index])) {
        active_rc_input_ = static_cast<RCInputSource>(index);
        return rc_input_data_[index];
      }
    }
    return MakeOfflineRCData();
  }

  void ProcessAndPublish(Mode mode, Mode gimbal_mode) {
    const Data rc_data = this->SelectRCData();
    if (rc_data.remote.enabled) {
      mode = rc_data.remote.mode;
      gimbal_mode = rc_data.remote.gimbal_mode;
    }
    gimbal_control_mode_.store(gimbal_mode);
    const Data& ai_data =
        this->data_[static_cast<size_t>(ControlSource::CTRL_SOURCE_AI)];
    UpdateSelection(mode, rc_data.chassis_online &&
                              mode == Mode::CMD_AUTO_CTRL &&
                              ai_data.chassis_online);
    chassis_relax_requested_.store(rc_data.remote.enabled &&
                                   rc_data.remote.motion ==
                                       ChassisMotion::RELAX);
    ai_gimbal_online_.store(ai_data.gimbal_online);
    ChassisCMD out_chassis{};
    GimbalCMD out_gimbal{};
    LauncherCMD out_launcher{};

    this->data_[static_cast<size_t>(ControlSource::CTRL_SOURCE_RC)] = rc_data;

    if (!rc_data.chassis_online && this->online_) {
      this->online_ = false;
      this->cmd_event_.Active(CMD_EVENT_LOST_CTRL);
    } else if (rc_data.chassis_online && !this->online_) {
      this->online_ = true;
      this->cmd_event_.Active(CMD_EVENT_START_CTRL);
    }

    const auto selection = GetControlSelection();
    if (selection.chassis_source == ControlSource::CTRL_SOURCE_RC) {
      out_chassis = rc_data.chassis;
      out_chassis.fx_n = out_chassis.fy_n = out_chassis.mz_nm = 0.0F;
      out_chassis.ff_valid = false;
    } else {
      out_chassis = ai_data.chassis;
    }
    if (gimbal_mode == Mode::CMD_OP_CTRL) {
      out_gimbal = rc_data.gimbal;
      out_launcher = rc_data.launcher;
    } else {
      out_gimbal = ai_data.gimbal_online ? ai_data.gimbal : rc_data.gimbal;
      // Vision and navigation have independent lifetimes. In automatic mode,
      // firing requires a live vision target plus both fire requests.
      out_launcher.isfire = ai_data.gimbal_online && ai_data.launcher.isfire &&
                            rc_data.launcher.isfire;
    }
    if (rc_data.remote.enabled &&
        rc_data.remote.motion == ChassisMotion::RELAX) {
      out_chassis = {};
    }
    if (!online_) {
      out_chassis = {};
      out_gimbal = {};
      out_launcher = {};
    }
    out_gimbal.control_mode = gimbal_mode;
    out_gimbal.ai_online = ai_data.gimbal_online;
    this->gimbal_data_tp_.Publish(out_gimbal);
    this->chassis_data_tp_.Publish(out_chassis);
    this->fire_data_tp_.Publish(out_launcher);
    ChassisControl control{out_chassis,
                           selection.chassis_source,
                           rc_data.remote.motion,
                           ai_data.chassis_motion,
                           online_,
                           selection.revision,
                           rc_data.remote.folded};
    control_state_tp_.Publish(control);
  }
};
