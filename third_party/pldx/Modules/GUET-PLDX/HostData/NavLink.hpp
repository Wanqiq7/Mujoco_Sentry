#pragma once

#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "libxr_def.hpp"
#include "libxr_mem.hpp"
#include "libxr_time.hpp"
#include "libxr_type.hpp"

namespace Pldx::HostDataLink {

inline constexpr char CHASSIS_TARGET_TOPIC[] = "nav_data";
inline constexpr char DECISION_COMMAND_TOPIC[] = "behavior_data";
inline constexpr char TEAM_INFO_TOPIC[] = "team_info";
inline constexpr char GAME_INFO_TOPIC[] = "game_info";
inline constexpr char ONLINE_INFO_TOPIC[] = "online_info";
inline constexpr char OFFLINE_INFO_TOPIC[] = "offline_info";
inline constexpr char RADAR_INFO_TOPIC[] = "radar_info";
inline constexpr char GIMBAL_FEEDBACK_TOPIC[] = "nav_gimbal_feedback";
inline constexpr char LAUNCHER_FEEDBACK_TOPIC[] = "nav_launcher_feedback_v1";

inline constexpr uint8_t FEEDBACK_YAW_VALID = 1U << 0U;
inline constexpr uint8_t FEEDBACK_PITCH_VALID = 1U << 1U;
inline constexpr uint8_t FEEDBACK_ANGULAR_VELOCITY_VALID = 1U << 2U;
inline constexpr uint8_t FEEDBACK_BULLET_SPEED_VALID = 1U << 3U;
inline constexpr uint8_t FEEDBACK_BULLET_COUNT_VALID = 1U << 4U;
inline constexpr uint8_t FEEDBACK_GIMBAL_MODE_VALID = 1U << 5U;
inline constexpr uint8_t FEEDBACK_VISION_TASK_VALID = 1U << 6U;
inline constexpr uint8_t FEEDBACK_VALID_MASK = 0x7FU;
inline constexpr uint8_t GIMBAL_BULLET_SPEED_VALID =
    FEEDBACK_BULLET_SPEED_VALID;
inline constexpr uint8_t GIMBAL_BULLET_COUNT_VALID =
    FEEDBACK_BULLET_COUNT_VALID;
inline constexpr uint8_t GIMBAL_MODE_VALID = FEEDBACK_GIMBAL_MODE_VALID;
inline constexpr uint8_t GIMBAL_SHOOT_MODE_VALID = FEEDBACK_VISION_TASK_VALID;

// Compact launcher sample consumed by HostDataLink before publishing the
// aggregate 28-byte GimbalFeedback payload.
struct [[gnu::packed]] GimbalFeedbackV1 {
  float bullet_speed_mps{};
  uint16_t bullet_count{};
  uint8_t gimbal_mode{};
  uint8_t shoot_mode{};
  uint8_t valid_flags{};
  uint8_t reserved[3]{};
};

inline constexpr uint16_t REF_CMD_GAME_STATUS = 0x0001U;
inline constexpr uint16_t REF_CMD_GAME_ROBOT_HP = 0x0003U;
inline constexpr uint16_t REF_CMD_FIELD_EVENTS = 0x0101U;
inline constexpr uint16_t REF_CMD_ROBOT_STATUS = 0x0201U;
inline constexpr uint16_t REF_CMD_POWER_HEAT = 0x0202U;
inline constexpr uint16_t REF_CMD_ROBOT_POSITION = 0x0203U;
inline constexpr uint16_t REF_CMD_ROBOT_BUFF = 0x0204U;
inline constexpr uint16_t REF_CMD_ROBOT_DAMAGE = 0x0206U;
inline constexpr uint16_t REF_CMD_BULLET_REMAINING = 0x0208U;
inline constexpr uint16_t REF_CMD_RFID = 0x0209U;
inline constexpr uint16_t REF_CMD_GROUND_ROBOT_POSITION = 0x020BU;
inline constexpr uint16_t REF_CMD_SENTRY_INFO = 0x020DU;

inline constexpr uint16_t SOURCE_GAME_STATUS = 1U << 0U;
inline constexpr uint16_t SOURCE_ROBOT_HP = 1U << 1U;
inline constexpr uint16_t SOURCE_FIELD_EVENT = 1U << 2U;
inline constexpr uint16_t SOURCE_ROBOT_STATUS = 1U << 3U;
inline constexpr uint16_t SOURCE_POWER_HEAT = 1U << 4U;
inline constexpr uint16_t SOURCE_ROBOT_POSITION = 1U << 5U;
inline constexpr uint16_t SOURCE_ROBOT_BUFF = 1U << 6U;
inline constexpr uint16_t SOURCE_ROBOT_DAMAGE = 1U << 7U;
inline constexpr uint16_t SOURCE_BULLET_REMAINING = 1U << 8U;
inline constexpr uint16_t SOURCE_RFID = 1U << 9U;
inline constexpr uint16_t SOURCE_SENTRY_POS = 1U << 10U;
inline constexpr uint16_t SUPPORTED_REFEREE_SOURCE_MASK =
    SOURCE_GAME_STATUS | SOURCE_ROBOT_HP | SOURCE_FIELD_EVENT |
    SOURCE_ROBOT_STATUS | SOURCE_POWER_HEAT | SOURCE_ROBOT_POSITION |
    SOURCE_ROBOT_BUFF | SOURCE_ROBOT_DAMAGE | SOURCE_BULLET_REMAINING |
    SOURCE_RFID | SOURCE_SENTRY_POS;
inline constexpr uint16_t REQUIRED_REFEREE_SOURCE_MASK =
    SOURCE_GAME_STATUS | SOURCE_ROBOT_HP | SOURCE_FIELD_EVENT |
    SOURCE_ROBOT_STATUS | SOURCE_POWER_HEAT | SOURCE_ROBOT_BUFF |
    SOURCE_BULLET_REMAINING | SOURCE_RFID | SOURCE_SENTRY_POS;

// ROS2_LIBXR wire payloads. Field order and one-byte packing are part of the
// external contract; do not reorder or substitute integer widths.
struct [[gnu::packed]] ChassisTarget {
  float vx_mps{};   /* chassis-frame velocity, m/s */
  float vy_mps{};   /* chassis-frame velocity, m/s */
  float wz_rad_s{}; /* yaw rate, rad/s */
  bool valid{};     /* false revokes the navigation velocity command */
};

struct [[gnu::packed]] BehaviorData {
  uint8_t pitch_mode{};
  uint8_t desire_stance{};
  uint8_t desire_lifter_pos{};
  float scan_yaw_min_rad{}; /* rad */
  float scan_yaw_max_rad{}; /* rad */
  uint16_t ammo_purchase_request{};
  uint8_t revive_request{};
  uint8_t remote_revive_request{};
  uint8_t remote_ammo_request{};
  uint8_t remote_health_request{};
  bool use_limited_scan{};
  bool not_aim_enemy{};
  bool use_capacitor{};
  bool tunnel_align_active{};
  float tunnel_align_angle_rad{}; /* rad */
  bool use_gyro_mode{};
};

struct [[gnu::packed]] TeamInfo {
  struct [[gnu::packed]] AllyRobotStatus {
    uint8_t robot_id{};
    uint16_t robot_hp{};
    float robot_pos_x{};
    float robot_pos_y{};
  };
  AllyRobotStatus ally_status[4]{};
  uint16_t outpost_hp{};
  uint16_t base_hp{};
};

struct [[gnu::packed]] GameInfo {
  uint16_t game_time_remaining{};
  uint16_t coin_remaining{};
  uint64_t event_code{};
  uint8_t game_status{};
  float manual_point_x{};
  float manual_point_y{};
  uint8_t manual_key{};
  uint16_t enemy_outpost_hp{};
  uint16_t enemy_base_hp{};
  uint16_t ally_control_degree{};
  uint16_t enemy_control_degree{};
};

struct [[gnu::packed]] SentryInfoOnline {
  uint16_t self_health{};
  uint16_t bullets_remaining{};
  uint16_t cooling_value{};
  uint16_t heat_limit{};
  uint16_t current_heat{};
  float sentry_pos_x{};
  float sentry_pos_y{};
  float speed_monitor_angle{};
  uint32_t sentry_info_1{};
  uint16_t sentry_info_2{};
  uint64_t sentry_info_3{};
  uint8_t energy_ratio{255U}; /* unavailable in 2027; 255 is unknown */
};

struct [[gnu::packed]] SentryInfoOffline {
  float yaw_camerainit_to_gimbal{}; /* deg, counterclockwise positive */
  uint8_t lifter_current_pos{};
  bool is_transformable{};
  float transform_state{};
  uint8_t capacitor_capacity{}; /* 0..100 percent; 255 means unavailable */
  float chassis_imu_yaw{};      /* rad */
  // True when the active tunnel-alignment request is within the firmware
  // alignment tolerance.
  bool tunnel_yaw_aligned{};
};

struct [[gnu::packed]] EnemyRobotStatus {
  uint8_t robot_id{};
  uint16_t robot_hp{};
  uint16_t allowed_projectile{};
  uint16_t robot_pos_x{};
  uint16_t robot_pos_y{};
};

struct [[gnu::packed]] RadarInfo {
  EnemyRobotStatus enemy_status[6]{};
  uint16_t enemy_coin_left{};
  uint16_t enemy_coin_accumulated{};
  bool is_enemy_outpost_sensed{};
};

struct [[gnu::packed]] GimbalFeedback {
  float yaw{};
  float pitch{};
  float yaw_velocity{};
  float pitch_velocity{};
  float bullet_speed{};
  uint16_t bullet_count{};
  uint8_t gimbal_mode{};
  uint8_t vision_task{};
  uint8_t valid_flags{};
  uint8_t reserved[3]{};
};

static_assert(std::endian::native == std::endian::little);
static_assert(sizeof(ChassisTarget) == 13U);
static_assert(sizeof(BehaviorData) == 26U);
static_assert(sizeof(TeamInfo::AllyRobotStatus) == 11U);
static_assert(sizeof(TeamInfo) == 48U);
static_assert(sizeof(GameInfo) == 30U);
static_assert(offsetof(GameInfo, event_code) == 4U);
static_assert(offsetof(GameInfo, enemy_outpost_hp) == 22U);
static_assert(offsetof(GameInfo, ally_control_degree) == 26U);
static_assert(offsetof(GameInfo, enemy_control_degree) == 28U);
static_assert(sizeof(SentryInfoOnline) == 37U);
static_assert(sizeof(SentryInfoOffline) == 16U);
static_assert(sizeof(EnemyRobotStatus) == 9U);
static_assert(sizeof(RadarInfo) == 59U);
static_assert(sizeof(GimbalFeedback) == 28U);
static_assert(sizeof(GimbalFeedbackV1) == 12U);
static_assert(offsetof(ChassisTarget, wz_rad_s) == 8U);
static_assert(offsetof(ChassisTarget, valid) == 12U);
static_assert(offsetof(BehaviorData, ammo_purchase_request) == 11U);
static_assert(offsetof(BehaviorData, use_gyro_mode) == 25U);
static_assert(offsetof(SentryInfoOffline, yaw_camerainit_to_gimbal) == 0U);
static_assert(offsetof(SentryInfoOffline, lifter_current_pos) == 4U);
static_assert(offsetof(SentryInfoOffline, is_transformable) == 5U);
static_assert(offsetof(SentryInfoOffline, transform_state) == 6U);
static_assert(offsetof(SentryInfoOffline, capacitor_capacity) == 10U);
static_assert(offsetof(SentryInfoOffline, chassis_imu_yaw) == 11U);
static_assert(offsetof(SentryInfoOffline, tunnel_yaw_aligned) == 15U);
static_assert(offsetof(TeamInfo, outpost_hp) == 44U);
static_assert(std::is_trivially_copyable_v<ChassisTarget>);
static_assert(std::is_trivially_copyable_v<BehaviorData>);
static_assert(std::is_trivially_copyable_v<TeamInfo>);
static_assert(std::is_trivially_copyable_v<GameInfo>);
static_assert(std::is_trivially_copyable_v<SentryInfoOnline>);
static_assert(std::is_trivially_copyable_v<SentryInfoOffline>);
static_assert(std::is_trivially_copyable_v<RadarInfo>);

}  // namespace Pldx::HostDataLink

namespace Pldx::HostDataLinkDetail {
// Validate wire bool representations before copying bytes into C++ bools.
inline bool ChassisPayloadValid(LibXR::ConstRawData payload) {
  return payload.addr_ != nullptr &&
         payload.size_ == sizeof(HostDataLink::ChassisTarget) &&
         static_cast<const uint8_t*>(
             payload.addr_)[offsetof(HostDataLink::ChassisTarget, valid)] <= 1U;
}

inline bool BehaviorPayloadValid(LibXR::ConstRawData payload) {
  if (payload.addr_ == nullptr ||
      payload.size_ != sizeof(HostDataLink::BehaviorData))
    return false;
  const auto* bytes = static_cast<const uint8_t*>(payload.addr_);
  return bytes[17] <= 1U && bytes[18] <= 1U && bytes[19] <= 1U &&
         bytes[20] <= 1U && bytes[25] <= 1U;
}

}  // namespace Pldx::HostDataLinkDetail

#include "SharedTopic.hpp"
#include "SharedTopicClient.hpp"

// All business Topics and subscribers must exist before constructing this
// adapter.
class NavLink {
 public:
  NavLink(LibXR::UART& uart, LibXR::RamFS& ramfs)
      : tx_(uart, 16,
            {"team_info", "game_info", "online_info", "offline_info",
             "radar_info", "nav_yaw_joint"}),
        rx_(uart, ramfs, "navigation", 256, {"nav_data", "behavior_data"}) {}

 private:
  SharedTopicClient tx_;
  SharedTopic rx_;
};
