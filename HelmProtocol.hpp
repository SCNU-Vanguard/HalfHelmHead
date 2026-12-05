#pragma once

#include <cstdint>

namespace HelmInfantry
{
static constexpr uint8_t PROTO_VERSION = 1U;

enum class ChassisMode : uint8_t
{
  RELAX = 0U,
  FOLLOW = 1U,
  INDEPENDENT = 2U,
  ROTOR = 3U,
};

enum class NeckCmd : uint8_t
{
  LAY = 0U,
  STAND = 1U,
};

enum class ShootCmd : uint8_t
{
  STOP = 0U,
  READY = 1U,
  FIRE = 2U,
};

struct __attribute__((packed)) HelmCtrlSync
{
  static constexpr uint8_t FLAG_ENABLED = (1U << 0);
  static constexpr uint8_t FLAG_IMU_VALID = (1U << 1);
  static constexpr uint8_t FLAG_FRIC_READY = (1U << 2);
  static constexpr uint8_t FLAG_NECK_FIRE_SAFE = (1U << 3);
  static constexpr uint8_t FLAG_AUTO_AIM = (1U << 4);
  static constexpr uint8_t FLAG_CLIMB = (1U << 5);
  static constexpr uint8_t FLAG_UI_REFRESH = (1U << 6);
  static constexpr uint8_t FLAG_FOLLOW_ALLOW = (1U << 7);
  static constexpr uint8_t FLAG2_YAW_LOCK_REL = (1U << 0);
  static constexpr uint8_t FLAG2_RAW_FIRE_REQ = (1U << 1);

  uint8_t proto_ver = PROTO_VERSION;
  uint8_t head_boot_id = 0U;
  uint16_t sample_seq = 0U;
  uint8_t auth_ack = 0U;
  uint8_t chassis_mode = static_cast<uint8_t>(ChassisMode::RELAX);
  uint8_t neck_cmd = static_cast<uint8_t>(NeckCmd::LAY);
  uint8_t shoot_cmd = static_cast<uint8_t>(ShootCmd::STOP);
  uint8_t flags = 0U;
  uint8_t flags2 = 0U;
  int16_t target_yaw_dot_mrad_s = 0;    ///< 0.001 rad/s (±32.767 rad/s)
  int16_t target_yaw_ddot_crad_s2 = 0;  ///< 0.01 rad/s^2 (±327.67 rad/s^2)

  float vx_mps = 0.0f;
  float vy_mps = 0.0f;
  float vw_rads = 0.0f;
  float target_yaw_rad = 0.0f;
  float ins_yaw_rad = 0.0f;
  float ins_yaw_gyro_rads = 0.0f;
  float feed_rate_hz = 0.0f;
  float ins_pit_rad = 0.0f;
};

struct __attribute__((packed)) HelmBaseStatus
{
  static constexpr uint8_t FLAG_YAW_ONLINE = (1U << 0);
  static constexpr uint8_t FLAG_FEEDER_ONLINE = (1U << 1);
  static constexpr uint8_t FLAG_REF_ONLINE = (1U << 2);
  static constexpr uint8_t FLAG_OVERHEATED = (1U << 3);
  static constexpr uint8_t FLAG_WAITING_RELEASE = (1U << 4);
  static constexpr uint8_t FLAG_JAM_FAULT = (1U << 5);

  uint8_t proto_ver = PROTO_VERSION;
  uint8_t base_boot_id = 0U;
  uint16_t status_seq = 0U;
  uint8_t auth_epoch = 0U;
  uint8_t flags = 0U;
  uint16_t bullet_count = 0U;
  float yaw_motor_pos_rad = 0.0f;
  float heat_reserve = 0.0f;
  uint8_t robot_id = 0U;
  uint8_t game_progress = 0U;
  uint16_t shot_seq = 0U;
  float bullet_speed = 0.0f;
};

// SharedTopicFDCAN 单帧上限 64B，扣除 17B Topic 元头后业务载荷必须 <= 46B
static_assert(sizeof(HelmCtrlSync) <= 46U, "HelmCtrlSync exceeds 1 CAN-FD frame budget");
static_assert(sizeof(HelmBaseStatus) <= 46U, "HelmBaseStatus exceeds 1 CAN-FD frame budget");
}  // namespace HelmInfantry
