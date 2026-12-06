#pragma once

#include <cmath>
#include <cstdint>

#include "Motor.hpp"
#include "libxr_def.hpp"
#include "pid.hpp"

/**
 * @brief 2026 半舵缩头步兵跨板通信协议与公共工具命名空间。
 *        Cross-board communication protocol and shared utilities for the 2026 Half-Helm
 *        infantry.
 */
namespace HelmInfantry
{
static constexpr uint8_t PROTO_VERSION =
    1U;  ///< 跨板协议版本号 Cross-board protocol version

/**
 * @brief 底盘控制模式枚举。
 *        Chassis control mode enumeration.
 */
enum class ChassisMode : uint8_t
{
  RELAX = 0U,        ///< 失能释放 Relax / disable motors
  FOLLOW = 1U,       ///< 云台跟随模式 Follow gimbal yaw
  INDEPENDENT = 2U,  ///< 独立平动与角速度控制 Independent translation and rotation
  ROTOR = 3U,        ///< 小陀螺旋转模式 Gyro-spin mode
};

/**
 * @brief 颈部伸缩机构命令枚举。
 *        Neck articulation command enumeration.
 */
enum class NeckCmd : uint8_t
{
  LAY = 0U,    ///< 缩头收拢姿态 Retracted / stowed pose
  STAND = 1U,  ///< 抬头作战姿态 Extended combat pose
};

/**
 * @brief 发射许可模式枚举。
 *        Launcher fire state enumeration.
 */
enum class ShootCmd : uint8_t
{
  STOP = 0U,   ///< 停转停火 Stop friction wheels and feeder
  READY = 1U,  ///< 摩擦轮预热就绪 Friction wheels spun up and ready
  FIRE = 2U,   ///< 允许拨弹连发 Continuous firing allowed
};

LIBXR_PACKED_BEGIN
/**
 * @brief 上板到下板跨板控制同步快照（CAN-FD 单帧不超过 46 字节）。
 *        Upper-to-lower board control synchronization snapshot (<= 46 bytes per CAN-FD
 *        frame).
 */
struct LIBXR_PACKED HelmCtrlSync
{
  static constexpr uint8_t FLAG_ENABLED =
      (1U << 0);  ///< 上板允许使能 Upper system enabled
  static constexpr uint8_t FLAG_IMU_VALID =
      (1U << 1);  ///< 头部 IMU 数据有效 Head IMU valid
  static constexpr uint8_t FLAG_FRIC_READY =
      (1U << 2);  ///< 摩擦轮转速就绪 Friction wheels up to speed
  static constexpr uint8_t FLAG_NECK_FIRE_SAFE =
      (1U << 3);  ///< 机构伸出且在安全射角窗口 Safe firing pose
  static constexpr uint8_t FLAG_AUTO_AIM = (1U << 4);  ///< 自瞄模式激活 Auto-aim active
  static constexpr uint8_t FLAG_CLIMB = (1U << 5);     ///< 爬坡互锁状态 Climb mode flag
  static constexpr uint8_t FLAG_UI_REFRESH =
      (1U << 6);  ///< 裁判 UI 刷新请求 UI refresh pulse
  static constexpr uint8_t FLAG_FOLLOW_ALLOW =
      (1U << 7);  ///< 允许底盘随动 Chassis follow allowed
  static constexpr uint8_t FLAG2_YAW_LOCK_REL =
      (1U << 0);  ///< 锁大 Yaw 相对零位 Lock yaw relative zero
  static constexpr uint8_t FLAG2_RAW_FIRE_REQ =
      (1U << 1);  ///< 原始扳机按下信号 Raw trigger pulled

  uint8_t proto_ver = PROTO_VERSION;  ///< 协议版本 Protocol version
  uint8_t head_boot_id = 0U;          ///< 上板启动随机会话 ID Upper boot session ID
  uint16_t sample_seq = 0U;           ///< 单调递增采样序号 Monotonic sample sequence
  uint8_t auth_ack = 0U;              ///< 回显下板 auth_epoch Echoed base auth_epoch
  uint8_t chassis_mode =
      static_cast<uint8_t>(ChassisMode::RELAX);  ///< 底盘目标模式 Target ChassisMode
  uint8_t neck_cmd = static_cast<uint8_t>(NeckCmd::LAY);  ///< 颈部目标状态 Target NeckCmd
  uint8_t shoot_cmd =
      static_cast<uint8_t>(ShootCmd::STOP);  ///< 有效发射命令 Effective ShootCmd
  uint8_t flags = 0U;                        ///< 主标志位掩码 Primary status bitmask
  uint8_t flags2 = 0U;                       ///< 扩展标志位掩码 Secondary bitmask
  int16_t target_yaw_dot_mrad_s =
      0;  ///< 目标 Yaw 角速度前馈，单位 0.001 rad/s（±32.767 rad/s）Target yaw velocity
          ///< feedforward in 0.001 rad/s (±32.767 rad/s)
  int16_t target_yaw_ddot_crad_s2 =
      0;  ///< 目标 Yaw 角加速度前馈，单位 0.01 rad/s^2（±327.67 rad/s^2）Target yaw
          ///< acceleration feedforward in 0.01 rad/s^2 (±327.67 rad/s^2)

  float vx_mps = 0.0f;             ///< 车体期望 X 速度 (m/s) Commanded vx (m/s)
  float vy_mps = 0.0f;             ///< 车体期望 Y 速度 (m/s) Commanded vy (m/s)
  float vw_rads = 0.0f;            ///< 独立模式角速度 (rad/s) Independent omega (rad/s)
  float target_yaw_rad = 0.0f;     ///< IMU 系目标 Yaw (rad) Target yaw in IMU frame
  float ins_yaw_rad = 0.0f;        ///< IMU 实测 Yaw (rad) Measured IMU yaw
  float ins_yaw_gyro_rads = 0.0f;  ///< IMU 实测 Yaw 角速度 (rad/s) Measured yaw rate
  float feed_rate_hz = 0.0f;       ///< 请求射频 (发/s) Requested fire rate (shots/s)
  float ins_pit_rad = 0.0f;        ///< IMU 实测 Pitch (rad) Measured IMU pitch
};

/**
 * @brief 下板到上板状态与裁判转发原子快照（CAN-FD 单帧不超过 46 字节）。
 *        Lower-to-upper board status and referee relay snapshot (<= 46 bytes per CAN-FD
 *        frame).
 */
struct LIBXR_PACKED HelmBaseStatus
{
  static constexpr uint8_t FLAG_YAW_ONLINE =
      (1U << 0);  ///< Yaw 电机健康在线 Yaw motor healthy and online
  static constexpr uint8_t FLAG_FEEDER_ONLINE =
      (1U << 1);  ///< 拨弹电机在线 Feeder motor online
  static constexpr uint8_t FLAG_REF_ONLINE =
      (1U << 2);  ///< 裁判系统在线 Referee link online
  static constexpr uint8_t FLAG_OVERHEATED =
      (1U << 3);  ///< 热量超限禁发 Overheat firing lockout
  static constexpr uint8_t FLAG_WAITING_RELEASE =
      (1U << 4);  ///< 等待松扳机重锁 Waiting for trigger release
  static constexpr uint8_t FLAG_JAM_FAULT =
      (1U << 5);  ///< 卡弹重试超限故障 Jam retry fault latched

  uint8_t proto_ver = PROTO_VERSION;  ///< 协议版本 Protocol version
  uint8_t base_boot_id = 0U;          ///< 下板启动随机会话 ID Base boot session ID
  uint16_t status_seq = 0U;           ///< 状态帧单调序号 Status sequence number
  uint8_t auth_epoch = 0U;            ///< 发射授权纪元 Re-authorization epoch
  uint8_t flags = 0U;                 ///< FLAG_* 状态掩码 Status bitmask
  uint16_t bullet_count = 0U;         ///< 累计估算发弹数 Estimated fired bullets
  float yaw_motor_pos_rad = 0.0f;     ///< Yaw 电机相对位置 (rad) Yaw motor position (rad)
  float heat_reserve = 0.0f;          ///< 剩余热量余量 Remaining heat margin
  uint8_t robot_id = 0U;              ///< 裁判系统机器人 ID Referee robot ID
  uint8_t game_progress = 0U;         ///< 裁判系统比赛阶段 Game progress stage
  uint16_t shot_seq = 0U;             ///< 裁判系统击发包序号 Referee shot sequence
  float bullet_speed = 0.0f;  ///< 裁判系统最近弹速 (m/s) Measured bullet speed (m/s)
};
LIBXR_PACKED_END

// SharedTopicFDCAN 单帧上限 64B，扣除 17B Topic 元头后业务载荷必须 <= 46B
static_assert(sizeof(HelmCtrlSync) <= 46U, "HelmCtrlSync exceeds 1 CAN-FD frame budget");
static_assert(sizeof(HelmBaseStatus) <= 46U,
              "HelmBaseStatus exceeds 1 CAN-FD frame budget");

/**
 * @brief 将角度规范化到 [-pi, pi] 区间。
 *        Wrap an angle into the [-pi, pi] range.
 *
 * @param angle 输入角度 (rad)。
 *              Input angle (rad).
 * @return 规范化后的角度 (rad)。
 *         Wrapped angle in [-pi, pi] (rad).
 */
inline float WrapPi(float angle)
{
  return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
}

/**
 * @brief 按达妙（DM）电机状态机下发控制帧，包含过温断电、使能与故障清错。
 *        Drive a DM motor according to its state machine, including over-temperature
 *        shutdown, enabling, and fault recovery.
 *
 * @param motor 达妙电机实例引用。
 *              Reference to the DM motor instance.
 * @param fb 电机当前反馈数据。
 *           Current motor feedback data.
 * @param cmd 待下发的电机控制命令。
 *            Motor control command to issue.
 * @param pid_ang 角度环 PID 控制器引用（异常时复位）。
 *                Angle-loop PID controller reference (reset on disable/fault).
 * @param pid_vel 速度环 PID 控制器引用（异常时复位）。
 *                Velocity-loop PID controller reference (reset on disable/fault).
 */
inline void DriveDMMotorCmd(Motor& motor, const Motor::Feedback& fb,
                            const Motor::MotorCmd& cmd, LibXR::PID<float>& pid_ang,
                            LibXR::PID<float>& pid_vel)
{
  if (fb.temp > 90.0f)
  {
    pid_ang.Reset();
    pid_vel.Reset();
    motor.Disable();
    return;
  }
  if (fb.state == 0U)
  {
    pid_ang.Reset();
    pid_vel.Reset();
    motor.Enable();
  }
  else if (fb.state != 1U)
  {
    pid_ang.Reset();
    pid_vel.Reset();
    motor.ClearError();
  }
  else
  {
    motor.Control(cmd);
  }
}
}  // namespace HelmInfantry
