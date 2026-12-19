#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 2026 半舵缩头步兵上板控制模块：GM6020 Pitch + DM4310 Neck 机械互锁 + 3x VESC 摩擦轮 + FDCAN3 1kHz 状态同步 / Upper board controller for Half-Helm infantry
depends:
- QDU-Robomaster/Motor@same-or-dev
- QDU-Robomaster/CMD@same-or-dev
- QDU-Robomaster/Referee@same-or-dev
- SCNU-Vanguard/VescMotor@same-or-dev
- SCNU-Vanguard/NeckGimbal@same-or-dev
=== END MANIFEST === */
// clang-format on

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "CMD.hpp"
#include "GimbalMbc.hpp"
#include "HelmProtocol.hpp"
#include "Motor.hpp"
#include "RefereeTypes.hpp"
#include "VescMotor.hpp"
#include "event.hpp"
#include "libxr_def.hpp"
#include "libxr_time.hpp"
#include "message.hpp"
#include "mutex.hpp"
#include "pid.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

#ifdef ENABLE_GIMBAL_DEBUG
#include "gimbal_debug.hpp"
#endif

/**
 * @brief 2026 半舵缩头步兵上板参数配置结构体。
 *        Upper-board configuration parameters for the 2026 Half-Helm infantry.
 */
struct HalfHelmHeadParam
{
  // Pitch GM6020 (IMU 串级) / Pitch GM6020 IMU cascade PID
  LibXR::PID<float>::Param pid_pit_angle = {
      1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 10.0f, false};  ///< Pitch 角度环 PID Pitch angle PID
  LibXR::PID<float>::Param pid_pit_omega = {
      1.0f, 0.35f, 1.0f, 0.0f,
      0.3f, 0.9f,  false};  ///< Pitch 角速度内环 PID Pitch rate PID

  // Neck DM4310 (关节角串级纯力矩) / Neck DM4310 joint PID & mode
  LibXR::PID<float>::Param pid_neck_angle = {
      1.0f, 12.0f, 0.0f, 0.0f, 0.0f, 10.0f, false};  ///< 颈部角度环 PID Neck angle PID
  LibXR::PID<float>::Param pid_neck_omega = {
      1.0f, 3.0f, 20.0f, 0.0f, 0.1f, 4.0f, false};  ///< 颈部速度内环 PID Neck rate PID
  float neck_mit_kp = 0.0f;                         ///< 颈部 MIT 刚度 Neck MIT kp
  float neck_mit_kd = 0.0f;                         ///< 颈部 MIT 阻尼 Neck MIT kd
  bool neck_use_pos_mode =
      true;  ///< 是否使用达妙位置速度模式（true: POS_MODE 0x100+id；false: MIT
             ///< 串级）Whether to use DM position-velocity mode vs MIT cascade

  // Pitch 与 Neck 限位/缩头互锁参数 / Limits & retraction interlock
  float pit_zero = 0.0f;         ///< Pitch 编码器机械零点 (rad) Pitch encoder zero offset
  float pit_min_angle = -0.50f;  ///< IMU 俯仰下限 (rad) IMU pitch lower bound
  float pit_max_angle = 0.18f;   ///< IMU 俯仰上限 (rad) IMU pitch upper bound
  float pit_joint_min = -1.20f;  ///< Pitch 关节软限位下限 (rad) Joint pitch lower limit
  float pit_joint_max = 1.20f;   ///< Pitch 关节软限位上限 (rad) Joint pitch upper limit
  float pit_lay_safe_angle =
      0.0f;  ///< 缩头前 Pitch 安全姿态角 (rad) Safe pitch pose for stowing
  float pit_lay_tol = 0.06f;  ///< Pitch 收回允许误差 (rad) Pitch stow tolerance
  float pit_gravity_ff =
      0.0f;  ///< Pitch 重力前馈归一化偏置 [-0.5, 0.5] Pitch gravity bias feedforward

  float neck_stand_pos = 0.0f;   ///< Neck 抬头目标位置 (rad) Neck standing position
  float neck_lay_pos = 1.10f;    ///< Neck 缩头目标位置 (rad) Neck stowed position
  float neck_done_tol = 0.05f;   ///< Neck 到位允许误差 (rad) Neck arrival tolerance
  float neck_ramp_rate = 1.88f;  ///< Neck 斜坡速率 (rad/s) Neck ramp rate
  uint32_t interlock_timeout_ms =
      3000U;  ///< 缩头互锁超时阈值 (ms) Interlock timeout (ms)

  float yaw_shrink_zero =
      0.391506672f;           ///< 缩头前大 Yaw 对齐电机参考角 (rad) Yaw alignment target
  float yaw_lay_tol = 0.12f;  ///< 缩头前 Yaw 对齐误差 (rad) Yaw alignment tolerance
  bool check_yaw_align_on_lay =
      true;  ///< 缩头前是否强制检查 Yaw 对齐 Enforce yaw alignment check before stowing

  // 速率与极性 / Rates & polarities
  float manual_yaw_rate = 3.0f;      ///< 手动 Yaw 速率 (rad/s) Manual yaw rate
  float manual_pit_rate = 1.5f;      ///< 手动 Pitch 速率 (rad/s) Manual pitch rate
  float ai_yaw_rate = 6.0f;          ///< 自瞄 Yaw 速率限幅 (rad/s) AI yaw slew limit
  float ai_pit_rate = 3.0f;          ///< 自瞄 Pitch 速率限幅 (rad/s) AI pitch slew limit
  float ai_yaw_safe_gate = 1.5708f;  ///< 自瞄偏角安全门限 (rad) AI yaw safety gate
  float ai_ff_omega_limit = 8.0f;    ///< 自瞄前馈角速度上限 (rad/s) AI velocity FF clamp
  float ai_ff_accel_limit = 80.0f;   ///< 自瞄前馈角加速度上限 (rad/s^2) AI accel FF clamp
  bool pit_imu_reverse = false;      ///< Pitch IMU 极性取反 Reverse pitch IMU polarity
  bool yaw_imu_reverse = false;      ///< Yaw IMU 极性取反 Reverse yaw IMU polarity

  // 底盘遥控映射上限 / Remote chassis scaling bounds
  float max_vx_mps = 3.0f;   ///< X 轴最大期望速度 (m/s) Max X speed (m/s)
  float max_vy_mps = 3.0f;   ///< Y 轴最大期望速度 (m/s) Max Y speed (m/s)
  float max_vw_rads = 5.0f;  ///< W 轴最大期望角速度 (rad/s) Max Z omega (rad/s)

  // 摩擦轮与供弹 / Friction wheels & feeder rate
  float fric_target_rpm = 8000.0f;  ///< 3x VESC 目标转速 (RPM) Target VESC RPM
  float fric_rpm_tol = 1200.0f;     ///< 摩擦轮就绪误差窗口 (RPM) Ready speed tolerance
  uint32_t fric_ready_ms = 300U;    ///< 稳态维持就绪时间 (ms) Spin-up dwell time (ms)
  float feed_rate_hz = 10.0f;       ///< 下传射频 (Hz) Target fire frequency (Hz)

  // 超时 / Link & IMU timeouts
  uint32_t imu_timeout_ms = 20U;          ///< IMU 话题保鲜超时 (ms) IMU freshness timeout
  uint32_t base_status_timeout_ms = 50U;  ///< 下板状态反馈超时 (ms) Base status timeout

  // Topic 名称 / Topic names
  const char* gimbal_cmd_topic = "gimbal_cmd";    ///< 云台控制输入话题 Gimbal cmd input
  const char* chassis_cmd_topic = "chassis_cmd";  ///< 底盘遥控输入话题 Chassis cmd input
  const char* launcher_cmd_topic =
      "launcher_cmd";  ///< 发射扳机输入话题 Launcher cmd input
  const char* gimbal_euler_topic = "gimbal_euler";  ///< 欧拉角输入话题 IMU Euler input
  const char* gimbal_gyro_topic = "gimbal_gyro";    ///< 角速度输入话题 IMU gyro input
  const char* ctrl_sync_topic = "helm_ctrl_sync";  ///< 跨板同步输出话题 Upper->Lower sync
  const char* base_status_topic =
      "helm_base_status";  ///< 下板状态输入话题 Lower->Upper status
  const char* pit_angle_topic =
      "pitchmotor_angle";  ///< Pitch 关节角发布话题 Pitch angle output
  const char* bullet_count_topic =
      "launcher_bullet_count";  ///< 发弹统计转发话题 Bullet count forward
  const char* robot_game_ref_topic =
      "robot_game_ref";  ///< 裁判状态转发话题 Referee status forward

  uint32_t task_stack_depth = 2048U;  ///< 主环线程栈大小 Main thread stack depth
  LibXR::Thread::Priority thread_priority =
      LibXR::Thread::Priority::HIGH;  ///< 主环线程优先级 Thread priority

  float pit_lc = 0.0f;     ///< Pitch 重力矩等效臂系数 (N·m) Pitch gravity coeff
  float pit_theta = 0.0f;  ///< Pitch 重力相位角 (rad) Pitch gravity phase angle
  GimbalMbc::Param mbc{};  ///< 动量观察器动力学补偿参数 MBC dynamics parameters
};

/**
 * @brief 2026 半舵缩头步兵上板控制器：实现 1 kHz Pitch/Neck 闭环与互锁状态机、
 *        200 Hz 三路 VESC 摩擦轮监控及 1 kHz 跨板控制同步帧发布。
 *        Upper-board controller for the 2026 Half-Helm infantry:
 *        - 1 kHz Pitch/Neck closed-loop & interlock state machine
 *        - 200 Hz (5 ms) 3x VESC friction-wheel supervisor
 *        - 1 kHz HelmCtrlSync snapshot TX over SharedTopicFDCAN
 */
class HalfHelmHead
{
 public:
  /**
   * @brief 供 EventBinder 绑定的统一上板模式与透传事件枚举。
   *        Unified upper-board mode and relay event IDs for EventBinder routing.
   */
  enum class Mode : uint32_t
  {
    RELAX = 0U,   ///< 上板急停释放 Disarm upper and relay relax
    ENABLE = 1U,  ///< 使能闭环与机构控制 Arm upper control

    NECK_LAY = 0x10U,    ///< 缩头收拢态 Stow neck pose
    NECK_STAND = 0x11U,  ///< 抬头作战态 Extend neck pose

    CHASSIS_RELAX = 0x20U,        ///< 请求底盘释放 Request chassis relax
    CHASSIS_FOLLOW = 0x21U,       ///< 请求底盘跟随 Request chassis follow
    CHASSIS_INDEPENDENT = 0x22U,  ///< 请求底盘独立控制 Request chassis independent
    CHASSIS_ROTOR = 0x23U,        ///< 请求底盘小陀螺 Request chassis gyro spin

    SHOOT_STOP = 0x30U,   ///< 摩擦轮与供弹停止 Disarm launcher
    SHOOT_READY = 0x31U,  ///< 开启摩擦轮待发 Arm friction wheels
    SHOOT_FIRE = 0x32U,   ///< 强制连续击发 Continuous fire command

    CLIMB_OFF = 0x40U,   ///< 退出爬坡互锁 Disable climb interlock
    CLIMB_ON = 0x41U,    ///< 进入爬坡互锁释放头部 Enable climb interlock
    UI_REFRESH = 0x42U,  ///< 触发一次性 UI 刷新脉冲 Trigger one-shot UI refresh
  };

  using Param = HalfHelmHeadParam;  ///< 参数结构体类型别名 Parameter struct type alias

  /**
   * @brief 构造 HalfHelmHead，初始化控制器与 Topic，注册事件回调并启动 1 kHz 控制线程。
   *        Construct HalfHelmHead, initialize controllers and Topics, register event
   *        callbacks, and start the 1 kHz control thread.
   *
   * @param motor_pit Pitch 轴 GM6020 电机引用。
   *                  Reference to the Pitch GM6020 motor.
   * @param motor_neck 颈部伸缩 DM4310 电机引用。
   *                   Reference to the Neck DM4310 motor.
   * @param fric_0 摩擦轮 0 号 VESC 电调电机引用。
   *               Reference to friction-wheel VESC motor 0.
   * @param fric_1 摩擦轮 1 号 VESC 电调电机引用。
   *               Reference to friction-wheel VESC motor 1.
   * @param fric_2 摩擦轮 2 号 VESC 电调电机引用。
   *               Reference to friction-wheel VESC motor 2.
   * @param cmd CMD 控制命令中枢引用。
   *            Reference to the CMD control command hub.
   * @param param 上板配置参数，默认使用 HalfHelmHeadParam 默认值。
   *              Upper-board configuration parameters; defaults to HalfHelmHeadParam{}.
   */
  HalfHelmHead(Motor& motor_pit, Motor& motor_neck, VescMotor& fric_0, VescMotor& fric_1,
               VescMotor& fric_2, CMD& cmd, const Param& param = {})
      : motor_pit_(motor_pit),
        motor_neck_(motor_neck),
        frics_{&fric_0, &fric_1, &fric_2},
        cmd_(cmd),
        param_(param),
        pid_pit_angle_(param.pid_pit_angle),
        pid_pit_omega_(param.pid_pit_omega),
        pid_neck_angle_(param.pid_neck_angle),
        pid_neck_omega_(param.pid_neck_omega),
        mbc_(param.mbc),
        mbc_pit_valid_(param.mbc.enable_pit && GimbalMbc::Valid(param.mbc)),
        topic_ctrl_sync_(
            LibXR::Topic::CreateTopic<HelmInfantry::HelmCtrlSync>(param.ctrl_sync_topic)),
        topic_base_status_(LibXR::Topic::CreateTopic<HelmInfantry::HelmBaseStatus>(
            param.base_status_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_bullet_count_(
            LibXR::Topic::CreateTopic<uint16_t>(param.bullet_count_topic)),
        topic_robot_game_ref_(
            LibXR::Topic::CreateTopic<RefereeTypes::RobotGameRefereePack>(
                param.robot_game_ref_topic))
  {
    /**
     * @brief 遥控失联/重连边沿安全复位回调，强制上板、底盘与发射机构进入释放状态。
     *        RC lost/start-control edge callback that resets upper, chassis, and
     *        launcher states to safe defaults.
     */
    auto lost_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, HalfHelmHead* self, uint32_t)
        {
          UNUSED(in_isr);
          self->SetMode(Mode::RELAX);
          self->SetMode(Mode::CHASSIS_RELAX);
          self->SetMode(Mode::SHOOT_STOP);
        },
        this);

    /**
     * @brief 上板模式与指令透传事件回调，将事件 ID 路由至 SetMode()。
     *        Mode and relay event callback that dispatches the event ID to SetMode().
     */
    auto mode_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, HalfHelmHead* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          self->SetMode(static_cast<Mode>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_cb);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, lost_cb);

    for (uint32_t id :
         {static_cast<uint32_t>(Mode::RELAX), static_cast<uint32_t>(Mode::ENABLE),
          static_cast<uint32_t>(Mode::NECK_LAY), static_cast<uint32_t>(Mode::NECK_STAND),
          static_cast<uint32_t>(Mode::CHASSIS_RELAX),
          static_cast<uint32_t>(Mode::CHASSIS_FOLLOW),
          static_cast<uint32_t>(Mode::CHASSIS_INDEPENDENT),
          static_cast<uint32_t>(Mode::CHASSIS_ROTOR),
          static_cast<uint32_t>(Mode::SHOOT_STOP),
          static_cast<uint32_t>(Mode::SHOOT_READY),
          static_cast<uint32_t>(Mode::SHOOT_FIRE), static_cast<uint32_t>(Mode::CLIMB_OFF),
          static_cast<uint32_t>(Mode::CLIMB_ON), static_cast<uint32_t>(Mode::UI_REFRESH)})
    {
      head_event_.Register(id, mode_cb);
    }

    thread_.Create(this, ThreadFunc, "half_helm_head", param_.task_stack_depth,
                   param_.thread_priority);
  }

  /**
   * @brief 禁止拷贝构造。
   *        Disable copy construction.
   */
  HalfHelmHead(const HalfHelmHead&) = delete;

  /**
   * @brief 禁止拷贝赋值。
   *        Disable copy assignment.
   */
  HalfHelmHead& operator=(const HalfHelmHead&) = delete;

  /**
   * @brief 获取上板事件对象引用，供 EventBinder 绑定遥控指令事件。
   *        Get the upper-board event object reference for EventBinder input routing.
   *
   * @return 事件对象引用。
   *         Reference to the LibXR::Event object.
   */
  LibXR::Event& GetEvent() { return head_event_; }

  /**
   * @brief 设置半舵上板、底盘继电器或发射工作模式（线程安全）。
   *        Set upper-board, chassis relay, or launcher mode (mutex-protected).
   *
   * @param mode 目标模式事件枚举。
   *             Target Mode enum value.
   */
  void SetMode(Mode mode)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    switch (mode)
    {
      case Mode::RELAX:
        // 急停释放：失能上板闭环并撤回发射请求，PublishCtrlSync 同步将底盘置为 RELAX
        // Emergency disarm: disable upper loop and clear shoot_req_ to STOP
        enabled_ = false;
        shoot_req_ = HelmInfantry::ShootCmd::STOP;
        break;
      case Mode::ENABLE:
        // 请求使能上板闭环；实际激活仍受爬坡互锁、IMU 保鲜与电机在线门控
        // Arm upper control; RunLoop still gates activation on climb, IMU, and motors
        enabled_ = true;
        break;
      case Mode::NECK_LAY:
        // 仅在姿态变化时置位边沿标志，触发缩头互锁规划
        // Latch edge only on pose change to trigger retract interlock planning
        if (neck_cmd_ != HelmInfantry::NeckCmd::LAY)
        {
          neck_cmd_ = HelmInfantry::NeckCmd::LAY;
          neck_cmd_changed_ = true;
        }
        break;
      case Mode::NECK_STAND:
        // 仅在姿态变化时置位边沿标志，触发抬头伸出规划
        // Latch edge only on pose change to trigger stand/extend planning
        if (neck_cmd_ != HelmInfantry::NeckCmd::STAND)
        {
          neck_cmd_ = HelmInfantry::NeckCmd::STAND;
          neck_cmd_changed_ = true;
        }
        break;
      case Mode::CHASSIS_RELAX:
        // 底盘模式不在上板执行，写入 HelmCtrlSync 透传给下板 HalfHelmBase
        // Chassis modes are relayed to HalfHelmBase via HelmCtrlSync
        chassis_mode_ = HelmInfantry::ChassisMode::RELAX;
        break;
      case Mode::CHASSIS_FOLLOW:
        chassis_mode_ = HelmInfantry::ChassisMode::FOLLOW;
        break;
      case Mode::CHASSIS_INDEPENDENT:
        chassis_mode_ = HelmInfantry::ChassisMode::INDEPENDENT;
        break;
      case Mode::CHASSIS_ROTOR:
        chassis_mode_ = HelmInfantry::ChassisMode::ROTOR;
        break;
      case Mode::SHOOT_STOP:
        // 停转摩擦轮并禁止拨弹
        // Stop friction wheels and disarm feeder
        shoot_req_ = HelmInfantry::ShootCmd::STOP;
        break;
      case Mode::SHOOT_READY:
        // 起转摩擦轮预热，实际击发由 launcher_cmd_.isfire 升级为 FIRE
        // Spin up friction wheels; trigger pull promotes READY -> FIRE
        shoot_req_ = HelmInfantry::ShootCmd::READY;
        break;
      case Mode::SHOOT_FIRE:
        // 强制连续击发请求，仍须经过抬头安全窗、摩擦轮就绪与自瞄门控
        // Continuous fire request; still gated by neck/friction/AI safety checks
        shoot_req_ = HelmInfantry::ShootCmd::FIRE;
        break;
      case Mode::CLIMB_OFF:
        // 退出爬坡互锁，恢复上板闭环激活资格
        // Clear climb interlock so upper-board loop can re-activate
        climb_active_ = false;
        break;
      case Mode::CLIMB_ON:
        // 激活爬坡互锁：强制 system_active 为 false 以释放 Pitch 与 Neck 电机
        // Enable climb interlock: forces system_active false to relax Pitch and Neck
        climb_active_ = true;
        break;
      case Mode::UI_REFRESH:
        // 单周期 UI 刷新脉冲，在 RunLoop 中读取并清零后置位 FLAG_UI_REFRESH
        // One-shot UI refresh pulse, consumed by RunLoop into FLAG_UI_REFRESH
        ui_refresh_pulse_ = true;
        break;
    }
  }

  /**
   * @brief 监控周期空钩子，满足通用模块生命周期接口。
   *        Periodic monitor hook (no-op) satisfying the common module lifecycle
   *        interface.
   */
  void OnMonitor() {}

 private:
  /**
   * @brief 主控制循环内部运行状态结构体。
   *        Internal runtime state of the main control loop.
   */
  struct LoopState
  {
    uint8_t head_boot_id = 1U;  ///< 本次上电会话随机 ID Boot session ID
    LibXR::MicrosecondTimestamp last_step_us =
        0U;  ///< 上次步进时间戳 (us) Last step timestamp (us)
    LibXR::MicrosecondTimestamp last_euler_us =
        0U;  ///< 上次欧拉角更新时间戳 (us) Last Euler timestamp (us)
    LibXR::MicrosecondTimestamp last_gyro_us =
        0U;  ///< 上次角速度更新时间戳 (us) Last gyro timestamp (us)
    LibXR::MicrosecondTimestamp last_base_us =
        0U;  ///< 上次下板状态时间戳 (us) Last base status timestamp (us)
    LibXR::MillisecondTimestamp interlock_start_ms =
        0U;  ///< 机构互锁起始时间戳 (ms) Interlock start timestamp (ms)

    bool has_euler =
        false;  ///< 是否已收到有效欧拉角 Whether valid Euler data was received
    bool has_gyro = false;  ///< 是否已收到有效角速度 Whether valid gyro data was received
    bool has_base =
        false;  ///< 是否已收到有效下板状态 Whether valid base status was received
    uint16_t last_base_seq =
        0U;  ///< 上次接收的下板状态序号 Last received base status sequence
    uint8_t last_base_boot_id = 0U;  ///< 上次接收的下板启动 ID Last received base boot ID

    bool was_enabled = false;  ///< 上一周期是否处于使能态 Whether active in previous tick
    bool was_ai =
        false;  ///< 上一周期是否处于自瞄态 Whether AI aim was active in previous tick
    bool was_lay = false;  ///< 上一周期是否处于缩头请求态 Whether stow was requested in
                           ///< previous tick
    bool lay_retract_latched =
        false;  ///< 缩头机构回拉互锁锁存标志 Latch flag for neck retraction interlock
    bool fric_ready = false;  ///< 摩擦轮转速就绪标志 Whether friction wheels are at speed
    uint32_t slow_div = 0U;   ///< 慢环分频计数器 Slow-loop divider counter
    uint16_t sample_seq = 0U;  ///< 发送同步帧单调序号 Outgoing sync sample sequence
  };

  /**
   * @brief 单帧有效控制输出与前馈指令汇总结构体。
   *        Per-tick effective command and feedforward summary.
   */
  struct ActiveFrameCmd
  {
    bool neck_fire_safe = false;  ///< 机构处于安全射角且允许击发 Safe firing pose flag
    HelmInfantry::ShootCmd effective_shoot =
        HelmInfantry::ShootCmd::STOP;  ///< 经门控裁决后的有效发射命令 Effective shoot
                                       ///< command after gating
    bool raw_fire_req = false;         ///< 原始扳机击发请求 Raw trigger request
    float target_pit_dot =
        0.0f;  ///< 目标 Pitch 角速度前馈 (rad/s) Target pitch velocity FF (rad/s)
    float target_pit_ddot =
        0.0f;  ///< 目标 Pitch 角加速度前馈 (rad/s^2) Target pitch accel FF (rad/s^2)
    float target_yaw_dot =
        0.0f;  ///< 目标 Yaw 角速度前馈 (rad/s) Target yaw velocity FF (rad/s)
    float target_yaw_ddot =
        0.0f;  ///< 目标 Yaw 角加速度前馈 (rad/s^2) Target yaw accel FF (rad/s^2)
  };

  /**
   * @brief 将角度规范化到 [-pi, pi] 区间。
   *        Wrap an angle into the [-pi, pi] range.
   *
   * @param angle 输入角度 (rad)。
   *              Input angle (rad).
   * @return 规范化后的角度 (rad)。
   *         Wrapped angle in [-pi, pi] (rad).
   */
  static float WrapPi(float angle) { return HelmInfantry::WrapPi(angle); }

  /**
   * @brief 计算本周期步长并更新上一周期时间戳，异常步长时回退为 1 ms。
   *        Compute the current control time step and update the previous timestamp,
   *        falling back to 1 ms on invalid intervals.
   *
   * @param now_us 当前微秒时间戳。
   *               Current timestamp in microseconds.
   * @param last_step_us 上次步进时间戳引用，将被更新为 now_us。
   *                     Reference to the previous step timestamp, updated to now_us.
   * @return 有效控制步长 (s)。
   *         Valid control time step (s).
   */
  static float ComputeDt(LibXR::MicrosecondTimestamp now_us,
                         LibXR::MicrosecondTimestamp& last_step_us)
  {
    float dt = (now_us - last_step_us).ToSecondf();
    last_step_us = now_us;
    if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
    {
      return 0.001f;
    }
    return dt;
  }

  /**
   * @brief 静态线程入口函数，转发执行实例主循环 RunLoop()。
   *        Static thread entry point that invokes the instance RunLoop().
   *
   * @param self HalfHelmHead 实例指针。
   *             Pointer to the HalfHelmHead instance.
   */
  static void ThreadFunc(HalfHelmHead* self) { self->RunLoop(); }

  /**
   * @brief 基于当前微秒时间戳派生非零 8 位启动会话 ID。
   *        Derive a non-zero 8-bit boot session ID from the current microsecond clock.
   *
   * @return 非零启动会话 ID（1..255）。
   *         Non-zero boot session ID (1..255).
   */
  static uint8_t DeriveBootId()
  {
    const uint32_t us = static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds());
    const uint8_t id = static_cast<uint8_t>((us ^ (us >> 8) ^ 0x5AU) & 0xFFU);
    return (id == 0U) ? 1U : id;
  }

  /**
   * @brief 复位 Pitch 与 Neck 的角度/角速度 PID 控制器内部状态。
   *        Reset internal states of the Pitch and Neck angle/rate PID controllers.
   */
  void ResetControllers()
  {
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_neck_angle_.Reset();
    pid_neck_omega_.Reset();
  }

  /**
   * @brief 200 Hz 更新三路 VESC 摩擦轮反馈、下发转速指令并判定就绪状态。
   *        Update 3x VESC friction-wheel feedback at 200 Hz, command target RPM, and
   *        evaluate spin-up readiness.
   *
   * @param allow_spin 是否允许摩擦轮起转。
   *                   Whether friction wheels are allowed to spin.
   * @param base_fresh 下板状态链路是否保鲜。
   *                   Whether the lower-board status link is fresh.
   * @param period_ms 调用周期 (ms)，用于累计稳态驻留计时。
   *                  Call period (ms) used to accumulate steady-speed dwell time.
   * @return 三路摩擦轮均在线且稳定达到目标转速窗口时返回 true。
   *         True when all three friction wheels are online and stably within the speed
   *         window.
   */
  bool UpdateFrics(bool allow_spin, bool base_fresh, uint32_t period_ms)
  {
    // 200 Hz (5 ms) 轮询三路 VESC 摩擦轮反馈，任一路离线或未入窗均阻断就绪标志
    // Poll all 3 VESC ESCs at 200 Hz; any offline or out-of-band wheel blocks readiness
    bool all_online = true;
    bool all_at_speed = true;
#ifdef ENABLE_GIMBAL_DEBUG
    bool fric_online[3]{};
#endif
    for (size_t i = 0; i < 3U; ++i)
    {
      const bool ok = (frics_[i]->Update() == LibXR::ErrorCode::OK);
      const float rpm = frics_[i]->GetMechRpm();
#ifdef ENABLE_GIMBAL_DEBUG
      fric_online[i] = ok;
#endif
      if (!ok || !std::isfinite(rpm))
      {
        all_online = false;
      }
      if (!ok || (std::fabs(rpm - param_.fric_target_rpm) > param_.fric_rpm_tol) ||
          (rpm < (param_.fric_target_rpm * 0.5f)))
      {
        all_at_speed = false;
      }
    }
#ifdef ENABLE_GIMBAL_DEBUG
    GimbalDebug::CaptureFricOnline(fric_online);
#endif

    // 停转、失能或下板断链时发送 0 mA 自由滑行指令（区别于 0 RPM 主动制动）
    // Send 0 mA Relax() for freewheel coasting when disarmed or base link is stale
    if (!allow_spin || !base_fresh)
    {
      for (size_t i = 0; i < 3U; ++i)
      {
        static_cast<void>(frics_[i]->Relax());
      }
      fric_ready_acc_ms_ = 0U;
      return false;
    }

    // 允许起转时以目标机械转速驱动三路 VESC
    // Command target RPM on all 3 VESC ESCs while spin is allowed
    for (size_t i = 0; i < 3U; ++i)
    {
      frics_[i]->SetTargetRpm(param_.fric_target_rpm);
      static_cast<void>(frics_[i]->Send());
    }

    // 任一路失联或转速跌出容差窗口即清零稳态驻留计时
    // Reset dwell timer whenever any ESC drops offline or outside the speed window
    if (!all_online || !all_at_speed)
    {
      fric_ready_acc_ms_ = 0U;
      return false;
    }

    // 连续满足转速条件累计达到 fric_ready_ms 后置位就绪
    // Require steady speed for fric_ready_ms before asserting fric_ready
    if (fric_ready_acc_ms_ < param_.fric_ready_ms)
    {
      fric_ready_acc_ms_ += period_ms;
    }
    return fric_ready_acc_ms_ >= param_.fric_ready_ms;
  }

  /**
   * @brief 轮询所有异步订阅 Topic，更新指令、IMU 姿态角速度及下板状态与裁判转发。
   *        Poll all asynchronous Topic subscribers to update commands, IMU data, and
   *        lower-board status / referee relay topics.
   *
   * @param now_us 当前微秒时间戳。
   *               Current timestamp in microseconds.
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   * @param gimbal_cmd_sub 云台指令异步订阅器。
   *                       Asynchronous subscriber for gimbal commands.
   * @param chassis_cmd_sub 底盘指令异步订阅器。
   *                        Asynchronous subscriber for chassis commands.
   * @param launcher_cmd_sub 发射指令异步订阅器。
   *                         Asynchronous subscriber for launcher commands.
   * @param euler_sub IMU 欧拉角异步订阅器。
   *                  Asynchronous subscriber for IMU Euler angles.
   * @param gyro_sub IMU 角速度异步订阅器。
   *                 Asynchronous subscriber for IMU angular velocity.
   * @param base_sub 下板状态异步订阅器。
   *                 Asynchronous subscriber for lower-board status.
   */
  void PollInputs(LibXR::MicrosecondTimestamp now_us, LoopState& state,
                  LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD>& gimbal_cmd_sub,
                  LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD>& chassis_cmd_sub,
                  LibXR::Topic::ASyncSubscriber<CMD::LauncherCMD>& launcher_cmd_sub,
                  LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>>& euler_sub,
                  LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>>& gyro_sub,
                  LibXR::Topic::ASyncSubscriber<HelmInfantry::HelmBaseStatus>& base_sub)
  {
    if (gimbal_cmd_sub.Available())
    {
      gimbal_cmd_ = gimbal_cmd_sub.GetData();
      gimbal_cmd_sub.StartWaiting();
    }
    if (chassis_cmd_sub.Available())
    {
      chassis_cmd_ = chassis_cmd_sub.GetData();
      chassis_cmd_sub.StartWaiting();
    }
    if (launcher_cmd_sub.Available())
    {
      launcher_cmd_ = launcher_cmd_sub.GetData();
      launcher_cmd_sub.StartWaiting();
    }
    if (euler_sub.Available())
    {
      euler_ = euler_sub.GetData();
      if (std::isfinite(euler_.Yaw()) && std::isfinite(euler_.Pitch()) &&
          std::isfinite(euler_.Roll()))
      {
        state.has_euler = true;
        state.last_euler_us = now_us;
      }
      euler_sub.StartWaiting();
    }
    if (gyro_sub.Available())
    {
      gyro_ = gyro_sub.GetData();
      if (std::isfinite(gyro_.x()) && std::isfinite(gyro_.y()) &&
          std::isfinite(gyro_.z()))
      {
        state.has_gyro = true;
        state.last_gyro_us = now_us;
      }
      gyro_sub.StartWaiting();
    }
    if (base_sub.Available())
    {
      const auto incoming = base_sub.GetData();
      base_sub.StartWaiting();
      if ((incoming.proto_ver == HelmInfantry::PROTO_VERSION) &&
          (incoming.base_boot_id != 0U) && std::isfinite(incoming.yaw_motor_pos_rad) &&
          std::isfinite(incoming.heat_reserve))
      {
        if ((incoming.base_boot_id != state.last_base_boot_id) ||
            (incoming.status_seq != state.last_base_seq))
        {
          state.last_base_boot_id = incoming.base_boot_id;
          state.last_base_seq = incoming.status_seq;
          base_status_ = incoming;
          state.has_base = true;
          state.last_base_us = now_us;
          uint16_t bullet_cnt = base_status_.bullet_count;
          topic_bullet_count_.Publish(bullet_cnt, now_us);
          if ((base_status_.flags & HelmInfantry::HelmBaseStatus::FLAG_REF_ONLINE) != 0U)
          {
            RefereeTypes::RobotGameRefereePack rg{};
            rg.robot_status.robot_id = base_status_.robot_id;
            rg.game_status.game_progress = base_status_.game_progress;
            rg.launcher_data.bullet_speed = base_status_.bullet_speed;
            rg.shot_seq = base_status_.shot_seq;
            topic_robot_game_ref_.Publish(rg, now_us);
          }
        }
      }
    }
  }

  /**
   * @brief 系统未激活（失能或爬坡互锁）时释放上板电机并复位控制器、目标角与状态标志。
   *        Relax upper-board motors and reset controllers, targets, and state flags while
   *        inactive (disabled or climb-interlocked).
   *
   * @param imu_valid 当前 IMU 数据是否有效。
   *                  Whether current IMU data is valid.
   * @param ins_pit 实测 IMU Pitch 角 (rad)。
   *                Measured IMU pitch angle (rad).
   * @param ins_pit_gyro 实测 IMU Pitch 角速度 (rad/s)。
   *                     Measured IMU pitch angular rate (rad/s).
   * @param ins_yaw 实测 IMU Yaw 角 (rad)。
   *                Measured IMU yaw angle (rad).
   * @param ins_yaw_gyro 实测 IMU Yaw 角速度 (rad/s)。
   *                     Measured IMU yaw angular rate (rad/s).
   * @param neck_pos 当前 Neck 关节位置 (rad)。
   *                 Current neck joint position (rad).
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   */
  void StepInactiveState(bool imu_valid, float ins_pit, float ins_pit_gyro, float ins_yaw,
                         float ins_yaw_gyro, float neck_pos, LoopState& state)
  {
    // 未激活（RELAX、爬坡互锁、IMU 失效或电机离线）：释放 Pitch/Neck
    // 并锁存当前实际姿态，防止切回使能时跳变 Inactive (RELAX, climb interlock, stale IMU,
    // or offline motor): relax outputs and track current IMU/joint states for bumpless
    // re-enable
    motor_pit_.Relax();
#ifdef ENABLE_GIMBAL_DEBUG
    GimbalDebug::CapturePitchControl(0.0f, 0.0f, 0.0f, 0.0f);
#endif
    motor_neck_.Relax();
    ResetControllers();
    mbc_.Reset(imu_valid ? ins_pit : 0.0f, imu_valid ? ins_pit_gyro : 0.0f,
               imu_valid ? ins_yaw_gyro : 0.0f);
    target_yaw_ = imu_valid ? ins_yaw : 0.0f;
    target_pit_ = imu_valid ? ins_pit : 0.0f;
    neck_ramp_val_ = std::isfinite(neck_pos) ? neck_pos : 0.0f;
    state.was_enabled = false;
    state.was_ai = false;
    state.was_lay = false;
    state.lay_retract_latched = false;
  }

  /**
   * @brief 系统激活时执行 1 kHz Pitch/Neck 闭环控制、缩头互锁规划及发射意愿裁决。
   *        Execute 1 kHz Pitch/Neck closed-loop control, retraction interlock planning,
   *        and firing-intent arbitration while active.
   *
   * @param dt 控制周期步长 (s)。
   *           Control step period (s).
   * @param now_ms 当前毫秒时间戳。
   *               Current timestamp in milliseconds.
   * @param req_neck 请求的颈部目标状态（抬头/缩头）。
   *                 Requested neck pose (STAND/LAY).
   * @param neck_edge 本周期是否发生颈部模式切换边沿。
   *                  Whether a neck mode transition edge occurred this tick.
   * @param req_shoot 请求的发射档位。
   *                  Requested shoot command level.
   * @param base_fresh 下板状态链路是否保鲜。
   *                   Whether the lower-board status link is fresh.
   * @param yaw_online 下板 Yaw 电机是否健康在线。
   *                   Whether the lower-board Yaw motor is healthy and online.
   * @param yaw_lock_rel 是否锁存大 Yaw 相对零位模式。
   *                     Whether Yaw relative-zero lock mode is active.
   * @param ins_yaw 实测 IMU Yaw 角 (rad)。
   *                Measured IMU yaw angle (rad).
   * @param ins_pit 实测 IMU Pitch 角 (rad)。
   *                Measured IMU pitch angle (rad).
   * @param ins_yaw_gyro 实测 IMU Yaw 角速度 (rad/s)。
   *                     Measured IMU yaw angular rate (rad/s).
   * @param ins_pit_gyro 实测 IMU Pitch 角速度 (rad/s)。
   *                     Measured IMU pitch angular rate (rad/s).
   * @param pit_joint_rel 相对机械零点的 Pitch 关节角 (rad)。
   *                      Pitch joint angle relative to mechanical zero (rad).
   * @param fb_neck 颈部电机当前反馈。
   *                Current neck motor feedback.
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   * @param out 输出的本帧有效指令与前馈数据。
   *            Output per-frame effective command and feedforward values.
   */
  void StepActiveControl(float dt, LibXR::MillisecondTimestamp now_ms,
                         HelmInfantry::NeckCmd req_neck, bool neck_edge,
                         HelmInfantry::ShootCmd req_shoot, bool base_fresh,
                         bool yaw_online, bool yaw_lock_rel, float ins_yaw, float ins_pit,
                         float ins_yaw_gyro, float ins_pit_gyro, float pit_joint_rel,
                         const Motor::Feedback& fb_neck, LoopState& state,
                         ActiveFrameCmd& out)
  {
    // 首次使能或从 RELAX/爬坡互锁恢复：以当前姿态与关节位置初始化设定点并复位 PID/MBC ESO
    // On activation edge: snap setpoints to live feedback and reset PID + MBC ESO states
    if (!state.was_enabled)
    {
      target_yaw_ = ins_yaw;
      target_pit_ = ins_pit;
      neck_ramp_val_ = fb_neck.position;
      state.interlock_start_ms = now_ms;
      ResetControllers();
      mbc_.Reset(ins_pit, ins_pit_gyro, ins_yaw_gyro);
      state.was_enabled = true;
    }
    if (neck_edge)
    {
      state.interlock_start_ms = now_ms;
    }

    // 仅在自动模式、上位机云台在线且处于抬头作战态时启用自瞄路径；手/自瞄切换沿对齐当前姿态
    // Enable AI path only in CMD_AUTO_CTRL with AI gimbal online and NECK_STAND; snap on
    // manual<->AI transitions
    const bool ai_active = (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
                           cmd_.GetAIGimbalStatus() &&
                           (req_neck == HelmInfantry::NeckCmd::STAND);
    if (ai_active != state.was_ai)
    {
      target_yaw_ = ins_yaw;
      target_pit_ = ins_pit;
      state.was_ai = ai_active;
    }

    // 头部安全射角门控：要求抬头到位、Pitch 同时处于 IMU 与关节软限位内、且下板 Yaw
    // 电机在线 Safe firing window: neck stood up, pitch inside both IMU and joint
    // windows, and base Yaw online
    const bool neck_at_stand =
        std::fabs(fb_neck.position - param_.neck_stand_pos) <= param_.neck_done_tol;
    const bool pit_in_imu_window =
        (ins_pit >= param_.pit_min_angle) && (ins_pit <= param_.pit_max_angle);
    const bool pit_in_joint_window = (pit_joint_rel >= param_.pit_joint_min) &&
                                     (pit_joint_rel <= param_.pit_joint_max);
    out.neck_fire_safe = (req_neck == HelmInfantry::NeckCmd::STAND) && neck_at_stand &&
                         pit_in_imu_window && pit_in_joint_window && yaw_online;

    // Yaw/Pitch 目标规划与前馈提取
    // Target trajectory & feedforward generation for Yaw/Pitch
    bool aim_target_accepted = false;
    if (req_neck == HelmInfantry::NeckCmd::STAND)
    {
      state.was_lay = false;
      state.lay_retract_latched = false;
      if (ai_active)
      {
        // 自瞄路径：按 pit_imu_reverse/yaw_imu_reverse
        // 对齐极性，检查偏角安全门限后做斜率限幅与前馈限幅 AI path: apply IMU polarity
        // flags, gate yaw error by ai_yaw_safe_gate, slew-limit setpoints, and clamp
        // velocity/acceleration feedforward for GimbalMbc
        const float ai_yaw = param_.yaw_imu_reverse ? -gimbal_cmd_.yaw : gimbal_cmd_.yaw;
        const float ai_pit = param_.pit_imu_reverse ? -gimbal_cmd_.pit : gimbal_cmd_.pit;
        if (std::isfinite(ai_yaw) && std::isfinite(ai_pit) &&
            (std::fabs(WrapPi(ai_yaw - ins_yaw)) < param_.ai_yaw_safe_gate))
        {
          aim_target_accepted = true;
          target_yaw_ = WrapPi(target_yaw_ + std::clamp(WrapPi(ai_yaw - target_yaw_),
                                                        -param_.ai_yaw_rate * dt,
                                                        param_.ai_yaw_rate * dt));
          target_pit_ += std::clamp(ai_pit - target_pit_, -param_.ai_pit_rate * dt,
                                    param_.ai_pit_rate * dt);

          const float raw_yd =
              param_.yaw_imu_reverse ? -gimbal_cmd_.yaw_dot : gimbal_cmd_.yaw_dot;
          const float raw_ydd =
              param_.yaw_imu_reverse ? -gimbal_cmd_.yaw_ddot : gimbal_cmd_.yaw_ddot;
          const float raw_pd =
              param_.pit_imu_reverse ? -gimbal_cmd_.pit_dot : gimbal_cmd_.pit_dot;
          const float raw_pdd =
              param_.pit_imu_reverse ? -gimbal_cmd_.pit_ddot : gimbal_cmd_.pit_ddot;
          if (std::isfinite(raw_yd))
          {
            out.target_yaw_dot =
                std::clamp(raw_yd, -param_.ai_ff_omega_limit, param_.ai_ff_omega_limit);
          }
          if (std::isfinite(raw_ydd))
          {
            out.target_yaw_ddot =
                std::clamp(raw_ydd, -param_.ai_ff_accel_limit, param_.ai_ff_accel_limit);
          }
          if (std::isfinite(raw_pd))
          {
            out.target_pit_dot =
                std::clamp(raw_pd, -param_.ai_ff_omega_limit, param_.ai_ff_omega_limit);
          }
          if (std::isfinite(raw_pdd))
          {
            out.target_pit_ddot =
                std::clamp(raw_pdd, -param_.ai_ff_accel_limit, param_.ai_ff_accel_limit);
          }
        }
        else
        {
          // 自瞄目标无效或超出安全偏角门限：保持当前姿态且维持 aim_target_accepted =
          // false 以阻断击发 Invalid or out-of-gate AI target: hold current pose and keep
          // aim_target_accepted false
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
        }
      }
      else
      {
        // 手动路径：按固定角速率积分遥控杆量（无前馈）
        // Manual path: integrate stick inputs at manual rates (zero feedforward)
        target_yaw_ = WrapPi(target_yaw_ + gimbal_cmd_.yaw * param_.manual_yaw_rate * dt);
        target_pit_ += gimbal_cmd_.pit * param_.manual_pit_rate * dt;
      }
    }
    else  // NECK_LAY: 禁发 -> 锁存世界 Yaw -> Pitch 收回到安全姿态 -> Yaw 对齐 -> Neck
          // 缩回
    {
      // 进入缩头态首周期锁存世界 Yaw，Pitch 目标固定为安全收拢角 pit_lay_safe_angle
      // Latch world yaw on NECK_LAY entry and command Pitch to pit_lay_safe_angle
      if (!state.was_lay)
      {
        target_yaw_ = ins_yaw;
        state.was_lay = true;
      }
      target_pit_ = param_.pit_lay_safe_angle;
    }
    // 当颈部处于缩回深区（FLAG2_YAW_LOCK_REL 置位）时，将世界 Yaw 设定点钉在当前 IMU
    // Yaw，由下板锁相对零位 While retracted (FLAG2_YAW_LOCK_REL active), pin target_yaw_
    // to ins_yaw while lower board locks relative zero
    if (yaw_lock_rel)
    {
      target_yaw_ = ins_yaw;
    }

    // 双重限幅: IMU 姿态限位 + Pitch 关节机械软限位
    target_pit_ = std::clamp(target_pit_, param_.pit_min_angle, param_.pit_max_angle);
    const float max_delta_pos = param_.pit_joint_max - pit_joint_rel;
    const float min_delta_pos = param_.pit_joint_min - pit_joint_rel;
    const float pit_err_clamped =
        std::clamp(target_pit_ - ins_pit, min_delta_pos, max_delta_pos);
    target_pit_ = ins_pit + pit_err_clamped;

    // Neck 互锁斜坡规划：抬头直接斜坡至 neck_stand_pos；缩头须先满足 Pitch
    // 安全角、下板保鲜与 Yaw 对齐后锁存回拉 Neck interlock ramp: STAND ramps directly;
    // LAY requires pitch safe, base fresh, and optional yaw alignment before latching
    // retraction
    UNUSED(state.interlock_start_ms);
    float neck_goal = neck_ramp_val_;
    if (req_neck == HelmInfantry::NeckCmd::STAND)
    {
      state.lay_retract_latched = false;
      neck_goal = param_.neck_stand_pos;
    }
    else
    {
      const bool pit_safe =
          std::fabs(ins_pit - param_.pit_lay_safe_angle) <= param_.pit_lay_tol;
      const bool yaw_aligned =
          !param_.check_yaw_align_on_lay ||
          (yaw_online &&
           (std::fabs(WrapPi(base_status_.yaw_motor_pos_rad - param_.yaw_shrink_zero)) <=
            param_.yaw_lay_tol));
      const bool already_laid =
          (fb_neck.position >= (param_.neck_lay_pos - param_.neck_done_tol));
      if (already_laid)
      {
        // 已在缩头到位区：直接保持缩头目标位置
        // Already inside stowed zone: hold neck_lay_pos directly
        neck_goal = param_.neck_lay_pos;
      }
      else
      {
        // 首次满足 Pitch 安全、Yaw 对齐与下板链路保鲜时锁存缩回许可
        // Latch retraction once pitch-safe, yaw-aligned, and base link are all satisfied
        if (pit_safe && yaw_aligned && base_fresh)
        {
          state.lay_retract_latched = true;
        }
        // 已锁存回拉期间允许 Yaw 随底盘略微偏离，但仍要求 Pitch 安全且下板链路保鲜
        // During latched retraction, keep moving while pitch stays safe and base is fresh
        if (state.lay_retract_latched && pit_safe && base_fresh)
        {
          neck_goal = param_.neck_lay_pos;
        }
        else if (!base_fresh)
        {
          // 下板断链时撤销锁存，避免盲目继续缩回
          // Clear latch if base status link goes stale
          state.lay_retract_latched = false;
        }
      }
    }
    const float neck_step = param_.neck_ramp_rate * dt;
    neck_ramp_val_ += std::clamp(neck_goal - neck_ramp_val_, -neck_step, neck_step);

    // 控制 Pitch GM6020：优先使用 GimbalMbc +
    // ESO（含重力矩与自瞄角速度/角加速度前馈），否则回退串级 PID + 静态重力偏置前馈 Pitch
    // GM6020 control: prefer GimbalMbc + ESO with gravity model and AI Reference
    // feedforward; fallback to cascade PID + static pit_gravity_ff bias
    constexpr float PIT_TORQUE_PER_UNIT_CURRENT_NM = 2.223f;
    float pit_curr = 0.0f;
#ifdef ENABLE_GIMBAL_DEBUG
    float pit_fb_torque_nm = 0.0f;
    float pit_eso_torque_nm = 0.0f;
#endif
    if (mbc_pit_valid_)
    {
      const float gravity = -param_.pit_lc * std::sin(ins_pit + param_.pit_theta);
      GimbalMbc::Reference ref{};
      ref.pit_dot = out.target_pit_dot;
      ref.pit_ddot = out.target_pit_ddot;
      float out_pit = 0.0f;
      float out_yaw_unused = 0.0f;
      mbc_.Step(dt, target_pit_ - ins_pit, 0.0f, ins_pit, ins_pit_gyro, ins_yaw_gyro,
                pit_joint_rel, 0.0f, ref, gravity, out_pit, out_yaw_unused);
      // 将 MBC 输出力矩 (N·m) 按 GM6020 力矩常数换算为 [-1, 1] 归一化电流指令
      // Normalize MBC torque (N·m) to GM6020 [-1, 1] current command
      pit_curr = std::clamp(out_pit / PIT_TORQUE_PER_UNIT_CURRENT_NM, -1.0f, 1.0f);
#ifdef ENABLE_GIMBAL_DEBUG
      const auto& terms = mbc_.GetTerms();
      pit_fb_torque_nm = terms.fb_pit;
      pit_eso_torque_nm = terms.eso_pit;
#endif
    }
    else
    {
      const float pit_omega_sp = pid_pit_angle_.Calculate(target_pit_, ins_pit, dt);
      const float pit_fb_curr = pid_pit_omega_.Calculate(pit_omega_sp, ins_pit_gyro, dt);
      pit_curr = std::clamp(pit_fb_curr + param_.pit_gravity_ff, -1.0f, 1.0f);
#ifdef ENABLE_GIMBAL_DEBUG
      pit_fb_torque_nm = pit_fb_curr * PIT_TORQUE_PER_UNIT_CURRENT_NM;
#endif
    }
    Motor::MotorCmd pit_cmd{};
    pit_cmd.mode = Motor::ControlMode::MODE_CURRENT;
    pit_cmd.velocity = pit_curr;
    motor_pit_.Control(pit_cmd);
#ifdef ENABLE_GIMBAL_DEBUG
    GimbalDebug::CapturePitchControl(target_pit_ - ins_pit, pit_fb_torque_nm,
                                     pit_eso_torque_nm,
                                     pit_curr * PIT_TORQUE_PER_UNIT_CURRENT_NM);
#endif

    // 控制 Neck DM4310：neck_use_pos_mode 为 true 时下发 POS_MODE
    // 位置速度帧，否则运行关节角串级 PID 并以 MIT 纯力矩/阻尼驱动 Neck DM4310 control:
    // MODE_POSITION (POS_MODE) when neck_use_pos_mode is true, else cascade angle/rate
    // PID via MODE_MIT; DriveDMMotorCmd handles enable/fault/over-temp
    Motor::MotorCmd neck_cmd{};
    if (param_.neck_use_pos_mode)
    {
      neck_cmd.mode = Motor::ControlMode::MODE_POSITION;
      neck_cmd.position = neck_ramp_val_;
      neck_cmd.velocity = param_.neck_ramp_rate;
    }
    else
    {
      const float neck_omega_sp =
          pid_neck_angle_.Calculate(neck_ramp_val_, fb_neck.position, dt);
      const float neck_torque =
          pid_neck_omega_.Calculate(neck_omega_sp, fb_neck.omega, dt);
      neck_cmd.mode = Motor::ControlMode::MODE_MIT;
      neck_cmd.kp = param_.neck_mit_kp;
      neck_cmd.kd = param_.neck_mit_kd;
      neck_cmd.torque = neck_torque;
    }
    HelmInfantry::DriveDMMotorCmd(motor_neck_, fb_neck, neck_cmd, pid_neck_angle_,
                                  pid_neck_omega_);

    // 发射意愿组合：raw_fire_req 保留原始扳机请求（写入 FLAG2_RAW_FIRE_REQ）；
    // effective_shoot 仅在抬头态、下板链路保鲜且满足击发门控（MANUAL
    // 绕过自瞄窗，AI/DEFAULT 在 ai_active 时须 aim_target_accepted）后才允许 READY/FIRE
    // Shoot arbitration: raw_fire_req preserves raw trigger pull (for
    // FLAG2_RAW_FIRE_REQ); effective_shoot requires NECK_STAND, fresh base link, and
    // (FireMode::MANUAL or non-AI or aim_target_accepted)
    out.raw_fire_req =
        (req_shoot == HelmInfantry::ShootCmd::FIRE) ||
        ((req_shoot == HelmInfantry::ShootCmd::READY) && launcher_cmd_.isfire);
    if ((req_neck == HelmInfantry::NeckCmd::STAND) && base_fresh &&
        ((launcher_cmd_.fire_mode == CMD::FireMode::MANUAL) || !ai_active ||
         aim_target_accepted))
    {
      if (req_shoot == HelmInfantry::ShootCmd::FIRE)
      {
        out.effective_shoot = HelmInfantry::ShootCmd::FIRE;
      }
      else if (req_shoot == HelmInfantry::ShootCmd::READY)
      {
        out.effective_shoot = launcher_cmd_.isfire ? HelmInfantry::ShootCmd::FIRE
                                                   : HelmInfantry::ShootCmd::READY;
      }
    }
  }

  /**
   * @brief 打包并发布 1 kHz 跨板控制同步快照 HelmCtrlSync 至下板。
   *        Pack and publish the 1 kHz cross-board HelmCtrlSync snapshot to the lower
   *        board.
   *
   * @param now_us 当前微秒时间戳。
   *               Current timestamp in microseconds.
   * @param system_active 上板闭环是否处于激活态。
   *                      Whether the upper-board control loop is active.
   * @param imu_valid IMU 数据是否有效。
   *                  Whether IMU data is valid.
   * @param base_fresh 下板状态链路是否保鲜。
   *                   Whether the lower-board status link is fresh.
   * @param yaw_lock_rel 是否锁存大 Yaw 相对零位。
   *                     Whether Yaw relative-zero lock mode is active.
   * @param req_neck 请求的颈部目标状态。
   *                 Requested neck pose.
   * @param req_chassis 请求的底盘控制模式。
   *                    Requested chassis mode.
   * @param req_climb 是否处于爬坡互锁状态。
   *                  Whether climb interlock is active.
   * @param req_ui_refresh 本周期是否置位 UI 刷新请求。
   *                       Whether UI refresh pulse is requested this tick.
   * @param neck_pos 当前颈部电机位置 (rad)。
   *                 Current neck motor position (rad).
   * @param ins_yaw 实测 IMU Yaw 角 (rad)。
   *                Measured IMU yaw angle (rad).
   * @param ins_yaw_gyro 实测 IMU Yaw 角速度 (rad/s)。
   *                     Measured IMU yaw angular rate (rad/s).
   * @param ins_pit 实测 IMU Pitch 角 (rad)。
   *                Measured IMU pitch angle (rad).
   * @param frame 本帧有效控制与前馈指令。
   *              Effective control and feedforward data for this frame.
   * @param state 主循环状态引用。
   *              Reference to the main loop state.
   */
  void PublishCtrlSync(LibXR::MicrosecondTimestamp now_us, bool system_active,
                       bool imu_valid, bool base_fresh, bool yaw_lock_rel,
                       HelmInfantry::NeckCmd req_neck,
                       HelmInfantry::ChassisMode req_chassis, bool req_climb,
                       bool req_ui_refresh, float neck_pos, float ins_yaw,
                       float ins_yaw_gyro, float ins_pit, const ActiveFrameCmd& frame,
                       LoopState& state)
  {
    // 1 kHz 打包 HelmCtrlSync：单调递增序号（1..65535）、回显下板授权纪元并汇总状态标志位
    // Pack 1 kHz HelmCtrlSync: monotonic sample_seq (1..65535), echoed auth_epoch, and
    // status/interlock bitmasks
    state.sample_seq = static_cast<uint16_t>(
        (state.sample_seq == 65535U) ? 1U : (state.sample_seq + 1U));
    HelmInfantry::HelmCtrlSync sync{};
    sync.proto_ver = HelmInfantry::PROTO_VERSION;
    sync.head_boot_id = state.head_boot_id;
    sync.sample_seq = state.sample_seq;
    sync.auth_ack = base_fresh ? base_status_.auth_epoch : 0U;
    sync.chassis_mode = static_cast<uint8_t>(
        system_active ? req_chassis : HelmInfantry::ChassisMode::RELAX);
    sync.neck_cmd = static_cast<uint8_t>(req_neck);
    sync.shoot_cmd = static_cast<uint8_t>(frame.effective_shoot);
    if (system_active)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_ENABLED;
    }
    if (imu_valid)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_IMU_VALID;
    }
    if (state.fric_ready)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_FRIC_READY;
    }
    if (frame.neck_fire_safe)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_NECK_FIRE_SAFE;
    }
    if (state.was_ai)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_AUTO_AIM;
    }
    if (req_climb)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_CLIMB;
    }
    if (req_ui_refresh)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_UI_REFRESH;
    }
    // 颈部未进入深度缩回区前才允许底盘随动，防止缩头机械干涉下大 Yaw 随动旋转
    // Allow chassis follow only before the neck enters deep stow travel
    const bool follow_allow =
        std::isfinite(neck_pos) &&
        (((req_neck == HelmInfantry::NeckCmd::STAND) && (neck_pos < 0.5f)) ||
         ((req_neck == HelmInfantry::NeckCmd::LAY) && (neck_pos < 0.95f)));
    if (follow_allow)
    {
      sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW;
    }
    if (yaw_lock_rel)
    {
      sync.flags2 |= HelmInfantry::HelmCtrlSync::FLAG2_YAW_LOCK_REL;
    }
    if (frame.raw_fire_req)
    {
      sync.flags2 |= HelmInfantry::HelmCtrlSync::FLAG2_RAW_FIRE_REQ;
    }
    sync.target_yaw_dot_mrad_s = static_cast<int16_t>(
        std::lround(std::clamp(frame.target_yaw_dot * 1000.0f, -32767.0f, 32767.0f)));
    sync.target_yaw_ddot_crad_s2 = static_cast<int16_t>(
        std::lround(std::clamp(frame.target_yaw_ddot * 100.0f, -32767.0f, 32767.0f)));

    sync.vx_mps = std::clamp(chassis_cmd_.x, -1.0f, 1.0f) * param_.max_vx_mps;
    sync.vy_mps = std::clamp(chassis_cmd_.y, -1.0f, 1.0f) * param_.max_vy_mps;
    // 锁大 Yaw 相对零位期间：缩头态将操作手 Yaw 杆量映射为底盘自转角速度
    // vw，抬头复位过渡期置零 Under yaw_lock_rel: route manual Yaw stick to chassis vw
    // while NECK_LAY, else zero
    if (yaw_lock_rel)
    {
      if (req_neck == HelmInfantry::NeckCmd::LAY)
      {
        sync.vw_rads = -std::clamp(gimbal_cmd_.yaw, -1.0f, 1.0f) * param_.manual_yaw_rate;
      }
      else
      {
        sync.vw_rads = 0.0f;
      }
    }
    else
    {
      sync.vw_rads = std::clamp(chassis_cmd_.z, -1.0f, 1.0f) * param_.max_vw_rads;
    }
    sync.target_yaw_rad = target_yaw_;
    sync.ins_yaw_rad = imu_valid ? ins_yaw : 0.0f;
    sync.ins_yaw_gyro_rads = imu_valid ? ins_yaw_gyro : 0.0f;
    sync.feed_rate_hz = param_.feed_rate_hz;
    sync.ins_pit_rad = imu_valid ? ins_pit : 0.0f;
    topic_ctrl_sync_.Publish(sync, now_us);
  }

  /**
   * @brief 上板 1 kHz 主控制循环线程体，负责输入轮询、闭环解算、200 Hz
   * 摩擦轮监控及跨板同步。 Main 1 kHz upper-board control thread executing input polling,
   * closed-loop control, 200 Hz friction-wheel supervision, and cross-board
   * synchronization.
   */
  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> gimbal_cmd_sub(param_.gimbal_cmd_topic);
    LibXR::Topic::ASyncSubscriber<CMD::ChassisCMD> chassis_cmd_sub(
        param_.chassis_cmd_topic);
    LibXR::Topic::ASyncSubscriber<CMD::LauncherCMD> launcher_cmd_sub(
        param_.launcher_cmd_topic);
    LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> euler_sub(
        param_.gimbal_euler_topic);
    LibXR::Topic::ASyncSubscriber<Eigen::Matrix<float, 3, 1>> gyro_sub(
        param_.gimbal_gyro_topic);
    LibXR::Topic::ASyncSubscriber<HelmInfantry::HelmBaseStatus> base_sub(
        param_.base_status_topic);

    gimbal_cmd_sub.StartWaiting();
    chassis_cmd_sub.StartWaiting();
    launcher_cmd_sub.StartWaiting();
    euler_sub.StartWaiting();
    gyro_sub.StartWaiting();
    base_sub.StartWaiting();

    auto last_wake = LibXR::Timebase::GetMilliseconds();
    LoopState state{};
    state.head_boot_id = DeriveBootId();
    state.last_step_us = LibXR::Timebase::GetMicroseconds();
    state.interlock_start_ms = last_wake;

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      const auto now_ms = LibXR::Timebase::GetMilliseconds();

      PollInputs(now_us, state, gimbal_cmd_sub, chassis_cmd_sub, launcher_cmd_sub,
                 euler_sub, gyro_sub, base_sub);
      const float dt = ComputeDt(now_us, state.last_step_us);

      const bool pit_ok = (motor_pit_.Update() == LibXR::ErrorCode::OK);
      const bool neck_ok = (motor_neck_.Update() == LibXR::ErrorCode::OK);
#ifdef ENABLE_GIMBAL_DEBUG
      GimbalDebug::CaptureMotorOnline(pit_ok, neck_ok);
#endif
      const auto& fb_pit = motor_pit_.GetFeedback();
      const auto& fb_neck = motor_neck_.GetFeedback();

      // 按极性配置统一 IMU 欧拉角与角速度至标准 FLU 坐标，并发布 Pitch 相对机械零点角
      // Align IMU Euler/gyro signs to FLU via reverse flags and publish relative Pitch
      const float ins_yaw = param_.yaw_imu_reverse ? -euler_.Yaw() : euler_.Yaw();
      const float ins_pit = param_.pit_imu_reverse ? -euler_.Pitch() : euler_.Pitch();
      const float ins_yaw_gyro = param_.yaw_imu_reverse ? -gyro_.z() : gyro_.z();
      const float ins_pit_gyro = param_.pit_imu_reverse ? -gyro_.y() : gyro_.y();

      float pit_joint_rel = WrapPi(fb_pit.abs_angle - param_.pit_zero);
      topic_pit_angle_.Publish(pit_joint_rel, now_us);

      const bool imu_valid =
          state.has_euler && state.has_gyro &&
          ((now_us - state.last_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - state.last_gyro_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          std::isfinite(ins_yaw) && std::isfinite(ins_pit) &&
          std::isfinite(ins_yaw_gyro) && std::isfinite(ins_pit_gyro);
      const bool base_fresh =
          state.has_base && ((now_us - state.last_base_us).ToMillisecond() <=
                             param_.base_status_timeout_ms);

      bool req_enabled = false;
      auto req_neck = HelmInfantry::NeckCmd::LAY;
      bool neck_edge = false;
      auto req_chassis = HelmInfantry::ChassisMode::RELAX;
      auto req_shoot = HelmInfantry::ShootCmd::STOP;
      bool req_climb = false;
      bool req_ui_refresh = false;
      {
        LibXR::Mutex::LockGuard lock(mutex_);
        req_enabled = enabled_;
        req_neck = neck_cmd_;
        neck_edge = neck_cmd_changed_;
        neck_cmd_changed_ = false;
        req_chassis = chassis_mode_;
        req_shoot = shoot_req_;
        req_climb = climb_active_;
        req_ui_refresh = ui_refresh_pulse_;
        ui_refresh_pulse_ = false;
      }

      // 激活门控：同时要求 ENABLE、非爬坡互锁、IMU 保鲜且 Pitch/Neck 反馈有效
      // Active gate: requires ENABLE, no climb interlock, fresh IMU, and online motors
      const bool system_active = req_enabled && !req_climb && imu_valid && pit_ok &&
                                 neck_ok && std::isfinite(fb_pit.abs_angle) &&
                                 std::isfinite(fb_neck.position);
      // 大 Yaw 相对零位锁存滞回：颈部位置 >= 0.95 rad 置位，<= 0.88 rad 退出；失活时清零
      // Hysteresis for FLAG2_YAW_LOCK_REL: latch >= 0.95 rad, release <= 0.88 rad
      if (!system_active || !std::isfinite(fb_neck.position))
      {
        yaw_lock_rel_ = false;
      }
      else if (!yaw_lock_rel_ && (fb_neck.position >= 0.95f))
      {
        yaw_lock_rel_ = true;
      }
      else if (yaw_lock_rel_ && (fb_neck.position <= 0.88f))
      {
        yaw_lock_rel_ = false;
      }
      const bool yaw_lock_rel = yaw_lock_rel_;
      const bool yaw_online =
          base_fresh &&
          ((base_status_.flags & HelmInfantry::HelmBaseStatus::FLAG_YAW_ONLINE) != 0U);

      ActiveFrameCmd frame{};
      if (!system_active)
      {
        StepInactiveState(imu_valid, ins_pit, ins_pit_gyro, ins_yaw, ins_yaw_gyro,
                          fb_neck.position, state);
      }
      else
      {
        StepActiveControl(dt, now_ms, req_neck, neck_edge, req_shoot, base_fresh,
                          yaw_online, yaw_lock_rel, ins_yaw, ins_pit, ins_yaw_gyro,
                          ins_pit_gyro, pit_joint_rel, fb_neck, state, frame);
      }

      // 200 Hz（每 5 拍）执行三路 VESC 摩擦轮监督：仅激活、抬头且非 SHOOT_STOP 时允许起转
      // Supervise 3x VESC friction wheels at 200 Hz (every 5 ticks)
      if ((state.slow_div++ % 5U) == 0U)
      {
        const bool allow_fric = system_active &&
                                (req_neck == HelmInfantry::NeckCmd::STAND) &&
                                (frame.effective_shoot != HelmInfantry::ShootCmd::STOP);
        state.fric_ready = UpdateFrics(allow_fric, base_fresh, 5U);
      }

      // 最终击发降级门控：摩擦轮未就绪、头部未处安全射角、下板断链或失活时禁止 FIRE
      // Final fire safety downgrade: block FIRE unless friction, pose, base, and system
      // are all ready
      if (!state.fric_ready || !frame.neck_fire_safe || !base_fresh || !system_active)
      {
        if (frame.effective_shoot == HelmInfantry::ShootCmd::FIRE)
        {
          frame.effective_shoot = state.fric_ready ? HelmInfantry::ShootCmd::READY
                                                   : HelmInfantry::ShootCmd::STOP;
        }
      }

      PublishCtrlSync(now_us, system_active, imu_valid, base_fresh, yaw_lock_rel,
                      req_neck, req_chassis, req_climb, req_ui_refresh, fb_neck.position,
                      ins_yaw, ins_yaw_gyro, ins_pit, frame, state);

      thread_.SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_pit_;     ///< Pitch 轴 GM6020 电机引用 Pitch GM6020 motor reference
  Motor& motor_neck_;    ///< 颈部 DM4310 电机引用 Neck DM4310 motor reference
  VescMotor* frics_[3];  ///< 三路 VESC 摩擦轮电调指针数组 Array of 3x VESC friction-wheel
                         ///< pointers
  CMD& cmd_;             ///< CMD 控制中枢引用 CMD hub reference
  Param param_;  ///< 上板参数配置副本 Copy of upper-board configuration parameters

  LibXR::PID<float> pid_pit_angle_;   ///< Pitch 角度环 PID Pitch angle PID controller
  LibXR::PID<float> pid_pit_omega_;   ///< Pitch 角速度环 PID Pitch rate PID controller
  LibXR::PID<float> pid_neck_angle_;  ///< 颈部角度环 PID Neck angle PID controller
  LibXR::PID<float> pid_neck_omega_;  ///< 颈部角速度环 PID Neck rate PID controller
  GimbalMbc mbc_;  ///< 动量观察器动力学补偿器 Momentum-based disturbance compensator
  bool mbc_pit_valid_ =
      false;  ///< Pitch 轴 MBC 参数有效性标志 Whether Pitch MBC parameters are valid

  LibXR::Topic
      topic_ctrl_sync_;  ///< 上下板控制同步发布 Topic Cross-board ctrl sync Topic
  LibXR::Topic topic_base_status_;   ///< 下板状态接收 Topic Base status Topic
  LibXR::Topic topic_pit_angle_;     ///< Pitch 关节角发布 Topic Pitch joint angle Topic
  LibXR::Topic topic_bullet_count_;  ///< 发弹计数转发 Topic Bullet count relay Topic
  LibXR::Topic
      topic_robot_game_ref_;  ///< 裁判状态转发 Topic Referee game status relay Topic

  LibXR::Event head_event_;  ///< 上板模式控制事件对象 Upper-board mode Event object
  LibXR::Mutex mutex_;       ///< 模式状态跨线程互斥锁 Mutex protecting mode states
  LibXR::Thread thread_;     ///< 上板 1 kHz 主控制线程 Main 1 kHz control thread

  bool enabled_ = false;           ///< 上板使能请求 Upper-board enable request
  bool neck_cmd_changed_ = false;  ///< 颈部指令变化边沿标志 Neck command change edge flag
  HelmInfantry::NeckCmd neck_cmd_ =
      HelmInfantry::NeckCmd::LAY;  ///< 当前请求颈部姿态 Requested neck pose
  HelmInfantry::ChassisMode chassis_mode_ =
      HelmInfantry::ChassisMode::RELAX;  ///< 当前请求底盘模式 Requested chassis mode
  HelmInfantry::ShootCmd shoot_req_ =
      HelmInfantry::ShootCmd::STOP;  ///< 当前请求发射档位 Requested shoot command
  bool climb_active_ = false;        ///< 爬坡互锁激活标志 Climb interlock active flag
  bool ui_refresh_pulse_ =
      false;                   ///< 一次性 UI 刷新脉冲标志 One-shot UI refresh pulse flag
  bool yaw_lock_rel_ = false;  ///< 大 Yaw 相对零位锁存标志 Yaw relative-zero lock flag

  CMD::GimbalCMD gimbal_cmd_{};       ///< 最新云台控制指令 Latest gimbal command
  CMD::ChassisCMD chassis_cmd_{};     ///< 最新底盘控制指令 Latest chassis command
  CMD::LauncherCMD launcher_cmd_{};   ///< 最新发射控制指令 Latest launcher command
  LibXR::EulerAngle<float> euler_{};  ///< 最新 IMU 欧拉角 Latest IMU Euler angles
  Eigen::Matrix<float, 3, 1> gyro_ =
      Eigen::Matrix<float, 3,
                    1>::Zero();  ///< 最新 IMU 角速度 Latest IMU angular velocity
  HelmInfantry::HelmBaseStatus
      base_status_{};  ///< 最新下板状态快照 Latest lower-board status snapshot

  float target_yaw_ = 0.0f;  ///< 目标 Yaw 角 (rad) Target yaw angle (rad)
  float target_pit_ = 0.0f;  ///< 目标 Pitch 角 (rad) Target pitch angle (rad)
  float neck_ramp_val_ =
      0.0f;  ///< 颈部斜坡目标位置 (rad) Ramped neck target position (rad)
  uint32_t fric_ready_acc_ms_ =
      0U;  ///< 摩擦轮稳态驻留计时器 (ms) Friction-wheel steady-speed dwell timer (ms)
};
