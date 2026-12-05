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

struct HalfHelmHeadParam
{
  // Pitch GM6020 (IMU 串级)
  LibXR::PID<float>::Param pid_pit_angle = {1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 10.0f, false};
  LibXR::PID<float>::Param pid_pit_omega = {1.0f, 0.35f, 1.0f, 0.0f, 0.3f, 0.9f, false};

  // Neck DM4310 (关节角串级纯力矩)
  LibXR::PID<float>::Param pid_neck_angle = {1.0f, 12.0f, 0.0f, 0.0f, 0.0f, 10.0f, false};
  LibXR::PID<float>::Param pid_neck_omega = {1.0f, 3.0f, 20.0f, 0.0f, 0.1f, 4.0f, false};
  float neck_mit_kp = 0.0f;
  float neck_mit_kd = 0.0f;
  bool neck_use_pos_mode = true;      ///< true: DM POS_MODE (0x100+id); false: MIT 串级

  // Pitch 与 Neck 限位/缩头互锁参数
  float pit_zero = 0.0f;
  float pit_min_angle = -0.50f;       ///< IMU 俯仰下限 (rad)
  float pit_max_angle = 0.18f;        ///< IMU 俯仰上限 (rad)
  float pit_joint_min = -1.20f;       ///< Pitch 关节软限位下限 (rad)
  float pit_joint_max = 1.20f;        ///< Pitch 关节软限位上限 (rad)
  float pit_lay_safe_angle = 0.0f;    ///< 缩头前 Pitch 安全姿态角 (rad)
  float pit_lay_tol = 0.06f;          ///< Pitch 收回允许误差 (rad)
  float pit_gravity_ff = 0.0f;        ///< Pitch 重力前馈归一化偏置 [-0.5, 0.5]

  float neck_stand_pos = 0.0f;        ///< Neck 抬头目标位置 (rad)
  float neck_lay_pos = 1.10f;         ///< Neck 缩头目标位置 (rad)
  float neck_done_tol = 0.05f;        ///< Neck 到位允许误差 (rad)
  float neck_ramp_rate = 1.88f;       ///< Neck 斜坡速率 (rad/s)
  uint32_t interlock_timeout_ms = 3000U;

  float yaw_shrink_zero = 0.391506672f;  ///< 缩头前大 Yaw 对齐电机参考角 (rad)
  float yaw_lay_tol = 0.12f;             ///< 缩头前 Yaw 对齐误差 (rad)
  bool check_yaw_align_on_lay = true;    ///< 缩头前是否强制检查 Yaw 对齐

  // 速率与极性
  float manual_yaw_rate = 3.0f;
  float manual_pit_rate = 1.5f;
  float ai_yaw_rate = 6.0f;
  float ai_pit_rate = 3.0f;
  float ai_yaw_safe_gate = 1.5708f;
  float ai_ff_omega_limit = 8.0f;
  float ai_ff_accel_limit = 80.0f;
  bool pit_imu_reverse = false;
  bool yaw_imu_reverse = false;

  // 底盘遥控映射上限
  float max_vx_mps = 3.0f;
  float max_vy_mps = 3.0f;
  float max_vw_rads = 5.0f;

  // 摩擦轮与供弹
  float fric_target_rpm = 8000.0f;
  float fric_rpm_tol = 1200.0f;
  uint32_t fric_ready_ms = 300U;
  float feed_rate_hz = 10.0f;

  // 超时
  uint32_t imu_timeout_ms = 20U;
  uint32_t base_status_timeout_ms = 50U;

  // Topic 名称
  const char* gimbal_cmd_topic = "gimbal_cmd";
  const char* chassis_cmd_topic = "chassis_cmd";
  const char* launcher_cmd_topic = "launcher_cmd";
  const char* gimbal_euler_topic = "gimbal_euler";
  const char* gimbal_gyro_topic = "gimbal_gyro";
  const char* ctrl_sync_topic = "helm_ctrl_sync";
  const char* base_status_topic = "helm_base_status";
  const char* pit_angle_topic = "pitchmotor_angle";
  const char* bullet_count_topic = "launcher_bullet_count";
  const char* robot_game_ref_topic = "robot_game_ref";

  uint32_t task_stack_depth = 2048U;
  LibXR::Thread::Priority thread_priority = LibXR::Thread::Priority::HIGH;

  float pit_lc = 0.0f;
  float pit_theta = 0.0f;
  GimbalMbc::Param mbc{};
};

/**
 * @brief 2026 半舵缩头步兵上板控制器。
 *        Upper-board controller for the 2026 Half-Helm infantry:
 *        - 1 kHz Pitch/Neck closed-loop & interlock state machine
 *        - 200 Hz (5 ms) 3x VESC friction-wheel supervisor
 *        - 1 kHz HelmCtrlSync snapshot TX over SharedTopicFDCAN
 */
class HalfHelmHead
{
 public:
  enum class Mode : uint32_t
  {
    RELAX = 0U,
    ENABLE = 1U,

    NECK_LAY = 0x10U,
    NECK_STAND = 0x11U,

    CHASSIS_RELAX = 0x20U,
    CHASSIS_FOLLOW = 0x21U,
    CHASSIS_INDEPENDENT = 0x22U,
    CHASSIS_ROTOR = 0x23U,

    SHOOT_STOP = 0x30U,
    SHOOT_READY = 0x31U,
    SHOOT_FIRE = 0x32U,

    CLIMB_OFF = 0x40U,
    CLIMB_ON = 0x41U,
    UI_REFRESH = 0x42U,
  };

  using Param = HalfHelmHeadParam;

  HalfHelmHead(Motor& motor_pit, Motor& motor_neck, VescMotor& fric_0,
               VescMotor& fric_1, VescMotor& fric_2, CMD& cmd, const Param& param = {})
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
        topic_base_status_(
            LibXR::Topic::CreateTopic<HelmInfantry::HelmBaseStatus>(param.base_status_topic)),
        topic_pit_angle_(LibXR::Topic::CreateTopic<float>(param.pit_angle_topic)),
        topic_bullet_count_(LibXR::Topic::CreateTopic<uint16_t>(param.bullet_count_topic)),
        topic_robot_game_ref_(
            LibXR::Topic::CreateTopic<RefereeTypes::RobotGameRefereePack>(
                param.robot_game_ref_topic))
  {
    auto lost_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, HalfHelmHead* self, uint32_t)
        {
          UNUSED(in_isr);
          self->SetMode(Mode::RELAX);
          self->SetMode(Mode::CHASSIS_RELAX);
          self->SetMode(Mode::SHOOT_STOP);
        },
        this);

    auto mode_cb = LibXR::Callback<uint32_t>::Create(
        [](bool in_isr, HalfHelmHead* self, uint32_t event_id)
        {
          UNUSED(in_isr);
          self->SetMode(static_cast<Mode>(event_id));
        },
        this);

    cmd_.GetEvent().Register(CMD::CMD_EVENT_LOST_CTRL, lost_cb);
    cmd_.GetEvent().Register(CMD::CMD_EVENT_START_CTRL, lost_cb);

    for (uint32_t id : {static_cast<uint32_t>(Mode::RELAX),
                        static_cast<uint32_t>(Mode::ENABLE),
                        static_cast<uint32_t>(Mode::NECK_LAY),
                        static_cast<uint32_t>(Mode::NECK_STAND),
                        static_cast<uint32_t>(Mode::CHASSIS_RELAX),
                        static_cast<uint32_t>(Mode::CHASSIS_FOLLOW),
                        static_cast<uint32_t>(Mode::CHASSIS_INDEPENDENT),
                        static_cast<uint32_t>(Mode::CHASSIS_ROTOR),
                        static_cast<uint32_t>(Mode::SHOOT_STOP),
                        static_cast<uint32_t>(Mode::SHOOT_READY),
                        static_cast<uint32_t>(Mode::SHOOT_FIRE),
                        static_cast<uint32_t>(Mode::CLIMB_OFF),
                        static_cast<uint32_t>(Mode::CLIMB_ON),
                        static_cast<uint32_t>(Mode::UI_REFRESH)})
    {
      head_event_.Register(id, mode_cb);
    }

    thread_.Create(this, ThreadFunc, "half_helm_head", param_.task_stack_depth,
                   param_.thread_priority);
  }

  LibXR::Event& GetEvent() { return head_event_; }

  void SetMode(Mode mode)
  {
    LibXR::Mutex::LockGuard lock(mutex_);
    switch (mode)
    {
      case Mode::RELAX:
        enabled_ = false;
        shoot_req_ = HelmInfantry::ShootCmd::STOP;
        break;
      case Mode::ENABLE:
        enabled_ = true;
        break;
      case Mode::NECK_LAY:
        if (neck_cmd_ != HelmInfantry::NeckCmd::LAY)
        {
          neck_cmd_ = HelmInfantry::NeckCmd::LAY;
          neck_cmd_changed_ = true;
        }
        break;
      case Mode::NECK_STAND:
        if (neck_cmd_ != HelmInfantry::NeckCmd::STAND)
        {
          neck_cmd_ = HelmInfantry::NeckCmd::STAND;
          neck_cmd_changed_ = true;
        }
        break;
      case Mode::CHASSIS_RELAX:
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
        shoot_req_ = HelmInfantry::ShootCmd::STOP;
        break;
      case Mode::SHOOT_READY:
        shoot_req_ = HelmInfantry::ShootCmd::READY;
        break;
      case Mode::SHOOT_FIRE:
        shoot_req_ = HelmInfantry::ShootCmd::FIRE;
        break;
      case Mode::CLIMB_OFF:
        climb_active_ = false;
        break;
      case Mode::CLIMB_ON:
        climb_active_ = true;
        break;
      case Mode::UI_REFRESH:
        ui_refresh_pulse_ = true;
        break;
    }
  }

  void OnMonitor() {}

 private:
  static float WrapPi(float angle)
  {
    return std::remainderf(angle, static_cast<float>(LibXR::TWO_PI));
  }

  static void ThreadFunc(HalfHelmHead* self) { self->RunLoop(); }

  static uint8_t DeriveBootId()
  {
    const uint32_t us = static_cast<uint32_t>(LibXR::Timebase::GetMicroseconds());
    const uint8_t id = static_cast<uint8_t>((us ^ (us >> 8) ^ 0x5AU) & 0xFFU);
    return (id == 0U) ? 1U : id;
  }

  void ResetControllers()
  {
    pid_pit_angle_.Reset();
    pid_pit_omega_.Reset();
    pid_neck_angle_.Reset();
    pid_neck_omega_.Reset();
  }

  static void DriveNeckDM(Motor& motor, const Motor::Feedback& fb,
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

  bool UpdateFrics(bool allow_spin, bool base_fresh, uint32_t period_ms)
  {
    bool all_online = true;
    bool all_at_speed = true;
    for (size_t i = 0; i < 3U; ++i)
    {
      const bool ok = (frics_[i]->Update() == LibXR::ErrorCode::OK);
      const float rpm = frics_[i]->GetMechRpm();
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

    if (!allow_spin || !base_fresh)
    {
      for (size_t i = 0; i < 3U; ++i)
      {
        static_cast<void>(frics_[i]->Relax());
      }
      fric_ready_acc_ms_ = 0U;
      return false;
    }

    for (size_t i = 0; i < 3U; ++i)
    {
      frics_[i]->SetTargetRpm(param_.fric_target_rpm);
      static_cast<void>(frics_[i]->Send());
    }

    if (!all_online || !all_at_speed)
    {
      fric_ready_acc_ms_ = 0U;
      return false;
    }

    if (fric_ready_acc_ms_ < param_.fric_ready_ms)
    {
      fric_ready_acc_ms_ += period_ms;
    }
    return fric_ready_acc_ms_ >= param_.fric_ready_ms;
  }

  void RunLoop()
  {
    LibXR::Topic::ASyncSubscriber<CMD::GimbalCMD> gimbal_cmd_sub(
        param_.gimbal_cmd_topic);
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

    const uint8_t head_boot_id = DeriveBootId();
    auto last_wake = LibXR::Timebase::GetMilliseconds();
    auto last_step_us = LibXR::Timebase::GetMicroseconds();
    LibXR::MicrosecondTimestamp last_euler_us = 0U;
    LibXR::MicrosecondTimestamp last_gyro_us = 0U;
    LibXR::MicrosecondTimestamp last_base_us = 0U;
    LibXR::MillisecondTimestamp interlock_start_ms = last_wake;

    bool has_euler = false;
    bool has_gyro = false;
    bool has_base = false;
    uint16_t last_base_seq = 0U;
    uint8_t last_base_boot_id = 0U;

    bool was_enabled = false;
    bool was_ai = false;
    bool was_lay = false;
    bool lay_retract_latched = false;
    bool fric_ready = false;
    uint32_t slow_div = 0U;
    uint16_t sample_seq = 0U;

    while (true)
    {
      const auto now_us = LibXR::Timebase::GetMicroseconds();
      const auto now_ms = LibXR::Timebase::GetMilliseconds();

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
          has_euler = true;
          last_euler_us = now_us;
        }
        euler_sub.StartWaiting();
      }
      if (gyro_sub.Available())
      {
        gyro_ = gyro_sub.GetData();
        if (std::isfinite(gyro_.x()) && std::isfinite(gyro_.y()) &&
            std::isfinite(gyro_.z()))
        {
          has_gyro = true;
          last_gyro_us = now_us;
        }
        gyro_sub.StartWaiting();
      }
      if (base_sub.Available())
      {
        const auto incoming = base_sub.GetData();
        base_sub.StartWaiting();
        if ((incoming.proto_ver == HelmInfantry::PROTO_VERSION) &&
            (incoming.base_boot_id != 0U) &&
            std::isfinite(incoming.yaw_motor_pos_rad) &&
            std::isfinite(incoming.heat_reserve))
        {
          if ((incoming.base_boot_id != last_base_boot_id) ||
              (incoming.status_seq != last_base_seq))
          {
            last_base_boot_id = incoming.base_boot_id;
            last_base_seq = incoming.status_seq;
            base_status_ = incoming;
            has_base = true;
            last_base_us = now_us;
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

      float dt = (now_us - last_step_us).ToSecondf();
      last_step_us = now_us;
      if (!std::isfinite(dt) || (dt <= 0.0f) || (dt > 0.05f))
      {
        dt = 0.001f;
      }

      const bool pit_ok = (motor_pit_.Update() == LibXR::ErrorCode::OK);
      const bool neck_ok = (motor_neck_.Update() == LibXR::ErrorCode::OK);
      const auto& fb_pit = motor_pit_.GetFeedback();
      const auto& fb_neck = motor_neck_.GetFeedback();

      const float ins_yaw = param_.yaw_imu_reverse ? -euler_.Yaw() : euler_.Yaw();
      const float ins_pit = param_.pit_imu_reverse ? -euler_.Pitch() : euler_.Pitch();
      const float ins_yaw_gyro = param_.yaw_imu_reverse ? -gyro_.z() : gyro_.z();
      const float ins_pit_gyro = param_.pit_imu_reverse ? -gyro_.y() : gyro_.y();

      float pit_joint_rel = WrapPi(fb_pit.abs_angle - param_.pit_zero);
      topic_pit_angle_.Publish(pit_joint_rel, now_us);

      const bool imu_valid =
          has_euler && has_gyro &&
          ((now_us - last_euler_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          ((now_us - last_gyro_us).ToMillisecond() <= param_.imu_timeout_ms) &&
          std::isfinite(ins_yaw) && std::isfinite(ins_pit) &&
          std::isfinite(ins_yaw_gyro) && std::isfinite(ins_pit_gyro);

      const bool base_fresh =
          has_base &&
          ((now_us - last_base_us).ToMillisecond() <= param_.base_status_timeout_ms);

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

      const bool system_active =
          req_enabled && !req_climb && imu_valid && pit_ok && neck_ok &&
          std::isfinite(fb_pit.abs_angle) && std::isfinite(fb_neck.position);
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

      bool neck_fire_safe = false;
      auto effective_shoot = HelmInfantry::ShootCmd::STOP;
      bool raw_fire_req = false;
      float target_pit_dot = 0.0f;
      float target_pit_ddot = 0.0f;
      float target_yaw_dot = 0.0f;
      float target_yaw_ddot = 0.0f;

      if (!system_active)
      {
        motor_pit_.Relax();
        motor_neck_.Relax();
        ResetControllers();
        mbc_.Reset(imu_valid ? ins_pit : 0.0f, imu_valid ? ins_pit_gyro : 0.0f,
                   imu_valid ? ins_yaw_gyro : 0.0f);
        target_yaw_ = imu_valid ? ins_yaw : 0.0f;
        target_pit_ = imu_valid ? ins_pit : 0.0f;
        neck_ramp_val_ = std::isfinite(fb_neck.position) ? fb_neck.position : 0.0f;
        was_enabled = false;
        was_ai = false;
        was_lay = false;
        lay_retract_latched = false;
      }
      else
      {
        if (!was_enabled)
        {
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
          neck_ramp_val_ = fb_neck.position;
          interlock_start_ms = now_ms;
          ResetControllers();
          mbc_.Reset(ins_pit, ins_pit_gyro, ins_yaw_gyro);
          was_enabled = true;
        }
        if (neck_edge)
        {
          interlock_start_ms = now_ms;
        }

        const bool ai_active = (cmd_.GetCtrlMode() == CMD::Mode::CMD_AUTO_CTRL) &&
                               cmd_.GetAIGimbalStatus() &&
                               (req_neck == HelmInfantry::NeckCmd::STAND);
        if (ai_active != was_ai)
        {
          target_yaw_ = ins_yaw;
          target_pit_ = ins_pit;
          was_ai = ai_active;
        }

        const bool neck_at_stand =
            std::fabs(fb_neck.position - param_.neck_stand_pos) <= param_.neck_done_tol;
        const bool pit_in_imu_window =
            (ins_pit >= param_.pit_min_angle) && (ins_pit <= param_.pit_max_angle);
        const bool pit_in_joint_window =
            (pit_joint_rel >= param_.pit_joint_min) &&
            (pit_joint_rel <= param_.pit_joint_max);
        neck_fire_safe = (req_neck == HelmInfantry::NeckCmd::STAND) && neck_at_stand &&
                         pit_in_imu_window && pit_in_joint_window && yaw_online;

        bool aim_target_accepted = false;
        if (req_neck == HelmInfantry::NeckCmd::STAND)
        {
          was_lay = false;
          lay_retract_latched = false;
          if (ai_active)
          {
            const float ai_yaw =
                param_.yaw_imu_reverse ? -gimbal_cmd_.yaw : gimbal_cmd_.yaw;
            const float ai_pit =
                param_.pit_imu_reverse ? -gimbal_cmd_.pit : gimbal_cmd_.pit;
            if (std::isfinite(ai_yaw) && std::isfinite(ai_pit) &&
                (std::fabs(WrapPi(ai_yaw - ins_yaw)) < param_.ai_yaw_safe_gate))
            {
              aim_target_accepted = true;
              target_yaw_ = WrapPi(
                  target_yaw_ + std::clamp(WrapPi(ai_yaw - target_yaw_),
                                           -param_.ai_yaw_rate * dt,
                                           param_.ai_yaw_rate * dt));
              target_pit_ += std::clamp(ai_pit - target_pit_,
                                        -param_.ai_pit_rate * dt, param_.ai_pit_rate * dt);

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
                target_yaw_dot =
                    std::clamp(raw_yd, -param_.ai_ff_omega_limit, param_.ai_ff_omega_limit);
              }
              if (std::isfinite(raw_ydd))
              {
                target_yaw_ddot =
                    std::clamp(raw_ydd, -param_.ai_ff_accel_limit, param_.ai_ff_accel_limit);
              }
              if (std::isfinite(raw_pd))
              {
                target_pit_dot =
                    std::clamp(raw_pd, -param_.ai_ff_omega_limit, param_.ai_ff_omega_limit);
              }
              if (std::isfinite(raw_pdd))
              {
                target_pit_ddot =
                    std::clamp(raw_pdd, -param_.ai_ff_accel_limit, param_.ai_ff_accel_limit);
              }
            }
            else
            {
              target_yaw_ = ins_yaw;
              target_pit_ = ins_pit;
            }
          }
          else
          {
            target_yaw_ =
                WrapPi(target_yaw_ + gimbal_cmd_.yaw * param_.manual_yaw_rate * dt);
            target_pit_ += gimbal_cmd_.pit * param_.manual_pit_rate * dt;
          }
        }
        else  // NECK_LAY: 禁发 -> 锁存世界 Yaw -> Pitch 收回到安全姿态 -> Yaw 对齐 -> Neck 缩回
        {
          if (!was_lay)
          {
            target_yaw_ = ins_yaw;
            was_lay = true;
          }
          target_pit_ = param_.pit_lay_safe_angle;
        }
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

        // Neck 互锁斜坡规划
        UNUSED(interlock_start_ms);
        float neck_goal = neck_ramp_val_;
        if (req_neck == HelmInfantry::NeckCmd::STAND)
        {
          lay_retract_latched = false;
          neck_goal = param_.neck_stand_pos;
        }
        else
        {
          const bool pit_safe =
              std::fabs(ins_pit - param_.pit_lay_safe_angle) <= param_.pit_lay_tol;
          const bool yaw_aligned =
              !param_.check_yaw_align_on_lay ||
              (yaw_online &&
               (std::fabs(WrapPi(base_status_.yaw_motor_pos_rad -
                                 param_.yaw_shrink_zero)) <= param_.yaw_lay_tol));
          const bool already_laid =
              (fb_neck.position >= (param_.neck_lay_pos - param_.neck_done_tol));
          if (already_laid)
          {
            neck_goal = param_.neck_lay_pos;
          }
          else
          {
            if (pit_safe && yaw_aligned && base_fresh)
            {
              lay_retract_latched = true;
            }
            if (lay_retract_latched && pit_safe && base_fresh)
            {
              neck_goal = param_.neck_lay_pos;
            }
            else if (!base_fresh)
            {
              lay_retract_latched = false;
            }
          }
        }
        const float neck_step = param_.neck_ramp_rate * dt;
        neck_ramp_val_ +=
            std::clamp(neck_goal - neck_ramp_val_, -neck_step, neck_step);

        // 控制 Pitch (优先 MBC + ESO，否则回退 GM6020 串级 PID)
        float pit_curr = 0.0f;
        if (mbc_pit_valid_)
        {
          const float gravity = -param_.pit_lc * std::sinf(ins_pit + param_.pit_theta);
          GimbalMbc::Reference ref{};
          ref.pit_dot = target_pit_dot;
          ref.pit_ddot = target_pit_ddot;
          float out_pit = 0.0f;
          float out_yaw_unused = 0.0f;
          mbc_.Step(dt, target_pit_ - ins_pit, 0.0f, ins_pit, ins_pit_gyro, ins_yaw_gyro,
                    pit_joint_rel, 0.0f, ref, gravity, out_pit, out_yaw_unused);
          pit_curr = std::clamp(out_pit / 2.223f, -1.0f, 1.0f);
        }
        else
        {
          const float pit_omega_sp = pid_pit_angle_.Calculate(target_pit_, ins_pit, dt);
          pit_curr = std::clamp(
              pid_pit_omega_.Calculate(pit_omega_sp, ins_pit_gyro, dt) + param_.pit_gravity_ff,
              -1.0f, 1.0f);
        }
        Motor::MotorCmd pit_cmd{};
        pit_cmd.mode = Motor::ControlMode::MODE_CURRENT;
        pit_cmd.velocity = pit_curr;
        motor_pit_.Control(pit_cmd);

        // 控制 Neck (POS_MODE 或 MIT 串级)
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
        DriveNeckDM(motor_neck_, fb_neck, neck_cmd, pid_neck_angle_, pid_neck_omega_);

        // 发射意愿组合: 缩头或自瞄超门限时禁发; 站立且 READY 时扳机按下升级为 FIRE
        raw_fire_req =
            (req_shoot == HelmInfantry::ShootCmd::FIRE) ||
            ((req_shoot == HelmInfantry::ShootCmd::READY) && launcher_cmd_.isfire);
        if ((req_neck == HelmInfantry::NeckCmd::STAND) && base_fresh &&
            (!ai_active || aim_target_accepted))
        {
          if (req_shoot == HelmInfantry::ShootCmd::FIRE)
          {
            effective_shoot = HelmInfantry::ShootCmd::FIRE;
          }
          else if (req_shoot == HelmInfantry::ShootCmd::READY)
          {
            effective_shoot = launcher_cmd_.isfire ? HelmInfantry::ShootCmd::FIRE
                                                   : HelmInfantry::ShootCmd::READY;
          }
        }
      }

      if ((slow_div++ % 5U) == 0U)
      {
        const bool allow_fric =
            system_active && (req_neck == HelmInfantry::NeckCmd::STAND) &&
            (effective_shoot != HelmInfantry::ShootCmd::STOP);
        fric_ready = UpdateFrics(allow_fric, base_fresh, 5U);
      }

      if (!fric_ready || !neck_fire_safe || !base_fresh || !system_active)
      {
        if (effective_shoot == HelmInfantry::ShootCmd::FIRE)
        {
          effective_shoot = fric_ready ? HelmInfantry::ShootCmd::READY
                                       : HelmInfantry::ShootCmd::STOP;
        }
      }

      // 发布 1 kHz 跨板同步快照
      sample_seq = static_cast<uint16_t>((sample_seq == 65535U) ? 1U : (sample_seq + 1U));
      HelmInfantry::HelmCtrlSync sync{};
      sync.proto_ver = HelmInfantry::PROTO_VERSION;
      sync.head_boot_id = head_boot_id;
      sync.sample_seq = sample_seq;
      sync.auth_ack = base_fresh ? base_status_.auth_epoch : 0U;
      sync.chassis_mode = static_cast<uint8_t>(
          system_active ? req_chassis : HelmInfantry::ChassisMode::RELAX);
      sync.neck_cmd = static_cast<uint8_t>(req_neck);
      sync.shoot_cmd = static_cast<uint8_t>(effective_shoot);
      if (system_active)
      {
        sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_ENABLED;
      }
      if (imu_valid)
      {
        sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_IMU_VALID;
      }
      if (fric_ready)
      {
        sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_FRIC_READY;
      }
      if (neck_fire_safe)
      {
        sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_NECK_FIRE_SAFE;
      }
      if (was_ai)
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
      const bool follow_allow =
          std::isfinite(fb_neck.position) &&
          (((req_neck == HelmInfantry::NeckCmd::STAND) && (fb_neck.position < 0.5f)) ||
           ((req_neck == HelmInfantry::NeckCmd::LAY) && (fb_neck.position < 0.95f)));
      if (follow_allow)
      {
        sync.flags |= HelmInfantry::HelmCtrlSync::FLAG_FOLLOW_ALLOW;
      }
      if (yaw_lock_rel)
      {
        sync.flags2 |= HelmInfantry::HelmCtrlSync::FLAG2_YAW_LOCK_REL;
      }
      if (raw_fire_req)
      {
        sync.flags2 |= HelmInfantry::HelmCtrlSync::FLAG2_RAW_FIRE_REQ;
      }
      sync.target_yaw_dot_mrad_s = static_cast<int16_t>(
          std::lroundf(std::clamp(target_yaw_dot * 1000.0f, -32767.0f, 32767.0f)));
      sync.target_yaw_ddot_crad_s2 = static_cast<int16_t>(
          std::lroundf(std::clamp(target_yaw_ddot * 100.0f, -32767.0f, 32767.0f)));

      sync.vx_mps =
          std::clamp(chassis_cmd_.x, -1.0f, 1.0f) * param_.max_vx_mps;
      sync.vy_mps =
          std::clamp(chassis_cmd_.y, -1.0f, 1.0f) * param_.max_vy_mps;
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
        sync.vw_rads =
            std::clamp(chassis_cmd_.z, -1.0f, 1.0f) * param_.max_vw_rads;
      }
      sync.target_yaw_rad = target_yaw_;
      sync.ins_yaw_rad = imu_valid ? ins_yaw : 0.0f;
      sync.ins_yaw_gyro_rads = imu_valid ? ins_yaw_gyro : 0.0f;
      sync.feed_rate_hz = param_.feed_rate_hz;
      sync.ins_pit_rad = imu_valid ? ins_pit : 0.0f;
      topic_ctrl_sync_.Publish(sync, now_us);

      thread_.SleepUntil(last_wake, 1);
    }
  }

  Motor& motor_pit_;
  Motor& motor_neck_;
  VescMotor* frics_[3];
  CMD& cmd_;
  Param param_;

  LibXR::PID<float> pid_pit_angle_;
  LibXR::PID<float> pid_pit_omega_;
  LibXR::PID<float> pid_neck_angle_;
  LibXR::PID<float> pid_neck_omega_;
  GimbalMbc mbc_;
  bool mbc_pit_valid_ = false;

  LibXR::Topic topic_ctrl_sync_;
  LibXR::Topic topic_base_status_;
  LibXR::Topic topic_pit_angle_;
  LibXR::Topic topic_bullet_count_;
  LibXR::Topic topic_robot_game_ref_;

  LibXR::Event head_event_;
  LibXR::Mutex mutex_;
  LibXR::Thread thread_;

  bool enabled_ = false;
  bool neck_cmd_changed_ = false;
  HelmInfantry::NeckCmd neck_cmd_ = HelmInfantry::NeckCmd::LAY;
  HelmInfantry::ChassisMode chassis_mode_ = HelmInfantry::ChassisMode::RELAX;
  HelmInfantry::ShootCmd shoot_req_ = HelmInfantry::ShootCmd::STOP;
  bool climb_active_ = false;
  bool ui_refresh_pulse_ = false;
  bool yaw_lock_rel_ = false;

  CMD::GimbalCMD gimbal_cmd_{};
  CMD::ChassisCMD chassis_cmd_{};
  CMD::LauncherCMD launcher_cmd_{};
  LibXR::EulerAngle<float> euler_{};
  Eigen::Matrix<float, 3, 1> gyro_ = Eigen::Matrix<float, 3, 1>::Zero();
  HelmInfantry::HelmBaseStatus base_status_{};

  float target_yaw_ = 0.0f;
  float target_pit_ = 0.0f;
  float neck_ramp_val_ = 0.0f;
  uint32_t fric_ready_acc_ms_ = 0U;
};
