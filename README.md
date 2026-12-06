# HalfHelmHead

## 1. 模块作用 / Purpose

`HalfHelmHead` 是半舵缩头步兵的上板控制模块。它在 1 kHz 固定周期线程内执行 Pitch GM6020 闭环控制、Neck DM4310 缩伸安全互锁规划与发射意愿裁决，每 5 ms（200 Hz）监测一次三路 `VescMotor` 摩擦轮转速并控制自由滑行，同时以 1 kHz 频率发布 `HelmCtrlSync` 跨板同步帧，并将 `HalfHelmBase` 返回的累计发弹数与裁判系统关键字段转发到本地 Topic。

`HalfHelmHead` is the upper-board control module for the Half-Helm infantry. In a 1 kHz control thread, it executes Pitch GM6020 closed-loop control, Neck DM4310 stow/extend interlock planning, and firing-intent arbitration; every 5 ms (200 Hz), it supervises three `VescMotor` friction ESCs with freewheel coasting, while publishing `HelmCtrlSync` frames at 1 kHz and relaying lower-board bullet counts and referee snapshots to local topics.

## 2. 控制路径与约定 / Control Paths and Conventions

系统激活条件 `system_active` 要求同时满足处于 `Mode::ENABLE`、未触发 `Mode::CLIMB_ON`、IMU 欧拉角与角速度在 `imu_timeout_ms` 内保鲜且数值有限，以及 Pitch 与 Neck 电机在线反馈有效。任一条件不满足时，模块调用 `Relax()` 释放 Pitch 与 Neck 电机，复位 PID 与 `GimbalMbc` 观测器状态，并将目标姿态与颈部斜坡位置对齐到当前反馈。

在 `Mode::NECK_STAND` 状态下，当 `CMD::Mode::CMD_AUTO_CTRL` 与 `cmd.GetAIGimbalStatus()` 同时有效时进入自瞄控制路径。程序按 `pit_imu_reverse` 与 `yaw_imu_reverse` 对齐输入和反馈极性，校验目标偏角小于 `ai_yaw_safe_gate` 后置位 `aim_target_accepted`，对目标角做速率限幅并提取限幅后的角速度与角加速度前馈；在手动路径下则按 `manual_yaw_rate` 与 `manual_pit_rate` 积分遥控输入。手/自瞄切换沿以及进入 `Mode::NECK_LAY` 的首拍会将目标角同步至当前 IMU 姿态。Pitch 轴目标角依次受 IMU 窗口 `[pit_min_angle, pit_max_angle]` 与机械软限位 `[pit_joint_min, pit_joint_max]` 约束。当 `mbc.enable_pit` 为 `true` 且 `GimbalMbc::Valid(param.mbc)` 成立时，Pitch 轴运行 `GimbalMbc` 动力学补偿与扩张状态观测器（ESO），叠加重力项 `-pit_lc * std::sin(ins_pit + pit_theta)` 与 `GimbalMbc::Reference` 前馈后按 `2.223f` 换算为归一化电流；否则回退至 `pid_pit_angle` 与 `pid_pit_omega` 串级 PID 加静态偏置 `pit_gravity_ff`。

颈部机构采用状态互锁与位置斜坡规划。切换至 `Mode::NECK_STAND` 时，斜坡目标直接设为 `neck_stand_pos`。切换至 `Mode::NECK_LAY` 时，Pitch 目标固定为 `pit_lay_safe_angle`；若颈部尚未进入缩头到位区，须先满足 Pitch 位于 `pit_lay_safe_angle ± pit_lay_tol`、下板状态在 `base_status_timeout_ms` 内有效，且（当 `check_yaw_align_on_lay` 为 `true` 时）下板 Yaw 电机位置位于 `yaw_shrink_zero ± yaw_lay_tol` 后才锁存缩回许可，并以 `neck_ramp_rate` 斜坡运动至 `neck_lay_pos`。当 `system_active` 成立且颈部位置达到 `0.95 rad` 时置位 `FLAG2_YAW_LOCK_REL`（回落至 `0.88 rad` 以下退出）；该标志置位期间目标 Yaw 锁定为当前 IMU Yaw，由下板锁定大 Yaw 相对零位，且在 `NECK_LAY` 状态下将操作手 Yaw 杆量映射至 `HelmCtrlSync::vw_rads` 控制底盘转向。Neck 电机在 `neck_use_pos_mode` 为 `true` 时下发 `MODE_POSITION`，否则运行 `pid_neck_angle` 与 `pid_neck_omega` 串级 PID 下发 `MODE_MIT`，并经 `HelmInfantry::DriveDMMotorCmd` 统一处理过温断电（> 90 ℃）、上电使能与故障清错。

三路 `VescMotor` 摩擦轮每 5 ms 更新一次反馈。当处于停转指令、缩头态、系统未激活或下板链路超时时，模块向三路电调发送 `Relax()`（0 mA 自由滑行）并清零就绪计时；允许起转时下发 `fric_target_rpm`，三路均在线且转速保持在 `fric_target_rpm ± fric_rpm_tol`（同时不低于 `0.5 * fric_target_rpm`）累计满 `fric_ready_ms` 后置位 `FLAG_FRIC_READY`。发射仲裁通过 `FLAG2_RAW_FIRE_REQ` 透传原始扳机意愿，而有效击发命令 `shoot_cmd` 要求处于 `NECK_STAND`、下板链路保鲜，且满足 `CMD::FireMode::MANUAL`、非自瞄状态或 `aim_target_accepted` 之一；主循环出口还会再次依据 `fric_ready`、`neck_fire_safe`、下板链路保鲜与 `system_active` 对 `ShootCmd::FIRE` 做安全降级。

System activation (`system_active`) requires `Mode::ENABLE`, `Mode::CLIMB_ON` inactive, fresh and finite IMU Euler and gyro data within `imu_timeout_ms`, and valid Pitch and Neck motor feedback. Whenever any condition fails, the module calls `Relax()` on the Pitch and Neck motors, resets PID and `GimbalMbc` observer states, and tracks current IMU and joint feedback for bumpless re-enable.

Under `Mode::NECK_STAND`, the auto-aim path activates when `CMD::Mode::CMD_AUTO_CTRL` and `cmd.GetAIGimbalStatus()` are both true. Input and feedback polarities follow `pit_imu_reverse` and `yaw_imu_reverse`; targets within `ai_yaw_safe_gate` set `aim_target_accepted`, update slew-limited setpoints, and extract clamped velocity and acceleration feedforward, whereas manual mode integrates stick commands at `manual_yaw_rate` and `manual_pit_rate`. Mode switches between manual and AI, as well as entry into `Mode::NECK_LAY`, snap setpoints to the live IMU attitude. The Pitch setpoint is clamped by both `[pit_min_angle, pit_max_angle]` and the relative joint bounds `[pit_joint_min, pit_joint_max]`. When `mbc.enable_pit` is true and `GimbalMbc::Valid(param.mbc)` holds, Pitch runs `GimbalMbc` with gravity term `-pit_lc * std::sin(ins_pit + pit_theta)` and `GimbalMbc::Reference` feedforward normalized by `2.223f`; otherwise it falls back to `pid_pit_angle` and `pid_pit_omega` cascade PID plus `pit_gravity_ff`.

Neck motion uses an interlocked ramp planner. `Mode::NECK_STAND` ramps directly to `neck_stand_pos`. `Mode::NECK_LAY` commands Pitch to `pit_lay_safe_angle` and latches retraction to `neck_lay_pos` only once Pitch lies within `pit_lay_safe_angle ± pit_lay_tol`, lower-board status is fresh within `base_status_timeout_ms`, and (when `check_yaw_align_on_lay` is true) lower-board Yaw sits within `yaw_shrink_zero ± yaw_lay_tol`. When `system_active` holds and neck position reaches `0.95 rad`, `FLAG2_YAW_LOCK_REL` latches (clearing below `0.88 rad`), pinning target Yaw to live IMU Yaw so the lower board locks Yaw relative zero and routing operator Yaw stick input to `HelmCtrlSync::vw_rads` while `NECK_LAY` is active. The DM4310 Neck motor uses `MODE_POSITION` when `neck_use_pos_mode` is true or cascade PID over `MODE_MIT` otherwise, driven through `HelmInfantry::DriveDMMotorCmd` for over-temperature (> 90 °C) disable, enable, and fault recovery.

All three `VescMotor` ESCs are supervised every 5 ms. When stopped, stowed, inactive, or disconnected from the lower board, `Relax()` commands 0 mA freewheel coasting and resets the dwell timer; when spinning is allowed, all three ESCs receive `fric_target_rpm` and assert `FLAG_FRIC_READY` once online within `fric_target_rpm ± fric_rpm_tol` (and at least `0.5 * fric_target_rpm`) for `fric_ready_ms`. Raw trigger pull is reported via `FLAG2_RAW_FIRE_REQ`, while `shoot_cmd` permits firing only under `NECK_STAND` with fresh base status and either `CMD::FireMode::MANUAL`, non-AI mode, or `aim_target_accepted`, followed by a final downgrade of `ShootCmd::FIRE` unless `fric_ready`, `neck_fire_safe`, `base_fresh`, and `system_active` all hold.

### 事件模式 ID / EventBinder Mode IDs

| 模式类别 | 枚举值 | 数值 | 作用 | Effect |
| --- | --- | --- | --- | --- |
| 使能 | `Mode::RELAX` / `Mode::ENABLE` | `0` / `1` | 释放上板与发射 / 允许上板闭环 | Disarm upper and launcher / arm upper control |
| 颈部 | `Mode::NECK_LAY` / `Mode::NECK_STAND` | `0x10` / `0x11` | 缩头收拢 / 抬头作战 | Stow neck pose / extend combat pose |
| 底盘 | `Mode::CHASSIS_RELAX` / `FOLLOW` / `INDEPENDENT` / `ROTOR` | `0x20`..`0x23` | 写入 `HelmCtrlSync` 透传至下板 | Relayed to `HalfHelmBase` via `HelmCtrlSync` |
| 发射 | `Mode::SHOOT_STOP` / `SHOOT_READY` / `SHOOT_FIRE` | `0x30`..`0x32` | 停转 / 起转待发 / 连续击发 | Stop / spin up ready / continuous fire |
| 其他 | `Mode::CLIMB_OFF` / `Mode::CLIMB_ON` / `Mode::UI_REFRESH` | `0x40`..`0x42` | 退出或进入爬坡互锁 / 单拍 UI 刷新 | Clear or set climb interlock / one-shot UI pulse |

## 3. 构造接口 / Constructor

```cpp
HalfHelmHead(Motor& motor_pit,
             Motor& motor_neck,
             VescMotor& fric_0,
             VescMotor& fric_1,
             VescMotor& fric_2,
             CMD& cmd,
             const Param& param = {})
```

构造函数的依赖参数如下：

- `motor_pit`（`Motor&`）：Pitch 轴 GM6020 电机实例。
- `motor_neck`（`Motor&`）：颈部伸缩 DM4310 电机实例。
- `fric_0`、`fric_1`、`fric_2`（`VescMotor&`）：三路 VESC 摩擦轮电调驱动实例。
- `cmd`（`CMD&`）：遥控与上位机控制指令仲裁实例。

Constructor dependency arguments:

- `motor_pit` (`Motor&`): Pitch GM6020 motor instance.
- `motor_neck` (`Motor&`): Neck DM4310 motor instance.
- `fric_0`, `fric_1`, `fric_2` (`VescMotor&`): Three VESC friction-wheel ESC driver instances.
- `cmd` (`CMD&`): Command arbitration hub instance.

`param`（`HalfHelmHeadParam`）提供控制、互锁与话题配置参数：

- Pitch 控制参数：`pid_pit_angle`（默认 `{1.0f, 10.0f, 0.0f, 0.0f, 0.0f, 10.0f, false}`）、`pid_pit_omega`（默认 `{1.0f, 0.35f, 1.0f, 0.0f, 0.3f, 0.9f, false}`）、`pit_gravity_ff`（默认 `0.0f`）、`pit_lc`（默认 `0.0f`）、`pit_theta`（默认 `0.0f`）与 `mbc`（`GimbalMbc::Param`，默认全零关闭）。
- Neck 与互锁参数：`pid_neck_angle`、`pid_neck_omega`、`neck_mit_kp`（`0.0f`）、`neck_mit_kd`（`0.0f`）、`neck_use_pos_mode`（`true`）、`pit_zero`（`0.0f`）、`pit_min_angle`（`-0.50f`）、`pit_max_angle`（`0.18f`）、`pit_joint_min`（`-1.20f`）、`pit_joint_max`（`1.20f`）、`pit_lay_safe_angle`（`0.0f`）、`pit_lay_tol`（`0.06f`）、`neck_stand_pos`（`0.0f`）、`neck_lay_pos`（`1.10f`）、`neck_done_tol`（`0.05f`）、`neck_ramp_rate`（`1.88f`）、`interlock_timeout_ms`（`3000U`）、`yaw_shrink_zero`（`0.391506672f`）、`yaw_lay_tol`（`0.12f`）与 `check_yaw_align_on_lay`（`true`）。
- 速率、极性与底盘映射参数：`manual_yaw_rate`（`3.0f`）、`manual_pit_rate`（`1.5f`）、`ai_yaw_rate`（`6.0f`）、`ai_pit_rate`（`3.0f`）、`ai_yaw_safe_gate`（`1.5708f`）、`ai_ff_omega_limit`（`8.0f`）、`ai_ff_accel_limit`（`80.0f`）、`pit_imu_reverse`（`false`）、`yaw_imu_reverse`（`false`）、`max_vx_mps`（`3.0f`）、`max_vy_mps`（`3.0f`）与 `max_vw_rads`（`5.0f`）。
- 摩擦轮、超时与线程参数：`fric_target_rpm`（`8000.0f`）、`fric_rpm_tol`（`1200.0f`）、`fric_ready_ms`（`300U`）、`feed_rate_hz`（`10.0f`）、`imu_timeout_ms`（`20U`）、`base_status_timeout_ms`（`50U`）、`task_stack_depth`（`2048U`）、`thread_priority`（`LibXR::Thread::Priority::HIGH`）以及各 Topic 名称字段。

The `param` (`HalfHelmHeadParam`) structure configures control, interlock, and topic settings:

- Pitch control: `pid_pit_angle`, `pid_pit_omega`, `pit_gravity_ff` (`0.0f`), `pit_lc` (`0.0f`), `pit_theta` (`0.0f`), and `mbc` (`GimbalMbc::Param`, zero-initialized disabled by default).
- Neck and interlock: `pid_neck_angle`, `pid_neck_omega`, `neck_mit_kp` (`0.0f`), `neck_mit_kd` (`0.0f`), `neck_use_pos_mode` (`true`), `pit_zero` (`0.0f`), `pit_min_angle` (`-0.50f`), `pit_max_angle` (`0.18f`), `pit_joint_min` (`-1.20f`), `pit_joint_max` (`1.20f`), `pit_lay_safe_angle` (`0.0f`), `pit_lay_tol` (`0.06f`), `neck_stand_pos` (`0.0f`), `neck_lay_pos` (`1.10f`), `neck_done_tol` (`0.05f`), `neck_ramp_rate` (`1.88f`), `interlock_timeout_ms` (`3000U`), `yaw_shrink_zero` (`0.391506672f`), `yaw_lay_tol` (`0.12f`), and `check_yaw_align_on_lay` (`true`).
- Rates, polarities, and chassis bounds: `manual_yaw_rate` (`3.0f`), `manual_pit_rate` (`1.5f`), `ai_yaw_rate` (`6.0f`), `ai_pit_rate` (`3.0f`), `ai_yaw_safe_gate` (`1.5708f`), `ai_ff_omega_limit` (`8.0f`), `ai_ff_accel_limit` (`80.0f`), `pit_imu_reverse` (`false`), `yaw_imu_reverse` (`false`), `max_vx_mps` (`3.0f`), `max_vy_mps` (`3.0f`), and `max_vw_rads` (`5.0f`).
- Friction wheels, timeouts, and thread: `fric_target_rpm` (`8000.0f`), `fric_rpm_tol` (`1200.0f`), `fric_ready_ms` (`300U`), `feed_rate_hz` (`10.0f`), `imu_timeout_ms` (`20U`), `base_status_timeout_ms` (`50U`), `task_stack_depth` (`2048U`), `thread_priority` (`LibXR::Thread::Priority::HIGH`), and topic name strings.

## 4. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 用途 | Purpose |
| --- | --- | --- | --- | --- |
| Subscribe | `gimbal_cmd` | `CMD::GimbalCMD` | 手动云台角速率或自瞄目标角度与前馈输入 | Manual gimbal rates or AI setpoints and feedforward |
| Subscribe | `chassis_cmd` | `CMD::ChassisCMD` | 遥控平动与旋转指令，缩放后写入 `HelmCtrlSync` | Scaled RC chassis velocity commands for `HelmCtrlSync` |
| Subscribe | `launcher_cmd` | `CMD::LauncherCMD` | 扳机击发状态 `isfire` 与来源模式 `fire_mode` | Trigger `isfire` state and `fire_mode` source selector |
| Subscribe | `gimbal_euler` | `LibXR::EulerAngle<float>` | 头部 IMU 欧拉角输入 | Head IMU Euler angles |
| Subscribe | `gimbal_gyro` | `Eigen::Matrix<float, 3, 1>` | 头部 IMU 三轴角速度输入 | Head IMU 3-axis angular rate |
| Subscribe | `helm_base_status` | `HelmInfantry::HelmBaseStatus` | 下板 Yaw 位置、在线标志、发弹计数与裁判快照 | Lower-board Yaw position, online flags, shot count, and referee snapshot |
| Publish | `helm_ctrl_sync` | `HelmInfantry::HelmCtrlSync` | 1 kHz 上板至下板控制同步快照 | 1 kHz upper-to-lower control synchronization frame |
| Publish | `pitchmotor_angle` | `float` | 相对于 `pit_zero` 的 Pitch 关节角（rad） | Pitch joint angle relative to `pit_zero` (rad) |
| Publish | `launcher_bullet_count` | `uint16_t` | 转发自下板的累计估算发弹数 | Relayed lower-board cumulative estimated shot count |
| Publish | `robot_game_ref` | `RefereeTypes::RobotGameRefereePack` | 下板裁判链路在线时转发的比赛与弹速状态 | Relayed game status and bullet speed when referee is online |

## 5. 配置示例 / Configuration Example

以下节选自配置中的 `HalfHelmHead` 实例，先由 `xrobot instance add` 生成框架再填入标定参数；其余默认字段从略：

The following excerpt shows a `HalfHelmHead` instance generated by `xrobot instance add` with calibrated parameters filled in and unchanged defaults omitted:

```yaml
  - module: SCNU-Vanguard/HalfHelmHead
    id: helm_head
    args:
      - motor_pit: motor_pit
      - motor_neck: motor_neck
      - fric_0: fric_0
      - fric_1: fric_1
      - fric_2: fric_2
      - cmd: cmd
      - param:
          pid_pit_angle: '{1.0f, 8.0f, 0.0f, 0.0f, 0.0f, 10.0f, false}'
          pid_pit_omega: '{1.0f, 0.10f, 0.15f, 0.0f, 0.3f, 0.9f, false}'
          pid_neck_angle: '{1.0f, 12.0f, 0.0f, 0.0f, 0.0f, 10.0f, false}'
          pid_neck_omega: '{1.0f, 3.0f, 20.0f, 0.0f, 0.1f, 4.0f, false}'
          neck_use_pos_mode: true
          pit_zero: 0.70f
          pit_min_angle: -0.65f
          pit_max_angle: 0.80f
          pit_joint_min: -1.10f
          pit_joint_max: 1.10f
          pit_lay_safe_angle: 0.15f
          pit_lay_tol: 0.12f
          pit_gravity_ff: 0.10f
          neck_stand_pos: 0.0f
          neck_lay_pos: 1.30f
          neck_done_tol: 0.10f
          neck_ramp_rate: 1.88f
          yaw_shrink_zero: 1.164f
          yaw_lay_tol: 0.12f
          check_yaw_align_on_lay: true
          pit_imu_reverse: true
          fric_target_rpm: 8000.0f
          fric_rpm_tol: 1200.0f
          fric_ready_ms: 300U
          feed_rate_hz: 10.0f
          pit_lc: 0.23849f
          pit_theta: -1.8119f
          mbc:
            enable_pit: true
            enable_yaw: false
            j_pit: 0.006567f
            pit_kp: 324.0f
            pit_kd: 28.8f
            pit_wo: 30.0f
            pit_wmax: 8.0f
            pit_b: 0.00733f
            fric_eps: 0.15f
            pit_torque_max: 2.0f
            # ...
```

## 6. 依赖与硬件 / Dependencies and Hardware

`HalfHelmHead` 依赖 `QDU-Robomaster/Motor`、`QDU-Robomaster/CMD`、`QDU-Robomaster/Referee`、`SCNU-Vanguard/VescMotor` 与 `SCNU-Vanguard/NeckGimbal` 模块，以及 `LibXR` 与 `Eigen`。同目录的 `HelmProtocol.hpp` 定义跨板结构 `HelmCtrlSync` 与 `HelmBaseStatus`（单帧载荷不超过 46 字节，对应 `SharedTopicFDCAN` 单帧预算）以及达妙电机驱动辅助函数 `HelmInfantry::DriveDMMotorCmd`。硬件上需连接 1 颗 GM6020 Pitch 电机、1 颗 DM4310 颈部电机、3 路 VESC 摩擦轮电调、发布 `gimbal_euler` 与 `gimbal_gyro` 的头部 IMU，以及通过 CAN-FD 通信的下板实例 `HalfHelmBase`。

`HalfHelmHead` depends on `QDU-Robomaster/Motor`, `QDU-Robomaster/CMD`, `QDU-Robomaster/Referee`, `SCNU-Vanguard/VescMotor`, and `SCNU-Vanguard/NeckGimbal`, together with `LibXR` and `Eigen`. The sibling header `HelmProtocol.hpp` defines `HelmCtrlSync` and `HelmBaseStatus` (each capped at 46 bytes for single-frame `SharedTopicFDCAN` transport) and `HelmInfantry::DriveDMMotorCmd`. Hardware requirements are one GM6020 Pitch motor, one DM4310 Neck motor, three VESC friction ESCs, a head IMU publishing `gimbal_euler` and `gimbal_gyro`, and a `HalfHelmBase` instance linked over CAN-FD.
