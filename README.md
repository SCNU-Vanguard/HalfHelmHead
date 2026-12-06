# HalfHelmHead

## 1. 模块作用 / Purpose

`HalfHelmHead` 是 2026 半舵缩头步兵上板控制模块，负责 Pitch GM6020（支持 `GimbalMbc` 或串级 PID + 重力偏置前馈）与 Neck DM4310 缩伸机构在 1 kHz 下的安全互锁规划、3 路 `VescMotor` 摩擦轮 200 Hz（5 ms）转速监测与自由滑行控制，以及向 `HalfHelmBase` 以 1 kHz 周期发送 `HelmCtrlSync` 跨板同步帧，并将下板发回的发弹数与裁判关键字段转发到本地 Topic。

`HalfHelmHead` is the upper-board controller for the 2026 Half-Helm infantry. It runs a 1 kHz Pitch/Neck interlock loop, supervises three `VescMotor` friction ESCs at 200 Hz, publishes `HelmCtrlSync` snapshots to `HalfHelmBase`, and relays bullet counts and referee game snapshots back to the upper host.

## 2. 构造接口 / Constructor

```cpp
HalfHelmHead(Motor& motor_pit,
             Motor& motor_neck,
             VescMotor& fric_0,
             VescMotor& fric_1,
             VescMotor& fric_2,
             CMD& cmd,
             const Param& param = {})
```

### 依赖参数 / Dependencies

- `motor_pit` / `motor_neck` (`Motor&`)：Pitch GM6020 与 Neck DM4310 电机。 / Pitch and neck motors.
- `fric_0` / `fric_1` / `fric_2` (`VescMotor&`)：三路 VESC 摩擦轮电调驱动。 / Three VESC friction-wheel ESC drivers.
- `cmd` (`CMD&`)：遥控/自瞄状态源。 / Command source instance.

### 事件路由 / EventBinder Mode IDs

| 模式类别 | 枚举值 | 数值 | 说明 / Description |
| --- | --- | --- | --- |
| 使能 | `RELAX` / `ENABLE` | `0`, `1` | 急停释放 / 恢复使能 |
| 颈部 | `NECK_LAY` / `NECK_STAND` | `0x10`, `0x11` | 缩头 / 抬头 |
| 底盘 | `CHASSIS_RELAX` / `FOLLOW` / `INDEPENDENT` / `ROTOR` | `0x20..0x23` | 经 `HelmCtrlSync` 下传至半舵底盘 |
| 发射 | `SHOOT_STOP` / `SHOOT_READY` / `SHOOT_FIRE` | `0x30..0x32` | 停转 / 摩擦轮就绪 / 连续击发 |
| 其他 | `CLIMB_OFF` / `CLIMB_ON` / `UI_REFRESH` | `0x40..0x42` | 爬坡互锁与 UI 刷新脉冲 |

## 3. Topic

| 方向 / Direction | 默认名称 / Default Name | 类型 / Type | 说明 / Description |
| --- | --- | --- | --- |
| Subscribe | `gimbal_cmd` / `chassis_cmd` / `launcher_cmd` | `CMD::*` | 云台、底盘与扳机控制指令 |
| Subscribe | `gimbal_euler` / `gimbal_gyro` | `LibXR::EulerAngle<float>` / `Eigen::Vector3f` | 头部 IMU 姿态与角速度 |
| Subscribe | `helm_base_status` | `HelmInfantry::HelmBaseStatus` | 下板状态、发弹计数与裁判信息 |
| Publish | `helm_ctrl_sync` | `HelmInfantry::HelmCtrlSync` | 1 kHz 跨板同步快照 |
| Publish | `pitchmotor_angle` / `launcher_bullet_count` | `float` / `uint16_t` | Pitch 相对角与累计发弹数 |
| Publish | `robot_game_ref` | `RefereeTypes::RobotGameRefereePack` | 由下板经 CAN-FD 转发的裁判关键包 |

## 4. 配置示例 / Configuration Example

```yaml
modules:
  - module: SCNU-Vanguard/HalfHelmHead
    id: helm_head
    args:
      - motor_pit: motor_pit
      - motor_neck: motor_neck
      - fric_0: fric_0
      - fric_1: fric_1
      - fric_2: fric_2
      - cmd: cmd
```

## 5. 依赖与硬件 / Dependencies and Hardware

- **模块依赖 / Module dependencies**：`QDU-Robomaster/Motor`、`CMD`、`Referee`、`SCNU-Vanguard/VescMotor`、`SCNU-Vanguard/NeckGimbal`。
- **协议头文件 / Protocol header**：同目录下 `HelmProtocol.hpp` 定义 `HelmCtrlSync`、`HelmBaseStatus`（<= 46 B，CAN-FD 单帧直达）与 DM 状态机辅助函数。
