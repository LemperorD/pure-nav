# 2027 哨兵电控 v5 协议集成、固件断点审计与台架联调指南

## 1. 审计范围与核心结论

本文档基于静态源码逐字节审计与仿真双画像回归，对照以下三个代码基线建立上位机与双板电控的接口合同：

- **上位机仓库**：`pure-nav`（`src/driver/serial_driver/include/sentry_protocol.hpp`、`sentry_feedback.{hpp,cpp}`）
- **上板固件（Board 1 / 云台与上位机通信）**：`damiao_board_learning` 提交 `7e0e95c`（`2027_Sentry_Board_1/Protocol/Src/Protocol_UpperComputer.c`、`Device/Src/TDF.c`、`BSP/Src/BSP_BoardCommunication.c`）
- **下板固件（Board 2 / 全向底盘）**：`27-sentry_-chassis_-dmboard2` 提交 `134a2d0`（`BSP/Src/BSP_BoardCommunication.c`、`Apps/Src/Omni_Chassis.c`）

**核心结论（[源码事实]）**：

1. **二进制协议完全对齐**：v5 协议（帧头 `0x42 0x52 0x05`）77 B 下行全部 26 个标量字段、243 B 上行全部 33 个标量字段与 138 B 保留区偏移，以及全部 256 项 DJI CRC8 查表（初值 `0xFF`、反射多项式 `0x8C`）两端 100% 一致，已通过独立 Python 黄金向量验证（`src/test/test_driver/sentry_vectors.py --check`）。
2. **当前电控底盘速度链路存在源码级断点**：在未完成双板固件联调修复前，**禁止将上位机切出 `monitor_only: true` 向实车下发非零底盘速度命令**。

## 2. v5 协议帧格式与约束

### 2.1 下行帧（上位机 → MCU，77 字节，小端 `pack(1)`）

| 偏移 (B) | 字段 | 类型 | 单位与语义 |
|---:|---|---|---|
| 0–3 | `frame_header1/2`, `protocol_version`, `data_size` | `uint8[4]` | `0x42, 0x52, 0x05, 72` |
| 4–7 | `friction_wheel_enable`, `fire`, `deform_control`, `chassis_controllable` | `uint8[4]` | `chassis_controllable`: `1` 仅锁平移（仍允许小陀螺），`2` 上位机控制 |
| 8–19 | `displacement_target_velocity_{x,y,yaw}` | `float[3]` | 大 Yaw 云台 FLU 表达（m/s, m/s, rad/s） |
| 20–75 | `yaw_big` (17 B)、`roll` (13 B)、`yaw_small` (13 B)、`pitch` (13 B) | 混合 | 每轴含 `mode` (`1` 力矩 / `2` 力矩+PID)、目标位置（大 Yaw 为 `double` 连续多圈）、目标速度与力矩 |
| 76 | `crc8` | `uint8` | 覆盖前 76 字节 |

**安全注意**：`chassis_controllable = 1` 在当前上板逻辑中仅置零平移分量而不禁止旋转，因此**不能单独作为急停命令**；安全停车必须同时将 \((v_x, v_y, \omega_z)=(0,0,0)\) 并确认底盘跟随与遥控接管状态。

### 2.2 上行帧（MCU → 上位机，243 字节，小端 `pack(1)`）

| 偏移 (B) | 字段 | 类型 | 单位与语义 |
|---:|---|---|---|
| 0–3 | `frame_header1/2`, `protocol_version`, `data_size` | `uint8[4]` | `0x42, 0x52, 0x05, 238` |
| 4–7 | `bullet_velocity` | `float` | 弹速，m/s |
| 8–63 | `yaw_big` (17 B)、`roll` (13 B)、`yaw_small` (13 B)、`pitch` (13 B) | 混合 | 位置（大 Yaw 为 `double` 连续多圈 rad）、速度 rad/s、归一化力矩、温度 ℃ |
| 64–99 | `chassis_imu_{yaw,omega,omega_x,omega_y,omega_z,quaternion_{w,x,y,z}}` | `float[9]` | 独立底盘 IMU（经 CAN2 转发，更新率低于 USB 发送频率） |
| 100–103 | `mark`, `color`, `auto_aim_switch`, `gimbal_controllable` | `uint8[4]` | `mark` 模 256 递增仅作丢帧计数；`gimbal_controllable`: `1` 电控，`2` 上位机 |
| 104–241 | `reserved_telemetry` | `uint8[138]` | 裁判系统数据保留区；上位机仅原样保留字节，不把默认 0 视为有效裁判量测 |
| 242 | `crc8` | `uint8` | 覆盖前 242 字节 |

### 2.3 传输带宽与串口参数

**[数学推导]** 上板 `Task_CommunicateWithPC.c` 以 `osDelay(2)`（标称 500 Hz）通过 USB CDC HS 发送 243 B 上行帧，净数据速率为：

$$
243\,\text{B} \times 500\,\text{Hz} = 121\,500\,\text{B/s}.
$$

若经真实 UART 8N1（10 bit/B）承载至少需 \(1\,215\,000\,\text{baud}\)，因此 921600 baud 真实串口不足以无丢帧承载 500 Hz 全速上行；实际使用 USB CDC 时虚拟波特率不限制 USB 吞吐。上位机已统一 `serial_driver` 与 `src/app/driver.cpp` CLI `--baud` 白名单（支持至 `460800` / `921600`，单测 `driver_configuration` 与 `app_driver_config` 已覆盖）。

## 3. 双板固件速度链路断点清单

**[源码事实]** 对 Board 1 (`7e0e95c`) 与 Board 2 (`134a2d0`) 的端到端追踪暴露以下必须与电控组联合闭环的断点：

| 优先级 | 固件位置 | 源码现象 | 工程后果 |
|---|---|---|---|
| **P0** | Board 1 `BSP_BoardCommunication.c` (`0x11F`) | `bit 1` (`AutoAimFlag`) 与 `bit 4` (`Total_Or_Partial_Flag`) 被注释，仅发送 `ChassisFollowFlag` | Board 2 收到的 `upper_com_ctrl_flag` 恒为 0，全自动分支不可达 |
| **P0** | Board 2 `Omni_Chassis.c` (`Set_Chassis_Speed`) | 全自动分支读取 `big_yaw_coordinate_{vx,vy,vz}`，全工程无任何活动赋值路径 | 即使修复 `0x11F` 标志，全自动分支仍恒输出零速 |
| **P0** | Board 2 `Omni_Chassis.c`（回退分支） | 回退分支执行 `vx=-vx, vy=-vy, wz=-vw/300`，且全向轮运动学仍按 mm/s 解算 | 物理线速度缩小 \(1000\times\)、角速度缩小 \(300\times\) |
| **P0** | Board 2 底盘跟随逻辑 | 底盘跟随模式可能叠加内部生成角速度 | 下发 \((0,0,0)\) 不自动保证底盘绝对静止 |
| **P1** | 双板 CAN (`0x10F` / `0x14F`) 与 USB 上行 | `vx/vy` 与 `wz/bigYaw` 分帧无统一时间戳；v5 上行无 MCU 采样时间戳 | 高速小陀螺下存在跨拍与时间不确定度 |

### `SimMcu` 双画像回归实测（E4-Switch）

**[仿真实测]** 在 `run/experiments/vehicle_frames_20261226/` 中，使用 `SimMcu` 的 `si_contract` 与 `firmware_snapshot` 对同一上位机下行指令做对比：

| 挂载 | 画像 | `0x11F` 缺标志比例 | 进入全自动分支比例 | 落入回退分支比例 | 实测线速度比 | 实测角速度比 | 同周期位移 (m) |
|---|---|---:|---:|---:|---:|---:|---:|
| `chassis` | `si_contract` | — | — | — | \(1.000\) | \(1.000\) | \(0.4055\) |
| `chassis` | `firmware_snapshot` | \(100\%\) | \(0\%\) | \(100\%\) | \(0.001\) | \(0.00333\) | \(0.00044\) |
| `gimbal` | `si_contract` | — | — | — | \(1.000\) | \(1.000\) | \(0.4055\) |
| `gimbal` | `firmware_snapshot` | \(100\%\) | \(0\%\) | \(100\%\) | \(0.001\) | \(0.00333\) | \(0.00044\) |

该实测复现了旧回退分支下 \(1/1000\) 线速度与 \(1/300\) 角速度衰减，证明在电控统一改为 SI 单位并在轮速解算前执行唯一一次单位转换之前，上位机必须默认维持 `config/vehicle_frames.yaml` 中的 `monitor_only: true`。

## 4. 下行速度坐标变换与台架四角度验收

**[数学推导]** 设大 Yaw 相对底盘的逆时针夹角为 \(\theta = s_{\mathrm{yaw}}(q_{\mathrm{raw}}-q_{\mathrm{zero}})\)，底盘目标线速度 \(\mathbf v_B=[v_{Bx},v_{By}]^\mathsf T\)，则发往电控大 Yaw 云台 FLU 系的速度为：

$$
\mathbf v_G = \mathbf R_z(-\theta)\mathbf v_B = \begin{bmatrix} v_{Bx}\cos\theta + v_{By}\sin\theta \\ -v_{Bx}\sin\theta + v_{By}\cos\theta \end{bmatrix}, \qquad \omega_G = \omega_B.
$$

该公式仅使用大 Yaw 相对底盘角度，**禁止引入小 Yaw、相机朝向或世界航向**；且与 Board 2 `v_cloud_convertto_chassis()` 的顺时针角 \(\alpha\) 须满足标定关系 \(\alpha \equiv -\theta\;(\mathrm{mod}\;2\pi)\)。

### 实车架空轮子台架联调清单（[尚待确认]）

解除 `monitor_only: true` 前，必须在底盘架空状态下依次完成：

1. **只读监测验证**：`monitor_only: true` 下核对 243 B 上行 CRC8 零错误、大 Yaw 连续多圈旋转无跳变、零位与符号满足 FLU 逆时针为正；
2. **协议断点修复确认**：电控组确认 `0x11F` 标志、全自动速度变量赋值、SI 单位统一及底盘跟随解耦；
3. **四角度小速度验证**（期望底盘向前 \(\mathbf v_B=(0.2, 0)\,\text{m/s}\)）：

| 大 Yaw FLU 角 \(\theta\) | 上位机下发 \(\mathbf v_G\) (m/s) | 期望底盘轮系运动方向 |
|---:|---|---|
| \(0^\circ\) | \((+0.2,\; 0.0)\) | 沿底盘 \(+X\) 向前 |
| \(+90^\circ\) | \((0.0,\; -0.2)\) | 沿底盘 \(+X\) 向前 |
| \(-90^\circ\) | \((0.0,\; +0.2)\) | 沿底盘 \(+X\) 向前 |
| \(180^\circ\) | \((-0.2,\; 0.0)\) | 沿底盘 \(+X\) 向前 |

4. **断流与超时急停**：拔断 USB 后验证上位机在下一控制周期撤消非零指令，且下板看门狗在设定超时内归零四轮输出。
