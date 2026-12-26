# 整车坐标系链、电控反馈驱动与雷达挂载运动学

## 1. 问题定义与工程背景

在 2027 哨兵平台上，激光雷达与惯性测量单元（MID360 刚体）可安装于**底盘刚体**（`chassis`）或**大 Yaw 云台**（`gimbal_big_yaw`），而相机进一步安装于四轴云台末端（`chassis -> gimbal_big_yaw -> gimbal_roll -> gimbal_small_yaw -> gimbal_pitch -> camera -> optical`）。由于 LIO 必须在其刚性连结的 IMU 坐标系 \(I\) 中估计位姿与速度，导航控制器与规划器必须在底盘坐标系 \(B\) 中执行控制，且下行底盘速度又须按大 Yaw 相对底盘角度旋转至云台参考系，系统需要一条由电控实际关节反馈驱动、带有严格时间历史与有效期门控的统一 \(\mathrm{SE}(3)\) 坐标系链路。

**证据等级标注**：本文区分以下证据性质：**[源码事实]**（对应具体文件与函数）、**[数学推导]**（刚体运动学解析推导）、**[仿真实测]**（Gazebo Sim 8 + 真实 Point-LIO + `SimMcu` 84 组 run，`run/experiments/vehicle_frames_20261226/`）与**[尚待确认]**（需实车台架/USB/CAN 联调确认）。

## 2. 坐标系定义与统一符号规范

全仓库采用右手坐标系 **FLU**（\(+X\) 前、\(+Y\) 左、\(+Z\) 上，正 Yaw 为绕 \(+Z\) 逆时针）。变换矩阵 \(\mathbf T_{AB}\in\mathrm{SE}(3)\) 统一表示将 \(B\) 系中的点映射至 \(A\) 系：

$$
\mathbf p^A = \mathbf R_{AB}\mathbf p^B + \mathbf t_{AB}, \qquad \mathbf T_{AC} = \mathbf T_{AB}\mathbf T_{BC}, \qquad \mathbf T_{BA} = \mathbf T_{AB}^{-1}.
$$

| 记号 | 坐标系 | 物理语义 | 单位约定 |
|---|---|---|---|
| \(W\) | `map` / `odom` | 全局地图或局部连续里程计参考系 | 平移 m，角度 rad |
| \(B\) | `chassis` / `base` | 底盘刚体导航参考系 | 线速度 m/s，角速度 rad/s |
| \(G, R, Y, P\) | `gimbal_big_yaw`, `gimbal_roll`, `gimbal_small_yaw`, `gimbal_pitch` | 四轴云台串联连杆系 | 关节角 rad（大 Yaw 连续多圈） |
| \(I, L\) | `lio_imu`, `lidar` | LIO 跟踪 IMU 与其刚体固连雷达 | 固定刚体外参 \(\mathbf T_{IL}\) |
| \(C, O\) | `camera_link`, `camera_optical` | 相机机械系与光学系（\(+X\) 右、\(+Y\) 下、\(+Z\) 前） | 时间戳 ns（单调时钟） |

相机光学系到 FLU 机械系的标称旋转为：

$$
\mathbf R_{\mathrm{FLU},O} = \begin{bmatrix} 0 & 0 & 1 \\ -1 & 0 & 0 \\ 0 & -1 & 0 \end{bmatrix}.
$$

两种雷达挂载路径严格互斥：同一会话内 `lio_imu` 仅有一个父坐标系（`chassis` 或 `gimbal_big_yaw`），且**严禁将独立底盘 `chassis_imu` 作为云台雷达 LIO 的惯性输入**（**[源码事实]** `src/simulation/backends/gazebo_sim/gazebo_sim.cpp` 独立维护 `front_mid360_imu` 与 `chassis_imu` 队列）。

## 3. 两种雷达挂载构型的精确运动学推导

**[数学推导]** 设 LIO 在扫描时刻 \(t\) 输出刚体 IMU 位姿 \(\mathbf T_{WI}(t)\)、世界系线速度 \(\mathbf v_{WI}^W(t)\) 与 IMU 系角速度 \(\boldsymbol\omega_{WI}^I(t)\)；同一时刻由电控反馈历史与标定给出底盘在 IMU 系中的变换 \(\mathbf T_{IB}(t)=(\mathbf R_{IB},\mathbf r)\)（记 \(\mathbf r=\mathbf t_{IB}\)）以及相对运动导数 \(\dot{\mathbf r}^I=\frac{d\mathbf r}{dt}\)、\(\boldsymbol\omega_{IB}^I\)。则底盘位姿为：

$$
\mathbf T_{WB}(t) = \mathbf T_{WI}(t)\mathbf T_{IB}(t), \qquad \mathbf p_{WB}(t) = \mathbf p_{WI}(t) + \mathbf R_{WI}(t)\mathbf r(t).
$$

对位置求时间导数，利用 \(\dot{\mathbf R}_{WI} = \mathbf R_{WI}[\boldsymbol\omega_{WI}^I]_\times\)，得到底盘世界系线速度与底盘系角速度的通用恢复公式：

$$
\mathbf v_{WB}^W = \mathbf v_{WI}^W + \mathbf R_{WI}\bigl(\boldsymbol\omega_{WI}^I\times\mathbf r + \dot{\mathbf r}^I\bigr),
$$

$$
\boldsymbol\omega_{WB}^B = \mathbf R_{IB}^\mathsf T\bigl(\boldsymbol\omega_{WI}^I + \boldsymbol\omega_{IB}^I\bigr).
$$

### 3.1 底盘刚体安装（`lidar_mount: chassis`）

底盘、雷达与 LIO IMU 同属单一刚体，\(\mathbf T_{BI}\) 为标定常量，因此 \(\dot{\mathbf r}^I=\mathbf 0\) 且 \(\boldsymbol\omega_{IB}^I=\mathbf 0\)。但只要存在非零偏心杆臂 \(\mathbf r\neq\mathbf 0\)，仍必须保留切向速度项 \(\mathbf R_{WI}(\boldsymbol\omega_{WI}^I\times\mathbf r)\)：当偏心距 \(r=0.2\,\text{m}\)、自旋角速度 \(\omega=4\,\text{rad/s}\) 时，该项达 \(0.8\,\text{m/s}\)，忽略将直接污染底盘线速度估计。

### 3.2 云台安装与多关节祖先链（`lidar_mount: gimbal`）

对安装于第 \(m\) 级关节之后的 LIO IMU，设其全部祖先旋转关节 \(j\in\{1,\dots,m\}\) 的有效关节角与角速度满足 \(q_j = s_j(q_{\mathrm{raw},j}-q_{0,j})\)、\(\dot q_j = s_j\dot q_{\mathrm{raw},j}\)（\(s_j\in\{-1,+1\}\)），第 \(j\) 个关节轴在底盘系 \(B\) 中的单位方向与轴上原点分别为 \(\mathbf z_j^B\) 与 \(\mathbf a_j^B\)。记 \(\mathbf Q=\mathbf R_{BI}\)、\(\mathbf p=\mathbf p_{BI}\)，则 IMU 相对底盘的角速度与原点速度（在 \(B\) 系表达）为：

$$
\boldsymbol\lambda = \sum_{j=1}^{m} \mathbf z_j^B \dot q_j, \qquad \dot{\mathbf p}_{BI} = \sum_{j=1}^{m} \bigl[\mathbf z_j^B \times (\mathbf p_{BI} - \mathbf a_j^B)\bigr]\dot q_j.
$$

由逆变换 \(\mathbf R_{IB}=\mathbf Q^\mathsf T\)、\(\mathbf r=-\mathbf Q^\mathsf T\mathbf p\) 及其求导 \(\dot{\mathbf Q} = [\boldsymbol\lambda]_\times\mathbf Q\) 可得精确解析式：

$$
\boldsymbol\omega_{IB}^I = -\mathbf Q^\mathsf T\boldsymbol\lambda, \qquad \dot{\mathbf r}^I = \mathbf Q^\mathsf T\bigl(\boldsymbol\lambda\times\mathbf p_{BI} - \dot{\mathbf p}_{BI}\bigr).
$$

**单轴特例检验**：对单一大 Yaw 轴，\(\mathbf p_{BI}=\mathbf a+\mathbf H\mathbf d\) 且 \(\dot{\mathbf p}_{BI}=\boldsymbol\lambda\times(\mathbf H\mathbf d)\)，代入化简得 \(\dot{\mathbf r}^I = \mathbf Q^\mathsf T(\boldsymbol\lambda\times\mathbf a)\)。当底盘参考原点位于大 Yaw 旋转轴上（\(\mathbf a=\mathbf 0\)）时，即使 IMU 相对云台轴存在偏心 \(\mathbf d\neq\mathbf 0\)，仍有 \(\dot{\mathbf r}^I=\mathbf 0\)——偏心效应已完整体现在 \(\boldsymbol\omega_{WI}^I\times\mathbf r\) 中，不可重复补偿。

## 4. 软件架构、时间同步与安全门控

**[源码事实]** 统一整车坐标链严格分层，保持 `pure_nav_geometry` 零协议依赖：

| 模块 | 源码位置 | 核心职责 |
|---|---|---|
| 协议反馈解码 | `src/driver/serial_driver/{include,src}/sentry_feedback.{hpp,cpp}` | 243B v5 上行包解码为 `McuFeedback`；大 Yaw 连续多圈；非有限值拒止；无效底盘 IMU 清除 `kChassisImuValid` 而不伪造单位四元数；`mark` 模 256 丢帧统计 |
| 整车帧历史与快照 | `src/common/geometry/vehicle_frame_state.{hpp,cpp}` | `McuFeedbackHistory`（`std::shared_mutex` 有界 2 s 历史、二分查找、线插值 + 同半球 SLERP、禁止跨 session / 超 `max_gap_ns` 外推）与 `VehicleFrameState`（不可变单时刻 `FrameSnapshot`） |
| 导航适配器与切换器 | `src/navigation/nav_common/runtime/vehicle_adapter.{hpp,cpp}` | `applyTrackingFromBase()` 统一位姿/速度恢复；`VehicleAdapter` 生成 `TrackingFromBase` 与下行安全门控；`MountCoordinator` 静态安全切换状态机 |
| 仿真统一电控 | `src/simulation/bridge/sim_mcu.{hpp,cpp}` | 由 Gazebo 关节与 `chassis_imu` 打包标准 243B v5 上行帧 + DJI CRC8，经延迟/抖动/丢包/乱序队列交付 `SentryFrameParser`，支持 `si_contract` 与 `firmware_snapshot` 双画像 |
| 配置文件 | `config/vehicle_frames.yaml`、`config/navigation.yaml` | 实车默认 `monitor_only: true`；支持 `frames.vehicle_file` 与 `frames.source`（向后兼容旧配置） |

### 4.1 反馈新鲜度与角度误差预算

v5 协议不含 MCU 硬件采样时间戳（`mark` 仅作模 256 发送计数），采样时刻由接收单调时钟与标定传输延迟估计：\(t_{\mathrm{sample}} = t_{\mathrm{receive}} - \hat\tau_{\mathrm{transport}}\)，同时保留 `uncertainty_ns`。控制线程调用 `VehicleAdapter::fillChassisCommand()` 时执行四重硬门控：

1. 若 `monitor_only == true`，强制零速并拒绝下发；
2. 若反馈缺失、超时（\(t_{\mathrm{now}}-t_{\mathrm{sample}}>\Delta t_{\max}\)）或时间无效，立即零速撤销；
3. 计算下行大 Yaw 旋转角度误差上界：

$$
\delta\theta = |\dot\theta|\bigl(\Delta t_{\mathrm{age}} + \sigma_t\bigr) \le \epsilon_\theta \quad (\text{默认 }\epsilon_\theta=0.03\,\text{rad}).
$$

超限时拒绝下发非零底盘速度，避免高速小陀螺叠加大延迟导致平移方向严重偏转。

### 4.2 运行时静态安全切换（`MountCoordinator`）

挂载切换仅允许在满足以下全部条件后触发：底盘平移速度 \(<0.02\,\text{m/s}\)、角速度 \(<0.05\,\text{rad/s}\) 连续保持 \(\ge 0.5\,\text{s}\)，且目标标定/设备标识匹配。进入 `kReinitializing` 后必须撤销旧控制命令、递增 `session`、重置反馈历史与 LIO 会话，等待新会话跟踪有效后方返回 `kReady`。

## 5. 单元测试与 E4 仿真实测结果

### 5.1 数学正确性与数值差分验证（`test_vehicle_frame_state` / `test_vehicle_adapter`）

- **1000 组随机四轴关节状态中心差分**（步长 \(h=10^{-5}\,\text{s}\)）：平移相对导数 \(\|\dot{\mathbf r}_{\mathrm{num}}-\dot{\mathbf r}_{\mathrm{analytic}}\|<10^{-5}\,\text{m/s}\)，相对角速度经 \(\mathrm{SO}(3)\) 对数映射验证误差 \(<10^{-5}\,\text{rad/s}\)。
- **小陀螺稳向反例**：底盘自旋 \(\omega_B=+2\,\text{rad/s}\)、大 Yaw 相对底盘反向稳向 \(\dot\theta=-2\,\text{rad/s}\)（使 \(\omega_I\approx 0\)），经 `applyTrackingFromBase()` 恢复得到 \(\omega_B=+2\,\text{rad/s}\)（误差 \(<10^{-6}\,\text{rad/s}\)）。
- **边界覆盖**：0°/±90°/180°、大 Yaw 连续 10 圈、±\(\pi\) 接缝、四元数双覆盖符号翻转、非零杆臂、非平行安装轴、编码器重启（session 切换）、时间回退、插值空洞、超时撤销、四轴 SDF 仿真闭环（`test_four_axis_simulation`）。

### 5.2 E4-Kin 无噪声运动学闭环（`--localization imu_fixture`，14 组）

**[仿真实测]** 产物：`run/experiments/vehicle_frames_20261226/report.md`（代码基线 `0e58a39` + E4）。覆盖 `chassis` / `gimbal` × 7 工况（`static`、`straight`、`spin2`、`spin4`、`translate_spin`、`gimbal_sweep`、`slope` 最大倾角 \(6.876^\circ\)）：

- 所有 14 组位置最大误差 \(\le 10^{-13}\,\text{m}\)（门槛 \(<1\,\text{mm}\)），姿态最大误差 \(0^\circ\)（门槛 \(<0.1^\circ\)），速度与角速度 RMSE \(<10^{-7}\)，跟踪率 \(100\%\)。

### 5.3 E4-LIO 底盘 vs 云台雷达真实 Point-LIO 闭环（3 随机种子 11/23/47）

**[仿真实测]** 输入为雷达局部坐标系原始扫描（CPU SDF 射线 32×360、stride=3、100 ms 周期、0.01 m 高斯距离噪声）与同刚体 `front_mid360_imu` 1 kHz 样本，离线评分仅使用初始时刻固定世界对齐常量，禁止逐帧真值对齐：

| 挂载 | 工况 | ATE RMSE (m) | 航向 RMSE (°) | 1 s RPE 平移 (m) | 线速度 RMSE (m/s) | 残差 RMS (m) | LIO 有效率 | IMU 饱和率 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `chassis` | `straight` | \(0.0126 \pm 0.0010\) | \(0.166\) | \(0.0163\) | \(0.0347\) | \(0.0133\) | \(0.975\) | \(0.045\%\) |
| `gimbal` | `straight` | \(0.0126 \pm 0.0010\) | \(0.166\) | \(0.0163\) | \(0.0347\) | \(0.0133\) | \(0.975\) | \(0.045\%\) |
| `chassis` | `spin2` | \(0.0120 \pm 0.0056\) | \(0.016\) | \(0.0139\) | \(0.0404\) | \(0.0118\) | \(0.975\) | \(0.227\%\) |
| `gimbal` | `spin2` | **\(0.0029 \pm 0.0008\)** | \(0.012\) | **\(0.0008\)** | \(0.0316\) | \(0.0113\) | \(0.975\) | \(0\%\) |
| `chassis` | `spin4` | \(0.0125 \pm 0.0057\) | \(0.013\) | \(0.0161\) | \(0.0524\) | \(0.0121\) | \(0.975\) | \(0.454\%\) |
| `gimbal` | `spin4` | **\(0.0028 \pm 0.0008\)** | \(0.013\) | **\(0.0006\)** | \(0.0316\) | \(0.0112\) | \(0.975\) | \(0\%\) |
| `chassis` | `translate_spin_hold` | \(0.0140 \pm 0.0025\) | \(0.015\) | \(0.0156\) | \(0.0409\) | \(0.0125\) | \(0.975\) | \(0.227\%\) |
| `gimbal` | `translate_spin_hold` | **\(0.0098 \pm 0.0007\)** | \(0.099\) | \(0.0124\) | \(0.0338\) | \(0.0133\) | \(0.975\) | \(0\%\) |
| `chassis` | `rmuc_route` | \(0.0075 \pm 0.0006\) | \(0.086\) | \(0.0061\) | \(0.0574\) | \(0.0187\) | \(0.950\) | \(0\%\) |
| `gimbal` | `rmuc_route` | **\(0.0044 \pm 0.0013\)** | \(0.123\) | \(0.0068\) | \(0.0528\) | \(0.0187\) | \(0.950\) | \(0\%\) |

**4 rad/s 自旋时间偏置敏感性**（人为将扫描时间戳提前）：10 ms 偏置下 `chassis` ATE 升至 \(0.0246\,\text{m}\)，`gimbal` 航向 RMSE 升至 \(2.27^\circ\)；20 ms 偏置下 `chassis` ATE 升至 \(0.0322\,\text{m}\)，`gimbal` 航向 RMSE 升至 \(4.55^\circ\)。

### 5.4 E4-Fault 故障注入与 E4-Switch 实测

**[仿真实测]** 在 \(0.5\,\text{m/s}\) 平移 + \(2.5\,\text{rad/s}\) 自旋基准上注入故障：

- **底盘固连（`chassis`）**：所有延迟（20/50 ms）、丢帧（5%/20%）、\(1^\circ\) 零偏及 1.0 s 断流均不污染定位（定位误差与标称完全一致，跟踪率维持 \(0.95\)–\(1.00\)）；下行命令受角度预算门控保护，20 ms 延迟允许率降至 \(1\%\)、50 ms 延迟 \(0\%\)，断流撤销延迟 **0 周期**。
- **云台安装（`gimbal`）**：20 ms 延迟导致底盘姿态最大误差 \(2.85^\circ\)（`imu_fixture`）/ \(2.93^\circ\)（`lio`）；50 ms 延迟超过 `max_age=30 ms` 导致定位失效（跟踪率 \(0\%\)）；20% 丢帧引起 \(1.14^\circ\)–\(1.22^\circ\) 姿态偏差；\(1^\circ\) 大 Yaw 零偏直接表现为 \(1.00^\circ\)–\(1.08^\circ\) 底盘航向误差；断流撤销延迟 **0 周期**。
- **运行时静态切换（`E4-Switch`）**：运动中保持 `kStopping` 拒绝切换；连续静止 \(0.500\,\text{s}\) 后完成 `session 1->2`、挂载切换与历史清空，`lio` 约 \(0.16\,\text{s}\) 后恢复跟踪，恢复后位置 RMSE \(0.0030\,\text{m}\)。

## 6. 工程选型建议与局限性

1. **选型结论**：在严格时间同步与低延迟编码器前提下，云台稳向安装可显著降低小陀螺工况的 LIO 平移 ATE（\(0.0028\,\text{m}\) vs \(0.0125\,\text{m}\)）并消除 IMU 饱和；但在编码器零偏、MCU 链路延迟或丢帧不可控时，底盘固连具有显著更高的定位鲁棒性（零定位依赖）。工程上建议先建立底盘固连基线，待实车完成 PTP 与 MCU 传输延迟标定后再评估云台安装。
2. **已知局限（[尚待确认]）**：本次仿真扫描为瞬时快照（`scan_instantaneous=true`，逐点 `offset_ns=0`），不含真实 MID360 100 ms 滚动扫描的帧内运动畸变；实车外参、机械回差与真实滚动畸变影响需采集实车原始点云与高频率编码器日志复核。
