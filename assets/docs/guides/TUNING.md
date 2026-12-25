# 调参指南

> **调参的第一条铁律：** 先查**外参、坐标系方向和时间同步**，再碰算法参数！如果激光外参歪了 3° 或雷达时间在跳变，把滤波噪声调到天上去也救不回来。并且**每次只改一组参数**，拿同一条路线或同一份 MCAP 录包对照前后变化。

调 SLAM、雷达组帧频率或时间同步前，务必先读[SLAM 实车调试经验](SLAM_DEBUGGING.md)（包含实测组帧方法、PTP 时间同步与赛场关闭 WiFi/NTP 自动校时的血泪经验）。

## 0. 遇到问题先查这张“症状速查表”

| 现场现象 | 最常见的真正原因（先查这个，别急着乱调增益） | 对应排查入口 |
|---|---|---|
| 静止建图很清晰，一转弯墙就**重影/分两层** | LiDAR → IMU 外参有偏差、或雷达与 IMU 时间戳错配 | [Point-LIO 参数](#point-lio) · [SLAM 调试经验](SLAM_DEBUGGING.md) |
| SLAM 越跑越卡、日志里 `waiting_scans` 不断上涨 | 单帧点数太多（`scan_duration_ms` 太大或 `point_stride` 太小）导致处理跟不上 | [输入与调度](#输入与调度) · [SLAM 调试经验](SLAM_DEBUGGING.md) |
| 车在平地上**左右画龙、过冲抖动** | `translation_kp` 太大、`lookahead_m` 太短，或控制周期/定位延迟抖动 | [全向 PID](#全向-pid) · [底盘 MPC](#mpc) |
| 窄道里肉眼看着能过，但规划**老报不安全或绕远路** | 车体尺寸 + 安全余量的保守外接圆太大，或附近存在未观测的 `Unknown` 格 | [地图总览](../navigation/MAP_REPRESENTATIONS.md) · [默认两级规划](../navigation/GRID_ESDF_EGO.md) |
| 车开小陀螺移动时**原地画圆弧、走不直** | 下游未按当前实测底盘 `yaw` 做世界系→底盘系旋转，或通信延迟太大 | [底盘控制模式](../navigation/MOTION_CONTROL.md) |
| 停车后在目标点附近**来回微调停不住** | `position_tolerance_m` 设得比定位噪声还小，或积分项未清零 | [全向 PID](#全向-pid) |

---

## 1. 科学的五步调参顺序

1. **安装与外参**：先在 `config/navigation.yaml` 选准 `frames.lidar_mount`（`chassis` 或 `gimbal`），核对 LiDAR → IMU 刚性外参；云台安装自主导航必须接入同步关节反馈。
2. **输入与时间质量**：先看日志里的丢包、`packet_gaps`、IMU 间隔和 PTP 锁定状态——输入脏了，后面全白调。
3. **定位与建图**：按“静止 → 直线 → 原地慢转 → 走圈回原点”四步验收漂移和墙面重影。
4. **感知与规划**：核对车体真实长宽高、安全余量、地形坡度/净空上限与未知区处理，再检查路径合理性。
5. **底盘跟踪控制**：先低速调直行（\(k_i=0\)），再调转弯与朝向，最后逐步拉高速度并测小陀螺。

---

## 2. Point-LIO {#point-lio}

配置文件：[`config/slam/pointlio.yaml`](../../../config/slam/pointlio.yaml)（修改后重启进程）。

| 参数 | 当前默认值 | 通俗理解与怎么调 |
|---|---|---|
| `frames.lidar_in_base` | LiDAR → IMU 外参 | 静止清晰、一转就重影时**最先核对它**，不要靠调大噪声糊过去 |
| `solver.imu_model` | `input` | `input`（24 维，IMU 读数直接推预测）或 `output`（30 维，IMU 当观测且支持单轴防饱和） |
| `imu.max_gap_s` | `0.05` s | IMU 断流容忍上限；超限时应排查串口/驱动断流，不要盲目放宽 |
| `map.voxel_size_m` | `0.2` m | 地图点去重格宽：越小细节越多，但点数和内存暴涨 |
| `map.max_points` | `200000` | 地图点数上限，按上位机内存和场地面积定 |
| `matching.max_distance_m` | `1.0` m | 点找最近墙面的搜索半径：太大容易匹配到错误的墙，太小大运动时容易丢匹配 |
| `matching.min_matches` | `6` | 单帧判定跟踪健康的最少有效匹配点；空旷或走廊场景需结合实测核对 |
| `state.validity_ms` | `100` ms | 位姿有效期限；**这是安全红线，不是精度参数**，绝不能靠拉长它来掩盖卡顿 |

---

## 3. 输入组帧与线程调度 {#输入与调度}

配置文件：[`config/navigation.yaml`](../../../config/navigation.yaml)。

- `input.scan_duration_ms`（默认 `100` ms）：把多长时间的原始雷达包拼成一帧。缩短会提高出帧率但单帧点变少；拉长会加重 Point-LIO 单帧处理耗时，应按[实测选参表](SLAM_DEBUGGING.md)定值。
- `input.point_stride`（默认 `3`）：每 3 个原始点保留 1 个。增大能省 CPU，但过稀疏会削弱平面拟合与下游地形密度。
- `input.min_range_m / max_range_m`：近端用来剔除打到自家车身/云台的回波，远端剔除低置信远点。
- `scheduling`：配置决策（默认 10 Hz）、全局规划（默认 5 Hz）和局部规划（默认 50 Hz）周期；底盘控制频率由控制器自己的配置提供。

---

## 4. 全向底盘 PID {#全向-pid}

配置文件：[`omni_pid/config.yaml`](../../../src/navigation/nav_common/controller/backends/omni_pid/config.yaml)。

- **先纯 P 起步**：低速测试，令 `translation_ki = 0`、`translation_kd = 0`，从小往大调 `translation_kp`（单位 \(\text{s}^{-1}\)），直到车能干脆跟上、出现轻微过冲；
- **再加 D 稳住**：适量增加 `translation_kd` 抑制过冲与摆动；如果出现高频抖动，先检查定位噪点和控制周期，不要继续猛加 D；
- **最后慎用 I**：只有存在明确的持续稳态静差（如固定坡度/摩擦阻力）时才加少量 `translation_ki`；
- **`lookahead_m`**（默认 `0.3` m）：前视距离就像开车目光看多远——看得远（值大）路线更顺滑但容易切内弯，看得近（值小）贴线紧但对抖动敏感；
- **`position_tolerance_m`**（默认 `0.1` m）：到点判据，必须大于实车定位噪点，否则车会在终点附近不停左右挪动。
- **朝向与小陀螺**：`rotation_kp/ki/kd` 控制普通模式下的路径法线朝向跟踪。需要小陀螺时请通过 `ChassisMotionMode::kSpin` 切换（详见[底盘控制模式](../navigation/MOTION_CONTROL.md)），**不要**试图靠把旋转增益调大来硬凑小陀螺，同时设备端需验收旋转时的轮速和功率上限。

---

## 5. 底盘 MPC {#mpc}

配置文件：[`mpc/config.yaml`](../../../src/navigation/nav_common/controller/backends/mpc/config.yaml)。

| 参数 | 当前默认值 | 通俗理解与怎么调 |
|---|---|---|
| `horizon` / `step_s` | `20` / `0.05` s | 往前预演 \(20\times 0.05 = 1.0\text{ s}\) 的未来路况；拉长看得更远但 QP 求解更慢 |
| `position_weight` | `15` | 越不想偏离路线就越大；过大容易在轨迹抖动时猛打方向 |
| `heading_weight` | `4` | 普通模式朝向跟踪权重（单位与位置权重不同，不可直接比数值大小） |
| `velocity_weight` | `0.2` | 贴近规划参考速度的权重 |
| `slew_weight` | `0.5` | “别猛踩油门和急刹车”的平滑惩罚；调大车身更柔顺，但反应会略慢 |
| `iterations` | `120` | HPIPM 求解最大迭代次数，需确保 P95 求解耗时稳稳落在控制周期内 |

---

## 6. 每次改参后的最小验收与回退习惯

1. 改前先留底备份 YAML（或直接 `git diff` 可追溯）；
2. 启动前先跑静态校验：`bin/pure_nav_navigation_process --check-config`；
3. 在同一条路线或同一份回放上对比跟踪误差、到点稳定性、定位状态与分阶段耗时（见[MCAP 录包与性能采样](RECORDING_AND_PROFILING.md)）；
4. 一旦出现失定位、剧烈振荡或求解超时，**立刻回退参数并先查上游输入**，不要叠加新改动掩盖问题。

完整参数目录见[参数目录与读取规则](CONFIGURATION.md)，接口语义见[导航 API](../reference/NAVIGATION_API.md)。
