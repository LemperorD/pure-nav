# 20261224 仿真技术组合与调参实验（修复后重跑）

2026-12-24 的导航停走与自瞄无画面修复已合入当前工作区。本报告使用修复后的构建、
默认 `--tracker-input full`（与实车一致）重新运行了 RMUL 2026 上的 68 次快速确定性
导航仿真，并重做 6 个回放视频；另外用 `--mode autoaim` 验证了渲染相机自瞄。
修复前数据保留在 `run/sim_study_20261224/`，本轮数据位于
`run/sim_study_20261224_verified/`。停车根因、改动与自瞄修复细节见
[修复交付](STOP_GO_AND_AUTOAIM_FIX_20261224.md)。

## 1. 地图与里程计坐标系

### 1.1 仿真内部实际如何设置

仿真定位链路在
[`NavigationFrames`](../../../src/simulation/bridge/navigation_frames.cpp) 中完成：

- 物理落地后用已知世界出生位姿初始化 `initial_base_`；
- `odometry()` 以出生位姿为初值计算相对运动，输出 `Frame::kOdom`；
- `mapFromOdom()` 当前固定返回单位变换，因此 `T_map_odom = I`；
- `mapState()` 将 Odom 状态复制为 Map 状态，不改变数值。

`src/app/sim_navigation.cpp` 在初始化物理世界后调用
`navigation_frames.initialize(simulation.state())`，并在调试快照中发布
`map`、`odom`、`base_footprint`、`chassis`、`lidar` 等坐标。当前实现中
`World = Map = Odom`；若将来需要非恒等的 `map -> odom`，修改
`mapFromOdom()` 和 `mapState()` 即可，但这属于重定位/漂移校正功能，不应在
普通仿真里用出生位姿重复叠加。

### 1.2 实际看到的错位来自二维先验底图

仿真状态、地形和轨迹一直处在 Map/World 坐标，错位来自网页叠加的
`assets/simulation/maps/*.yaml`：原 guganav 的栅格图以红方出生时刻的 odom
为原点，而当前仿真以 World 为 Map 原点。Web 用 YAML 的 `origin` 绘制底图，
于是底图整体平移了红方出生点，表现为地图与车辆/里程计错位。

修复方式是给这些地图的 `origin` 加上红方出生平移
`origin_map = origin_odom + spawn_red_xy`。`rmuc_2026.yaml` 原本就是
World 坐标，保持不变；`floor2.yaml` 当前没有仿真世界引用，未改动。

| 地图 | 原 origin (m) | 现 origin (m) | 加上的红方出生平移 |
|---|---:|---:|---:|
| `rmul_2024.yaml` | `[-3.75, -4.54, 0]` | `[0.55, -1.19, 0]` | `(4.3, 3.35)` |
| `rmuc_2024.yaml` | `[-6.19, -7.48, 0]` | `[0.16, 0.12, 0]` | `(6.35, 7.6)` |
| `rmul_2025.yaml` | `[-1.25, -7.55, 0]` | `[-6.05, -4.05, 0]` | `(-4.8, 3.5)` |
| `rmuc_2025.yaml` | `[-3.58, -9.44, 0]` | `[-0.18, 0.06, 0]` | `(3.4, 9.5)` |
| `rmul_2026.yaml` | `[-1.25, -8.0, 0]` | `[-6.05, -4.5, 0]` | `(-4.8, 3.5)` |
| `rmul_2027.yaml` | `[-1.5, -7.4, 0]` | `[-6.3, -3.9, 0]` | `(-4.8, 3.5)` |
| `room_207.yaml` | `[-3.5, -6.9, 0]` | `[-6.5, -4.1, 0]` | `(-3.0, 2.8)` |
| `rmuc_2026.yaml` | `[-14.4, -7.24, 0]` | 不变 | 原本即 World 坐标 |

![先验底图修复前后](../simulation_render/20261224/map_alignment.png)

修复后，RMUL 2026 场地的世界高物体与先验栅格边界完全重合。资源清单
`assets/simulation/manifest.json` 中的 SHA-256 和字节数已同步更新；
`src/simulation/test/test_guganav_scenarios.py` 新增了地图范围与仿真地形的重叠
检查，避免以后替换地图时再次出现同类错位。`guganavAssets.py --extract` 和完整
资源校验均通过。

运行入口不变：先验底图由 `runSimulation.sh --world` 自动选择；普通 UI 仍通过
`config/ui.yaml → web.prior_map` 或 `--prior-map` 指定。底图只用于显示，当前
规划读取的是 `TerrainMap.surface`。

## 2. 实验设置

- 分支：`refactor/scripts-config`，构建命令：
  `bash scripts/autoBuild.sh project --tests`。
- 仿真：RMUL 2026，Gazebo Sim 8，真值定位/地形，CPU 模式（不启用渲染传感器）。
- 快速确定性模式：`--fast`，主循环 20 ms，物理步长 1 ms。
- 短程场景：从 `(-4.8, 3.5)` 到 `(-3.5, 1.7)`，30 s，路径约 2.2 m。
- 中程场景：从 `(-4.8, 3.5)` 到 `(-3.9, -2.1)`，45 s，路径约 5.8 m。
- 规划器：`grid_esdf_ego`、`grid_esdf_minco`、`grid_esdf_minco_opt`、
  `grid_esdf_mppi`、`astar`、`astar_bspline`、`jps`、`jps_bspline`。
- 控制器：`mpc`、`omni_pid`。
- 本轮所有导航运行使用默认 `--tracker-input full`；`--tracker-input nonstatic`
  只用于对照，Gazebo CPU 静态 BVH 下返回空动态回波。
- 每个实验记录首次到达时间、终点误差、累计路径、有效指令、局部规划调用/就绪
  次数、局部 P50/P95、`local_rejected` 次数和 MCAP；8 个中程录包另外核对
  到达前的局部状态、全零命令、录包中的动态障碍消息和线速度变化。

`grid_esdf_neupan` 未纳入矩阵：当前机器没有 `.cache/neupan` 推理环境，二进制
明确提示需要先运行 `scripts/experiments/neupan_replay/install.sh`。M-detector
目前没有接入仿真二进制的 `--dynamic-obstacles` 选择入口，因此动态障碍矩阵使用
默认的 `cluster_tracker`。跟踪器参数现在位于 `config/navigation.yaml` 的
`dynamic_tracker` 配置段。

实验参数通过 [`scripts/experiments/simulation_study.py`](../../../scripts/experiments/simulation_study.py)
临时写入对应模块的 `config.yaml`，每次运行后恢复原文件；结果记录在 JSON/CSV 中。
所有实验共用同一份 `config/simulation.yaml` 世界配置。
同时保留了 `/pn/global_route`、`/pn/local_trajectory` 轨迹消息的 JSON 修复；
回归测试会在 MCAP 中逐条解析消息并检查路径点字段，后续视频和离线分析可以读取
完整轨迹。

### 2.1 停车根因与修复效果

修复前，Gazebo CPU 雷达使用只包含静态场地几何的静态 BVH，但仿真把完整扫描
送到 `DynamicTracker`。车辆移动时墙体可见面的变化造成聚类质心漂移，跟踪器对
单帧速度差分直接确认航迹；失联航迹在 `prediction_valid_s=2.5 s` 内继续输出，
`buildDynamicPrediction` 又用全体障碍的最小 `valid_until_ns` 截断整个预测时域；
`grid_local` 的固定 2 s 局部视野在 `!prediction.covers()` 时直接判 `kUnsafe`。
控制器因此输出零速，直到假航迹过期后再恢复。旧数据中所有经过这条局部动态障碍
检查的 ESDF 局部规划组合都出现了“走 1 s、停 2 s”的周期；A* 和 JPS 不经过该
检查，所以没有同样的局部拒绝。

修复在输入、感知和预测三层同时收口（完整改动与验收见
[修复交付](STOP_GO_AND_AUTOAIM_FIX_20261224.md)）：

- 仿真侧：Gazebo CPU 静态 BVH 的 `nonstatic_returns` 返回 complete 空集，
  `--tracker-input full|nonstatic` 提供实车/诊断两种模式，默认 `full`；
- 感知侧：候选航迹需连续多帧速度方向一致才确认，过大聚类不建航迹，失联航迹
  只滑行 `max_coast_s`，参数进入 YAML；
- 局部规划侧：预测时域固定且按障碍逐条冻结/膨胀，加入距离门控；预测覆盖不足
  时缩短局部时域并按比例限速，不再直接因远处失联目标停车。

三个代表性中程组合的修复前后对比：

| 组合 | 修复前 local_ready/local_calls | 修复前首次到达 s | 修复前 local_rejected | 修复后 local_ready/local_calls | 修复后首次到达 s | 修复后 local_rejected |
|---|---:|---:|---:|---:|---:|---:|
| `ego_mpc_speed_0.8` | 74/160 | 16.0 | 86 | 74/74 | 7.4 | 0 |
| `minco_opt_base` | 146/276 | 27.6 | 130 | 242/242 | 24.2 | 0 |
| `mppi_samples_513` | 127/241 | 24.1 | 114 | 125/125 | 12.5 | 0 |

修复前误报动态航迹示例如下；修复前代表性停车视频见
[before_fix_rmul2026_medium_ego_mpc_base.mp4](../simulation_render/20261224/before_fix_rmul2026_medium_ego_mpc_base.mp4)。

![修复前误报动态航迹截图](../simulation_render/20261224/false_dynamic_track.jpg)

本轮 68 次复跑中有 65 次 `local_rejected=0`；剩余 3 次均为 MINCO Opt 的激进
参数（短程 `max_acceleration_mps2=3.0`、短程 `max_acceleration_mps2=3.0 +
obstacle_weight=200.0`、中程 `obstacle_weight=200.0`），见第 4、5 节和
[diagnostics.csv](../simulation_render/20261224/diagnostics.csv)。默认组合和
本轮推荐组合均不再因假航迹触发局部拒绝。录包中仍能观察到 1～2 条短暂的静态
轮廓假航迹，但到达前没有 `local_trajectory.status=4`，也没有全零控制命令。
这说明本次修复解决的是“假航迹导致停车”的链路，而不是把在线占据图里的静态
轮廓全部识别为静态；静态占据重叠门控仍是后续项。

## 3. 规划器 × 控制器矩阵（短程 30 s）

![短程矩阵结果](../simulation_render/20261224/planner_matrix.png)

| 规划器 | 控制器 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `grid_esdf_ego` | mpc | 是 | 4.6 | 0.090 | 2.207 | 0.53 | 0 |
| `grid_esdf_ego` | omni_pid | 是 | 8.4 | 0.100 | 2.167 | 0.51 | 0 |
| `grid_esdf_minco` | mpc | 是 | 8.0 | 0.095 | 2.271 | 0.54 | 0 |
| `grid_esdf_minco` | omni_pid | 是 | 8.4 | 0.100 | 2.245 | 0.52 | 0 |
| `grid_esdf_minco_opt` | mpc | 是 | 6.2 | 0.092 | 2.220 | 3.11 | 0 |
| `grid_esdf_minco_opt` | omni_pid | 是 | 8.4 | 0.100 | 2.179 | 2.76 | 0 |
| `grid_esdf_mppi` | mpc | 是 | 5.2 | 0.115 | 2.238 | 1.00 | 0 |
| `grid_esdf_mppi` | omni_pid | 是 | 5.6 | 0.118 | 2.241 | 1.01 | 0 |
| `astar` | mpc | 是 | 4.6 | 0.081 | 2.257 | 0.74 | 0 |
| `astar` | omni_pid | 是 | 7.5 | 0.099 | 2.193 | 0.75 | 0 |
| `astar_bspline` | mpc | 是 | 4.6 | 0.087 | 2.253 | 3.67 | 0 |
| `astar_bspline` | omni_pid | 是 | 7.9 | 0.099 | 2.201 | 3.88 | 0 |
| `jps` | mpc | 是 | 4.7 | 0.085 | 2.262 | 0.75 | 0 |
| `jps` | omni_pid | 是 | 7.4 | 0.099 | 2.212 | 0.75 | 0 |
| `jps_bspline` | mpc | 是 | 4.7 | 0.084 | 2.287 | 1.77 | 0 |
| `jps_bspline` | omni_pid | 是 | 7.5 | 0.100 | 2.220 | 1.58 | 0 |

结论：

- 16 个组合都在 30 s 内到达，终点误差均小于 0.12 m 容差；本矩阵 16 次运行的
  `local_rejected` 全部为 0，`local_ready/local_calls` 均为 1。
- MPC 在全部 8 种规划器上都快于 Omni PID；当前矩阵中 `grid_esdf_ego + mpc`
  首次到达 4.6 s，已经与 `astar + mpc` 持平，只比 `jps + mpc`（4.7 s）快
  0.1 s。
- `grid_esdf_mppi` 为 5.2/5.6 s，`grid_esdf_minco` 为 8.0/8.4 s，
  `grid_esdf_minco_opt` 为 6.2/8.4 s。修复前它们被假航迹停车拉长的部分不再
  存在；短程排名不能再用来推断动态场景中的安全性能。
- A*、JPS 及其 B-spline 版本的 4.6～4.7 s 仍来自不同的全局/局部决策结构。
  B-spline 没有带来时间收益，A* B-spline 的局部 P95 为 3.67/3.88 ms，
  JPS B-spline 为 1.77/1.58 ms，均高于对应的 A*/JPS 基础版。
- 修复前短程矩阵中 ESDF 局部规划普遍慢于 A*/JPS 的现象属于 2.1 节的假航迹
  停车噪声；本轮不应再用旧矩阵做规划器/控制器选型。

## 4. 短程调参扫描

所有参数只调整对应模块的 `config.yaml`，其余保持默认；每次运行后已恢复。
完整原始结果见
[`tuning_short.csv`](../simulation_render/20261224/tuning_short.csv)、
[`tuning_combinations_short.csv`](../simulation_render/20261224/tuning_combinations_short.csv)、
[`extra_short_medium.csv`](../simulation_render/20261224/extra_short_medium.csv)
和 [`all_runs.csv`](../simulation_render/20261224/all_runs.csv)。

### 4.1 EGO + MPC

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 4.6 | 0.090 | 2.207 | 0.52 | 0 |
| `speed_0.3` | `cruise_speed_mps=0.3` | 是 | 7.6 | 0.092 | 2.213 | 0.37 | 0 |
| `speed_0.7` | `cruise_speed_mps=0.7` | 是 | 3.4 | 0.088 | 2.208 | 0.64 | 0 |
| `smooth_200` | `smoothing_samples=200` | 是 | 4.6 | 0.089 | 2.207 | 0.47 | 0 |
| `lookahead_0.2` | `lookahead_m=0.2` | 是 | 4.6 | 0.090 | 2.207 | 0.54 | 0 |
| `lookahead_0.5` | `lookahead_m=0.5` | 是 | 4.6 | 0.090 | 2.207 | 0.47 | 0 |
| `speed_0.8` | `cruise_speed_mps=0.8` | 是 | 3.0 | 0.086 | 2.208 | 0.72 | 0 |
| `speed_1.0` | `cruise_speed_mps=1.0` | 是 | 3.0 | 0.086 | 2.208 | 0.55 | 0 |

`cruise_speed_mps` 是最有效的调节项：从默认 4.6 s 到 0.7 m/s 的 3.4 s，0.8 m/s
进一步到 3.0 s；1.0 m/s 与 0.8 m/s 相同，因为控制器把巡航速度钳到机器人最大
速度 0.8 m/s。短程路径长度基本保持在 2.208 m；`smoothing_samples=200` 和
`lookahead_m=0.2/0.5` 没有改变到点时间。修复前 `speed_0.8` 的路径变长和
`smooth_200` 变慢主要受假航迹停车影响，本轮不再成立。

### 4.2 EGO + Omni PID

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 8.4 | 0.100 | 2.167 | 0.39 | 0 |
| `kp_0.5` | `translation_kp=0.5` | 是 | 15.8 | 0.100 | 2.169 | 0.54 | 0 |
| `kp_1.5` | `translation_kp=1.5` | 是 | 6.0 | 0.099 | 2.172 | 0.53 | 0 |
| `lookahead_0.5` | `lookahead_m=0.5` | 是 | 6.2 | 0.100 | 2.171 | 0.48 | 0 |
| `kp_2.0` | `translation_kp=2.0` | 是 | 4.8 | 0.098 | 2.187 | 0.39 | 0 |
| `kp_3.0` | `translation_kp=3.0` | 是 | 3.8 | 0.096 | 2.203 | 0.55 | 0 |
| `kp_1.5_look_0.5` | `translation_kp=1.5, lookahead_m=0.5` | 是 | 4.6 | 0.099 | 2.192 | 0.47 | 0 |

PID 在默认参数下 8.4 s，提高 `translation_kp` 能缩短到 6.0 s（1.5）、4.8 s
（2.0）和 3.8 s（3.0）；`lookahead_m=0.5` 单独使用为 6.2 s，和 Kp=1.5 组合为
4.6 s。修复前 `kp=0.5` 在 30 s 内无法到达，本轮它在 15.8 s 到达；这一变化
同样来自假航迹停车链路被移除。中程验证只包含 Kp=1.5 + lookahead=0.5 的组合，
短程最优的 Kp=3.0 仍需在中程单独确认。

### 4.3 MINCO Opt + MPC

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 6.2 | 0.092 | 2.220 | 3.89 | 0 |
| `accel_1.0` | `max_acceleration_mps2=1.0` | 是 | 6.2 | 0.093 | 2.203 | 3.88 | 0 |
| `accel_3.0` | `max_acceleration_mps2=3.0` | 是 | 9.4 | 0.087 | 2.716 | 3.07 | 6 |
| `obstacle_50` | `obstacle_weight=50.0` | 是 | 6.0 | 0.091 | 2.188 | 4.89 | 0 |
| `obstacle_200` | `obstacle_weight=200.0` | 是 | 6.0 | 0.084 | 2.236 | 3.01 | 0 |
| `iter_200_100` | `shape_iterations=200, refine_iterations=100` | 是 | 6.2 | 0.092 | 2.220 | 3.39 | 0 |
| `accel_3_obstacle_200` | `max_acceleration_mps2=3.0, obstacle_weight=200.0` | 是 | 9.6 | 0.088 | 2.743 | 2.39 | 7 |

短程默认配置本轮为 6.2 s（修复前 20.0 s），`max_acceleration_mps2=1.0` 仍为
6.2 s，`obstacle_weight=50/200` 为 6.0 s，`iter_200_100` 为 6.2 s。提高到
`max_acceleration_mps2=3.0` 反而退化到 9.4 s 并触发 6 次 `local_rejected`，
与 `obstacle_weight=200` 组合时触发 7 次并出现 `backing_off`。这些拒绝日志中
`obstacles=0`，是局部可行性与恢复问题，不是 2.1 节的假航迹拒绝。中程上默认
配置仍是 24.2 s，而 `max_acceleration_mps2=1.0` 和
`max_acceleration_mps2=1.0 + obstacle_weight=200` 都是 15.0 s；`obstacle_weight=200`
单独使用则到 31.6 s。MINCO Opt 的短程最优不能直接外推，默认参数也不适合作为
中程首选。

### 4.4 MPPI + MPC

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 5.2 | 0.115 | 2.238 | 1.01 | 0 |
| `samples_513` | `mppi_samples=513` | 是 | 5.0 | 0.113 | 2.237 | 1.77 | 0 |
| `iterations_4` | `mppi_iterations=4` | 是 | 5.0 | 0.112 | 2.217 | 1.78 | 0 |
| `temperature_0.15` | `mppi_temperature=0.15` | 是 | 5.1 | 0.116 | 2.236 | 1.02 | 0 |
| `noise_0.2` | `mppi_noise_std_mps=0.2` | 是 | 5.2 | 0.115 | 2.250 | 1.03 | 0 |
| `temperature_0.1` | `mppi_temperature=0.1` | 是 | 5.0 | 0.115 | 2.254 | 1.02 | 0 |
| `temp_0.15_samples_513` | `mppi_temperature=0.15, mppi_samples=513` | 是 | 4.9 | 0.113 | 2.192 | 1.78 | 0 |
| `temp_0.15_iter_4` | `mppi_temperature=0.15, mppi_iterations=4` | 是 | 4.9 | 0.112 | 2.208 | 1.79 | 0 |
| `temp_0.15_samples_513_iter_4` | 三项组合 | 是 | 4.9 | 0.115 | 2.241 | 3.19 | 0 |
| `samples_1025_short` | `mppi_samples=1025` | 是 | 5.1 | 0.114 | 2.220 | 3.33 | 0 |

修复后 MPPI 对参数的敏感度明显下降：默认 5.2 s，样本数 513、迭代 4、温度 0.15
等单项调节都在 4.9～5.1 s 之间。增加样本数会把局部 P95 从约 1.0 ms 提高到
1.77 ms（513）或 3.33 ms（1025），但首次到达只变化约 0.1 s。三项组合为 4.9 s。
修复前 MPPI 的大幅提速主要来自假航迹停车；本轮结论是默认或轻量组合即可，
不应为了 0.1～0.3 s 的短程收益承担更高的计算尾部。

## 5. 中程路线验证（45 s）

中程路线长约为短程的 2.5 倍，验证调参是否能迁移。下表汇总了不重复的配置；
完整的验证记录见
[`validation_medium.csv`](../simulation_render/20261224/validation_medium.csv)、
[`validation_tuning_medium.csv`](../simulation_render/20261224/validation_tuning_medium.csv)、
[`final_medium.csv`](../simulation_render/20261224/final_medium.csv) 和
[`extra_short_medium.csv`](../simulation_render/20261224/extra_short_medium.csv)。

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `ego_mpc_base` | 默认 | 是 | 11.6 | 0.097 | 5.767 | 0.38 | 0 |
| `ego_mpc_speed_0.7` | `cruise_speed_mps=0.7` | 是 | 8.4 | 0.084 | 5.743 | 0.52 | 0 |
| `ego_mpc_speed_0.8` | `cruise_speed_mps=0.8` | 是 | 7.4 | 0.082 | 5.729 | 0.55 | 0 |
| `ego_pid_base` | 默认 | 是 | 17.6 | 0.106 | 5.753 | 0.47 | 0 |
| `ego_pid_tuned` | `translation_kp=1.5, lookahead_m=0.5` | 是 | 8.2 | 0.103 | 5.775 | 0.50 | 0 |
| `minco_opt_base` | 默认 | 是 | 24.2 | 0.100 | 8.346 | 3.01 | 0 |
| `minco_opt_accel_3` | `max_acceleration_mps2=3.0` | 是 | 25.0 | 0.023 | 9.381 | 3.52 | 0 |
| `minco_opt_accel_1` | `max_acceleration_mps2=1.0` | 是 | 15.0 | 0.089 | 6.259 | 4.13 | 0 |
| `minco_opt_obstacle_200` | `obstacle_weight=200.0` | 是 | 31.6 | 0.091 | 10.910 | 3.06 | 6 |
| `minco_opt_accel_1_obstacle_200` | 两项组合 | 是 | 15.0 | 0.089 | 6.262 | 3.94 | 0 |
| `mppi_base` | 默认 | 是 | 12.9 | 0.114 | 5.848 | 1.04 | 0 |
| `mppi_combined` | 温度 0.15 + 513 样本 + 4 迭代 | 是 | 12.4 | 0.113 | 5.871 | 3.30 | 0 |
| `mppi_temperature_0.15` | `mppi_temperature=0.15` | 是 | 12.7 | 0.115 | 5.864 | 1.05 | 0 |
| `mppi_samples_513` | `mppi_samples=513` | 是 | 12.5 | 0.114 | 5.866 | 1.79 | 0 |
| `mppi_samples_1025` | `mppi_samples=1025` | 是 | 12.8 | 0.115 | 5.854 | 3.28 | 0 |
| `astar_mpc` | 默认 | 是 | 11.6 | 0.094 | 5.764 | 0.81 | 0 |
| `jps_mpc` | 默认 | 是 | 11.9 | 0.089 | 5.877 | 0.76 | 0 |

中程验证结论：

- `grid_esdf_ego + mpc` 默认 11.6 s；`cruise_speed_mps=0.7` 为 8.4 s，0.8 为
  7.4 s，是主表中最好的中程结果。短程速度调节的收益可以迁移。
- `grid_esdf_ego + omni_pid` 默认 17.6 s；Kp=1.5 + lookahead=0.5 为 8.2 s。
  Kp 的收益可迁移到中程，PID 仍略慢于相同的 EGO+MPC 调参。
- `grid_esdf_minco_opt` 默认 24.2 s，`max_acceleration_mps2=3.0` 为 25.0 s，
  `max_acceleration_mps2=1.0` 与 `max_acceleration_mps2=1.0 + obstacle_weight=200`
  均为 15.0 s，`obstacle_weight=200` 单独使用为 31.6 s 且有 6 次局部拒绝。
  若必须使用 MINCO Opt，本轮数据支持 `max_acceleration_mps2=1.0`（或与
  `obstacle_weight=200` 的组合）作为中程候选，而不是默认参数；但它仍慢于
  EGO+MPC 的 7.4 s。
- `grid_esdf_mppi` 默认 12.9 s，温度 0.15 + 513 样本 + 4 迭代的组合为 12.4 s，
  温度 0.15 为 12.7 s，513 样本为 12.5 s，1025 样本为 12.8 s。中程上组合略好
  于默认，但收益仅约 0.5 s，且局部 P95 明显更高。
- A* 和 JPS 默认分别为 11.6 s 和 11.9 s。修复后它们不再是中程最快；本轮
  `grid_esdf_ego` 通过速度调参可以快约 4.2 s。A*/JPS 不经过局部动态障碍检查，
  在真实动态场景中的比较仍需单独做安全/让行实验。
- 中程验证表中只有 `minco_opt_obstacle_200` 出现 6 次 `local_rejected`，其余
  配置均为 0。修复前所有局部规划组合都被假航迹拖慢；本轮默认和推荐组合不再
  出现那种周期停车。

### 5.1 视频

以下视频由 `scripts/experiments/render_navigation.py` 从本轮 MCAP 绘制，均显示
同一世界、同一 Map=World 坐标、先验底图、地形、全局/局部轨迹、动态障碍、
车辆轨迹和速度曲线：

- [ESDF EGO + MPC 默认参数](../simulation_render/20261224/rmul2026_medium_ego_mpc_base.mp4)
- [ESDF EGO + MPC 速度 0.7 m/s](../simulation_render/20261224/rmul2026_medium_ego_mpc_speed0.7.mp4)
- [ESDF EGO + MPC 速度 0.8 m/s](../simulation_render/20261224/rmul2026_medium_ego_mpc_speed0.8.mp4)
- [ESDF EGO + Omni PID Kp=1.5 / lookahead=0.5](../simulation_render/20261224/rmul2026_medium_ego_pid_kp1.5.mp4)
- [ESDF MINCO Opt + MPC 默认参数](../simulation_render/20261224/rmul2026_medium_minco_opt_base.mp4)
- [ESDF MPPI + MPC 513 样本](../simulation_render/20261224/rmul2026_medium_mppi_samples513.mp4)

### 5.2 录包停车复核

8 个中程录包的 MCAP 与 `stderr` 统计如下。`录包非空障碍消息` 表示
`/pn/dynamic_obstacles` 中含 1～2 条航迹的消息数（每段 225 条消息），这些航迹
仍主要来自静态轮廓；`到达前全零命令` 指 `vx=vy=vz=yaw_rate=0` 且时间严格早于
首次到达。`到达前线速度归零段` 只统计大于等于 0.3 s 的线速度低于 0.02 m/s 区间。

| 运行 | 局部拒绝 | 录包非空障碍消息 | 最大动态障碍 | 到达前 status=4 | 到达前全零命令 | 到达前线速度归零段 |
|---|---:|---:|---:|---:|---:|---:|
| `final__ego_mpc_speed_0.8` | 0 | 8 | 1 | 0 | 0 | 0 |
| `final__minco_opt_base` | 0 | 31 | 2 | 0 | 0 | 1 |
| `final__mppi_samples_513` | 0 | 9 | 1 | 0 | 0 | 0 |
| `validate__ego_mpc_base` | 0 | 10 | 1 | 0 | 0 | 0 |
| `validate__ego_mpc_tuned` | 0 | 7 | 1 | 0 | 0 | 0 |
| `validate__ego_pid_tuned` | 0 | 7 | 1 | 0 | 0 | 0 |
| `validate__minco_opt_tuned` | 0 | 21 | 2 | 0 | 0 | 0 |
| `validate__mppi_tuned` | 0 | 10 | 1 | 0 | 0 | 0 |

8 个录包到达前都没有 `local_trajectory.status=4`，也没有全零控制命令，
`local_rejected=0`。`final__minco_opt_base` 的 1 段线速度归零对应到点前的原地
转向（命令 `vx=vy=0`、`yaw_rate=-1.0 rad/s`），不是 2.1 节的停机；其余录包没有
超过 0.3 s 的线速度归零段。录包中仍可看到 1～2 条静态轮廓假航迹，这与
修复交付中“未接在线占据重叠门控”的已知限制一致。

## 6. 自瞄：雷达辅助与渲染相机

### 6.1 雷达动态航迹辅助

用明确选择虚拟相机的场景比较视觉单独与视觉+模拟雷达动态航迹，场景在 4～5 s
设置 1 s 视觉遮挡；雷达输入为合成点簇，延迟 80 ms、噪声 0.02 m。该对照显式
使用虚拟相机，默认自瞄启动现已改为 Gazebo 渲染相机，见 6.2 节。

| 指标 | 纯视觉 | 视觉 + 雷达 |
|---|---:|---:|
| 遮挡窗口有效帧 | 5 / 17 | 17 / 17 |
| 遮挡窗口平均角误差 | 0.0363 rad（2.08°） | 0.0239 rad（1.37°） |
| 遮挡窗口最大角误差 | 0.0879 rad（5.04°） | 0.0269 rad（1.54°） |
| 全程平均角误差 | 0.0187 rad | 0.0160 rad |
| 有效解 | 366 | 400 |

![自瞄雷达辅助接触表](../simulation_render/20261224/autoaim_lidar_assist_contact.jpg)

[下载自瞄对比视频](../simulation_render/20261224/autoaim_lidar_assist.mp4)
 · [JSON](../simulation_render/20261224/autoaim_lidar_assist.json)
 · [逐帧 CSV](../simulation_render/20261224/autoaim_lidar_assist.csv)

这验证的是“雷达动态航迹合同 + 自瞄消费端”，不包含真实 MID360 扫描、M-detector
或真实相机标定；合成航迹不能替代实车验证。

### 6.2 Gazebo 渲染相机自瞄

修复前，`runSimulation.sh` 只在 `--gui` 时传 `--render-sensors`，无 GUI 时自瞄
会退回理想虚拟相机；该虚拟相机背景为纯黑，看起来像“没有画面”，并且快照声称
1920×1080 而 JPEG 实际是 1280×720。修复后默认自瞄启动会自动传
`--render-sensors`，`--virtual-camera` 可显式退回改进后的虚拟相机（含地平线、
网格和标识）；快照增加 `image.encoded_width/encoded_height`，前端在无图像时
显示“等待相机帧”。

本轮 `--mode autoaim` 验收使用 Gazebo 渲染相机和真实目标车：

| 指标 | 结果 |
|---|---:|
| 图像来源 | `simulation_gazebo_camera` |
| 元数据尺寸 | 1920×1080 |
| JPEG 编码尺寸 | 1280×720（与 `encoded_*` 一致） |
| 2 Hz 抽帧 | 49 |
| 有效解 | 500 |
| 平均角误差 | 0.0604 rad |
| 抽样帧像素标准差 | 50.7 |

![渲染相机自瞄画面](../simulation_render/20261224/autoaim_rendered.jpg)

[下载渲染相机自瞄视频](../simulation_render/20261224/autoaim_rendered.mp4)
 · [JSON](../simulation_render/20261224/autoaim_rendered_results.json)
 · [CSV](../simulation_render/20261224/autoaim_rendered_results.csv)

另外，直接运行 `bash scripts/runSimulation.sh --duration 10` 也得到
`source=simulation_gazebo_camera`、`image.width/height=1920×1080`、
`encoded_width/height=1280×720` 和 `autoaim_valid_solutions=500`。这些结果验证
了默认自瞄路径不再黑屏；渲染相机依赖无头 EGL，本机可用，无 EGL 环境可显式
使用 `--virtual-camera`。

## 7. 数据与视频清单

- 全部 68 次运行：
  [all_runs.csv](../simulation_render/20261224/all_runs.csv) ·
  [all_runs.json](../simulation_render/20261224/all_runs.json)
- 短程矩阵：
  [matrix_short.csv](../simulation_render/20261224/matrix_short.csv) ·
  [matrix_short.json](../simulation_render/20261224/matrix_short.json)
- 短程调参与组合：
  [tuning_short.csv](../simulation_render/20261224/tuning_short.csv) ·
  [tuning_short.json](../simulation_render/20261224/tuning_short.json) ·
  [tuning_combinations_short.csv](../simulation_render/20261224/tuning_combinations_short.csv) ·
  [tuning_combinations_short.json](../simulation_render/20261224/tuning_combinations_short.json)
- 中程验证：
  [validation_medium.csv](../simulation_render/20261224/validation_medium.csv) ·
  [validation_tuning_medium.csv](../simulation_render/20261224/validation_tuning_medium.csv) ·
  [validation_tuning_medium.json](../simulation_render/20261224/validation_tuning_medium.json) ·
  [final_medium.csv](../simulation_render/20261224/final_medium.csv) ·
  [extra_short_medium.csv](../simulation_render/20261224/extra_short_medium.csv)
- 每次运行的局部拒绝、恢复阶段，以及 8 个录包的动态障碍/停车复核字段：
  [diagnostics.csv](../simulation_render/20261224/diagnostics.csv) ·
  [diagnostics.json](../simulation_render/20261224/diagnostics.json)
- 图表：
  [地图对齐图](../simulation_render/20261224/map_alignment.png) ·
  [矩阵柱状图](../simulation_render/20261224/planner_matrix.png)
- 修复前证据：
  [before_fix 视频](../simulation_render/20261224/before_fix_rmul2026_medium_ego_mpc_base.mp4) ·
  [before_fix 海报](../simulation_render/20261224/before_fix_rmul2026_medium_ego_mpc_base.jpg) ·
  [误报航迹截图](../simulation_render/20261224/false_dynamic_track.jpg)
- 自瞄：
  [雷达辅助视频](../simulation_render/20261224/autoaim_lidar_assist.mp4) ·
  [渲染相机视频](../simulation_render/20261224/autoaim_rendered.mp4) ·
  [渲染相机结果 JSON](../simulation_render/20261224/autoaim_rendered_results.json)
- 修复与验收说明：
  [STOP_GO_AND_AUTOAIM_FIX_20261224.md](STOP_GO_AND_AUTOAIM_FIX_20261224.md)
- 原始 MCAP：`run/sim_study_20261224_verified/<规格>/bag/*.mcap`（本轮 8 个录包）；
  修复前三组验收在 `run/sim_study_20261224_fix/`，修复前完整数据在
  `run/sim_study_20261224/`。

## 8. 复现

```bash
# 构建与全量测试
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure

# 修复后全量复跑（显式输出到新目录，保留修复前数据）
OUT=run/sim_study_20261224_verified
for mode in matrix tune combine validate validate_tune extra final; do
  python3 scripts/experiments/simulation_study.py --mode "$mode" --output "$OUT"
done

# 默认渲染相机自瞄、2 Hz 抽帧与视频
python3 scripts/experiments/simulation_study.py --mode autoaim --output "$OUT"

# 例如生成中程 EGO+MPC 回放
python3 scripts/experiments/render_navigation.py \
  "$OUT/validate__ego_mpc_base" \
  --map assets/simulation/maps/rmul_2026.yaml \
  --title "PURE NAV · RMUL 2026" \
  --subtitle "ESDF EGO + MPC · 默认参数" \
  --output assets/docs/simulation_render/20261224/rmul2026_medium_ego_mpc_base.mp4

# 虚拟相机雷达辅助对照
python3 scripts/recordAutoAimLidarAssist.py \
  --output assets/docs/simulation_render/20261224/autoaim_lidar_assist.mp4 \
  --results assets/docs/simulation_render/20261224/autoaim_lidar_assist.json \
  --work-dir run/sim_study_20261224_verified/autoaim_lidar_assist
```

文档重建：

```bash
python3 scripts/generateApiManual.py
# 本机使用 pypandoc 自带的 pandoc
export PATH="$(python3 -c 'import pathlib, pypandoc; print(pathlib.Path(pypandoc.get_pandoc_path()).parent)'):$PATH"
python3 scripts/buildDocs.py
python3 scripts/buildDocs.py --check
python3 scripts/testDocs.py
```

## 9. 结论与后续

1. **地图与里程计问题已在前一轮修复**：`NavigationFrames` 的 Map/Odom 合同
   是 `T_map_odom = I`；真正错位的是二维先验底图的旧 odom `origin`，现已统一到
   Map=World 画布。
2. **停车根因已定位并修复**：Gazebo CPU 静态扫描被当作动态回波送入跟踪器，
   假航迹经跟踪器确认、失联输出、预测时域截断和局部规划拒绝放大，最终让控制器
   输出零速。修复后默认 `full` 模式不再出现这条停车链路；旧报告的矩阵和调参
   结论不能再用作规划器/控制器比较。
3. **当前默认推荐**：综合短程/中程，`grid_esdf_ego + mpc` 搭配
   `cruise_speed_mps=0.8` 最好（短程 3.0 s，中程 7.4 s），路径和计算量均稳定。
   `omni_pid` 需要提高 `translation_kp`；中程验证的
   `translation_kp=1.5 + lookahead_m=0.5` 为 8.2 s，短程 Kp=3.0 的 3.8 s 尚未
   在中程验证。
4. **MINCO Opt 的中程调参仍需验证，MPPI 的调参收益变小**：MINCO Opt 默认短程
   已降到 6.2 s，但中程仍 24.2 s；`max_acceleration_mps2=1.0`（或与
   `obstacle_weight=200` 组合）中程 15.0 s，仍慢于 EGO。MPPI 默认 5.2/12.9 s，
   轻量组合约 4.9/12.4 s；增加样本数会显著提高局部 P95，收益很小。
5. **A*/JPS 在静态场景中不再领先**：A*/JPS 默认 11.6/11.9 s，修复后
   EGO+MPC 速度调参 7.4 s。A*/JPS 不经过局部动态障碍检查，其与 ESDF 局部方法
   在动态障碍场景中的安全差异仍需单独实验，不能由本轮静态场景直接推断。
6. **残留与边界**：录包中仍有 1～2 条静态轮廓假航迹，默认和推荐组合已不再因此
   停车；`minco_opt` 三个激进参数组合仍有局部拒绝，静态占据重叠门控尚未接入
   在线占据图。自瞄默认渲染相机已验收，虚拟相机保留为 `--virtual-camera`
   回退；渲染相机依赖 EGL。未覆盖 NeuPAN、M-detector、实车/真实点云，以及
   12-19 的全部 20 个 MuJoCo 边界场景。
