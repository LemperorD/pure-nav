# 20261224 仿真技术组合与调参实验

本次先修正了仿真中地图显示与里程计坐标不一致的问题，随后在 RMUL 2026 上运行了
68 次快速确定性仿真，覆盖 8 种规划器、2 种控制器、局部规划器调参组合、两段路线
验证和自瞄雷达辅助实验。实验输出包括 CSV/JSON 数据、俯视回放 MP4 和原始 MCAP
录包（位于 `run/sim_study_20261224/`）。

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
- 每个实验记录首次到达时间、终点误差、累计路径、有效指令、局部规划调用/就绪
  次数、局部 P50/P95、`local_rejected` 次数和 MCAP。

`grid_esdf_neupan` 未纳入矩阵：当前机器没有 `.cache/neupan` 推理环境，二进制
明确提示需要先运行 `scripts/experiments/neupan_replay/install.sh`。M-detector
目前没有接入仿真二进制的 `--dynamic-obstacles` 选择入口，因此动态障碍矩阵使用
默认的 `cluster_tracker`。

实验参数通过 [`scripts/experiments/simulation_study.py`](../../../scripts/experiments/simulation_study.py)
临时写入对应模块的 `config.yaml`，每次运行后恢复原文件；结果记录在 JSON/CSV 中。
所有实验共用同一份 `config/simulation.yaml` 世界配置。
同时修复了 `/pn/global_route`、`/pn/local_trajectory` 轨迹消息中重复花括号导致的
无效 JSON；回归测试会在 MCAP 中逐条解析消息并检查路径点字段，后续视频和离线
分析可以读取完整轨迹。

### 2.1 一个影响解释的重要现象

当前 Gazebo 仿真把完整注册扫描送入 `DynamicTracker`，静态墙体和场地结构也会
形成聚类，产生 1～7 个确认的动态航迹；这些航迹不是真实运动物体。由于局部规划
要求动态障碍的预测期限足够长，过期航迹会让局部规划返回 `kUnsafe`。日志中的
`local_rejected` 就是这一拒绝路径。A* 和 JPS 不经过这条局部动态障碍检查，所以
它们的 `local_rejected` 为 0，不能和 ESDF 局部规划器直接比较动态安全性。
这是本次实验最明显的混杂因素，也是到点时间波动和频繁短暂停车的首要原因。

![误报动态航迹示例](../simulation_render/20261224/false_dynamic_track.jpg)

## 3. 规划器 × 控制器矩阵（短程 30 s）

![短程矩阵结果](../simulation_render/20261224/planner_matrix.png)

| 规划器 | 控制器 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `grid_esdf_ego` | mpc | 是 | 9.6 | 0.094 | 2.216 | 0.65 | 48 |
| `grid_esdf_ego` | omni_pid | 是 | 18.0 | 0.099 | 2.175 | 0.57 | 93 |
| `grid_esdf_minco` | mpc | 是 | 16.6 | 0.089 | 2.302 | 0.62 | 87 |
| `grid_esdf_minco` | omni_pid | 是 | 19.6 | 0.099 | 2.332 | 0.86 | 105 |
| `grid_esdf_minco_opt` | mpc | 是 | 20.0 | 0.094 | 2.215 | 4.35 | 128 |
| `grid_esdf_minco_opt` | omni_pid | 是 | 19.4 | 0.100 | 2.181 | 4.65 | 103 |
| `grid_esdf_mppi` | mpc | 是 | 22.2 | 0.115 | 2.602 | 1.01 | 160 |
| `grid_esdf_mppi` | omni_pid | 是 | 17.8 | 0.118 | 2.330 | 1.03 | 119 |
| `astar` | mpc | 是 | 4.6 | 0.081 | 2.257 | 0.75 | 0 |
| `astar` | omni_pid | 是 | 7.5 | 0.099 | 2.193 | 0.75 | 0 |
| `astar_bspline` | mpc | 是 | 4.6 | 0.087 | 2.253 | 3.71 | 0 |
| `astar_bspline` | omni_pid | 是 | 7.9 | 0.099 | 2.201 | 3.86 | 0 |
| `jps` | mpc | 是 | 4.7 | 0.085 | 2.262 | 0.71 | 0 |
| `jps` | omni_pid | 是 | 7.4 | 0.099 | 2.212 | 0.75 | 0 |
| `jps_bspline` | mpc | 是 | 4.7 | 0.084 | 2.287 | 1.61 | 0 |
| `jps_bspline` | omni_pid | 是 | 7.5 | 0.100 | 2.220 | 1.66 | 0 |

结论：

- 所有 16 个组合都在 30 s 内到达，终点误差均小于 0.12 m 容差。
- 除 `grid_esdf_mppi` 外，MPC 都比 Omni PID 更早到达：ESDF EGO 从 18.0 s 降到
  9.6 s；MPPI 是反例，MPC 为 22.2 s，慢于 PID 的 17.8 s，不过 MPC 的路径更短。
- A*/JPS 系列的 4.6～4.7 s 主要来自每 0.1 s 重规划且不做局部动态障碍检查；
  它们的优势不能直接外推到动态障碍场景。
- B-spline 版本没有改善到达时间，A* B-spline 的局部 P95 从 0.75 ms 升到
  3.71 ms；它提供平滑路径，但在本次短程对比中没有时间收益。
- 局部规划器的 `local_rejected` 集中在 48～160 次，来源于 2.1 节的误报航迹。
  因此“到点时间”应理解为当前仿真系统时间，而不是纯规划器计算时间。

## 4. 短程调参扫描

所有参数只调整对应模块的 `config.yaml`，其余保持默认；每次运行后已恢复。
完整原始结果见
[`tuning_short.csv`](../simulation_render/20261224/tuning_short.csv)、
[`tuning_combinations_short.csv`](../simulation_render/20261224/tuning_combinations_short.csv)
和 [`all_runs.csv`](../simulation_render/20261224/all_runs.csv)。

### 4.1 EGO + MPC

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 9.6 | 0.094 | 2.216 | 0.55 | 48 |
| `speed_0.3` | `cruise_speed_mps=0.3` | 是 | 21.6 | 0.093 | 2.232 | 0.38 | 136 |
| `speed_0.7` | `cruise_speed_mps=0.7` | 是 | 6.4 | 0.090 | 2.233 | 0.73 | 28 |
| `smooth_200` | `smoothing_samples=200` | 是 | 13.4 | 0.091 | 2.228 | 0.56 | 85 |
| `lookahead_0.2` | `lookahead_m=0.2` | 是 | 9.6 | 0.094 | 2.216 | 0.55 | 48 |
| `lookahead_0.5` | `lookahead_m=0.5` | 是 | 9.6 | 0.094 | 2.216 | 0.63 | 48 |
| `speed_0.8` | `cruise_speed_mps=0.8` | 是 | 6.4 | 0.099 | 2.452 | 2.07 | 27 |
| `speed_1.0` | `cruise_speed_mps=1.0` | 是 | 6.4 | 0.099 | 2.452 | 2.02 | 27 |

`cruise_speed_mps` 是最有效的调节项：从 0.5 提到 0.7，首次到达从 9.6 s 降到
6.4 s；继续提到 0.8/1.0 不再缩短时间，却把路径从 2.23 m 拉长到 2.45 m，
局部 P95 从约 0.7 ms 升到约 2 ms。`smoothing_samples=200` 反而更慢；
MPC 的 `lookahead_m` 在 0.2～0.5 m 范围内没有改变短程到点时间。

### 4.2 EGO + Omni PID

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 18.0 | 0.099 | 2.175 | 0.57 | 93 |
| `kp_0.5` | `translation_kp=0.5` | 否 | -1.0 | 0.278 | 2.000 | 0.57 | 158 |
| `kp_1.5` | `translation_kp=1.5` | 是 | 13.2 | 0.099 | 2.224 | 0.54 | 69 |
| `lookahead_0.5` | `lookahead_m=0.5` | 是 | 15.4 | 0.100 | 2.206 | 0.55 | 88 |
| `kp_2.0` | `translation_kp=2.0` | 是 | 11.2 | 0.099 | 2.446 | 0.61 | 57 |
| `kp_3.0` | `translation_kp=3.0` | 是 | 9.2 | 0.097 | 2.261 | 0.56 | 52 |
| `kp_1.5_look_0.5` | `translation_kp=1.5, lookahead_m=0.5` | 是 | 8.6 | 0.096 | 2.254 | 0.55 | 40 |

PID 对 `translation_kp` 很敏感：0.5 在 30 s 内未到达，1.5 提升到 13.2 s，
3.0 进一步到 9.2 s；但 Kp 越大路径越长。组合 `Kp=1.5 + lookahead=0.5`
在该短程场景中最好。PID 的局部 P95 与 MPC 接近，差异主要来自跟踪速度而不是
局部规划。

### 4.3 MINCO Opt + MPC

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 20.0 | 0.094 | 2.215 | 4.23 | 128 |
| `accel_1.0` | `max_acceleration_mps2=1.0` | 是 | 15.2 | 0.094 | 2.195 | 5.00 | 73 |
| `accel_3.0` | `max_acceleration_mps2=3.0` | 是 | 13.0 | 0.088 | 2.246 | 4.23 | 70 |
| `obstacle_50` | `obstacle_weight=50.0` | 是 | 16.8 | 0.096 | 2.202 | 7.02 | 102 |
| `obstacle_200` | `obstacle_weight=200.0` | 是 | 14.6 | 0.093 | 2.212 | 4.18 | 75 |
| `iter_200_100` | `shape_iterations=200, refine_iterations=100` | 是 | 20.0 | 0.094 | 2.215 | 4.67 | 128 |
| `accel_3_obstacle_200` | `max_acceleration_mps2=3.0, obstacle_weight=200.0` | 是 | 15.2 | 0.090 | 2.233 | 5.91 | 88 |

短程上提高加速度上限或障碍权重都能缩短到点时间；但中程验证显示这种收益不稳定，
详见下一节。

### 4.4 MPPI + MPC

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `base` | 默认 | 是 | 22.2 | 0.115 | 2.602 | 1.04 | 160 |
| `samples_513` | `mppi_samples=513` | 是 | 13.9 | 0.115 | 2.263 | 1.82 | 85 |
| `iterations_4` | `mppi_iterations=4` | 是 | 15.4 | 0.113 | 2.488 | 1.79 | 98 |
| `temperature_0.15` | `mppi_temperature=0.15` | 是 | 12.7 | 0.114 | 2.286 | 1.02 | 74 |
| `noise_0.2` | `mppi_noise_std_mps=0.2` | 是 | 15.4 | 0.115 | 2.302 | 1.06 | 100 |
| `temperature_0.1` | `mppi_temperature=0.1` | 是 | 12.8 | 0.115 | 2.265 | 1.04 | 75 |
| `temp_0.15_samples_513` | `mppi_temperature=0.15, mppi_samples=513` | 是 | 13.2 | 0.114 | 2.229 | 1.82 | 81 |
| `temp_0.15_iter_4` | `mppi_temperature=0.15, mppi_iterations=4` | 是 | 11.6 | 0.116 | 2.222 | 1.78 | 65 |
| `temp_0.15_samples_513_iter_4` | 三项组合 | 是 | 9.7 | 0.114 | 2.228 | 3.29 | 47 |
| `samples_1025_short` | `mppi_samples=1025` | 是 | 13.8 | 0.115 | 2.238 | 3.31 | 86 |

MPPI 对采样数和温度最敏感。增加样本数或降低温度能明显缩短到点时间；三项组合
在短程达到 9.7 s，但局部 P95 升到 3.29 ms。需要结合中程结果选择鲁棒配置。

## 5. 中程路线验证（45 s）

中程路线长约为短程的 2.5 倍，验证调参是否能迁移。下表汇总了不重复的配置；
完整的验证记录见
[`validation_medium.csv`](../simulation_render/20261224/validation_medium.csv)、
[`validation_tuning_medium.csv`](../simulation_render/20261224/validation_tuning_medium.csv)、
[`final_medium.csv`](../simulation_render/20261224/final_medium.csv) 和
[`extra_short_medium.csv`](../simulation_render/20261224/extra_short_medium.csv)。

| 规格 | 参数 | 到达 | 首次到达 s | 终点误差 m | 路径 m | 局部 P95 ms | local_rejected |
|---|---|---|---:|---:|---:|---:|---:|
| `ego_mpc_base` | 默认 | 是 | 21.4 | 0.088 | 5.769 | 0.45 | 96 |
| `ego_mpc_speed_0.7` | `cruise_speed_mps=0.7` | 是 | 17.4 | 0.092 | 5.729 | 0.51 | 91 |
| `ego_mpc_speed_0.8` | `cruise_speed_mps=0.8` | 是 | 16.0 | 0.076 | 5.724 | 1.11 | 86 |
| `ego_pid_base` | 默认 | 是 | 35.2 | 0.112 | 5.777 | 0.48 | 172 |
| `ego_pid_tuned` | `translation_kp=1.5, lookahead_m=0.5` | 是 | 17.6 | 0.095 | 5.870 | 0.46 | 92 |
| `minco_opt_base` | 默认 | 是 | 27.6 | 0.085 | 5.805 | 3.56 | 130 |
| `minco_opt_accel_3` | `max_acceleration_mps2=3.0` | 是 | 38.0 | 0.086 | 6.101 | 3.48 | 217 |
| `minco_opt_accel_1` | `max_acceleration_mps2=1.0` | 是 | 39.6 | 0.090 | 5.835 | 4.97 | 215 |
| `minco_opt_obstacle_200` | `obstacle_weight=200.0` | 是 | 32.4 | 0.088 | 5.895 | 4.00 | 162 |
| `minco_opt_accel_1_obstacle_200` | 两项组合 | 是 | 38.4 | 0.084 | 6.009 | 4.62 | 194 |
| `mppi_base` | 默认 | 是 | 31.5 | 0.113 | 5.871 | 1.06 | 184 |
| `mppi_combined` | 温度 0.15 + 513 样本 + 4 迭代 | 是 | 29.0 | 0.114 | 5.904 | 3.28 | 164 |
| `mppi_temperature_0.15` | `mppi_temperature=0.15` | 是 | 33.0 | 0.115 | 6.060 | 1.06 | 197 |
| `mppi_samples_513` | `mppi_samples=513` | 是 | 24.1 | 0.113 | 5.907 | 1.81 | 114 |
| `mppi_samples_1025` | `mppi_samples=1025` | 是 | 23.2 | 0.112 | 5.866 | 3.32 | 104 |
| `astar_mpc` | 默认 | 是 | 11.6 | 0.094 | 5.764 | 0.80 | 0 |
| `jps_mpc` | 默认 | 是 | 11.9 | 0.089 | 5.877 | 0.78 | 0 |

中程验证结论：

- EGO+MPC 的提速迁移有效：速度 0.7 m/s 从 21.4 s 降到 17.4 s，速度 0.8 m/s
  进一步到 16.0 s；0.8 m/s 的局部 P95 约 1.11 ms，仍低于 MINCO Opt。
- EGO+PID 的调参迁移更明显：`Kp=1.5 + lookahead=0.5` 从 35.2 s 降到
  17.6 s，接近 MPC。
- MINCO Opt 的短程调参在中程全部退化：基线 27.6 s，提高加速度、降低加速度、
  调整障碍权重和组合都在 32.4～39.6 s。当前数据支持保留默认 MINCO Opt 配置，
  不能把短程 13.0 s 当作通用调参结论。
- MPPI 在中程的最佳单一改动是 513 样本（24.1 s），1025 样本略快到 23.2 s
  但局部 P95 从 1.81 ms 升到 3.32 ms；短程最优的三项组合只有 29.0 s，说明
  短程组合存在路线过拟合。
- A*/JPS 仍然最快，但它们没有走局部动态障碍检查；在需要安全让行的场景中，
  这一比较不成立。

### 5.1 视频

以下视频由 `scripts/experiments/render_navigation.py` 从 MCAP 绘制，均显示
同一世界、同一 Map=World 坐标、先验底图、地形、全局/局部轨迹、动态障碍、
车辆轨迹和速度曲线：

- [ESDF EGO + MPC 默认参数](../simulation_render/20261224/rmul2026_medium_ego_mpc_base.mp4)
- [ESDF EGO + MPC 速度 0.7 m/s](../simulation_render/20261224/rmul2026_medium_ego_mpc_speed0.7.mp4)
- [ESDF EGO + MPC 速度 0.8 m/s](../simulation_render/20261224/rmul2026_medium_ego_mpc_speed0.8.mp4)
- [ESDF EGO + Omni PID Kp=1.5 / lookahead=0.5](../simulation_render/20261224/rmul2026_medium_ego_pid_kp1.5.mp4)
- [ESDF MINCO Opt + MPC 默认参数](../simulation_render/20261224/rmul2026_medium_minco_opt_base.mp4)
- [ESDF MPPI + MPC 513 样本](../simulation_render/20261224/rmul2026_medium_mppi_samples513.mp4)

## 6. 自瞄雷达动态航迹辅助

用现有虚拟相机场景比较视觉单独与视觉+模拟雷达动态航迹，场景在 4～5 s 设置
1 s 视觉遮挡；雷达输入为合成点簇，延迟 80 ms、噪声 0.02 m。

| 指标 | 纯视觉 | 视觉 + 雷达 |
|---|---:|---:|
| 遮挡窗口有效帧 | 5 / 17 | 17 / 17 |
| 遮挡窗口平均角误差 | 0.0565 rad（3.24°） | 0.0244 rad（1.40°） |
| 遮挡窗口最大角误差 | 0.1146 rad（6.57°） | 0.0277 rad（1.58°） |
| 全程平均角误差 | 0.0216 rad | 0.0161 rad |
| 有效解 | 364 | 400 |

![自瞄雷达辅助接触表](../simulation_render/20261224/autoaim_lidar_assist_contact.jpg)

[下载自瞄对比视频](../simulation_render/20261224/autoaim_lidar_assist.mp4)
 · [JSON](../simulation_render/20261224/autoaim_lidar_assist.json)
 · [逐帧 CSV](../simulation_render/20261224/autoaim_lidar_assist.csv)

这验证的是“雷达动态航迹合同 + 自瞄消费端”，不包含真实 MID360 扫描、M-detector
或真实相机标定；合成航迹不能替代实车验证。

## 7. 数据与视频清单

- 全部 68 次运行：
  [all_runs.csv](../simulation_render/20261224/all_runs.csv) ·
  [all_runs.json](../simulation_render/20261224/all_runs.json)
- 短程矩阵：
  [matrix_short.csv](../simulation_render/20261224/matrix_short.csv) ·
  [matrix_short.json](../simulation_render/20261224/matrix_short.json)
- 短程调参与组合：
  [tuning_short.csv](../simulation_render/20261224/tuning_short.csv) ·
  [tuning_combinations_short.csv](../simulation_render/20261224/tuning_combinations_short.csv)
- 中程验证：
  [validation_medium.csv](../simulation_render/20261224/validation_medium.csv) ·
  [validation_tuning_medium.csv](../simulation_render/20261224/validation_tuning_medium.csv)
- 每次运行的 `local_rejected` / 最大误报航迹数：
  [diagnostics.csv](../simulation_render/20261224/diagnostics.csv)
- 图表：
  [地图对齐图](../simulation_render/20261224/map_alignment.png) ·
  [矩阵柱状图](../simulation_render/20261224/planner_matrix.png)
- 原始 MCAP：`run/sim_study_20261224/<规格>/bag/*.mcap`（运行产物目录，
  每个约 29 MB），8 个录包来自中程验证。

## 8. 复现

```bash
# 构建
bash scripts/autoBuild.sh project --tests

# 矩阵、短程调参、组合、中程验证、补测
python3 scripts/experiments/simulation_study.py --mode matrix
python3 scripts/experiments/simulation_study.py --mode tune
python3 scripts/experiments/simulation_study.py --mode combine
python3 scripts/experiments/simulation_study.py --mode validate
python3 scripts/experiments/simulation_study.py --mode validate_tune
python3 scripts/experiments/simulation_study.py --mode extra
python3 scripts/experiments/simulation_study.py --mode final

# 从某次录包生成回放视频
python3 scripts/experiments/render_navigation.py \
  run/sim_study_20261224/final__mppi_samples_513 \
  --map assets/simulation/maps/rmul_2026.yaml \
  --title "PURE NAV · RMUL 2026" \
  --subtitle "ESDF MPPI + MPC · 513 samples" \
  --output assets/docs/simulation_render/20261224/rmul2026_medium_mppi_samples513.mp4

# 自瞄雷达辅助对照
python3 scripts/recordAutoAimLidarAssist.py \
  --work-dir run/sim_study_20261224/autoaim \
  --output assets/docs/simulation_render/20261224/autoaim_lidar_assist.mp4
```

## 9. 结论与后续

1. **坐标问题已经定位并修复**：`NavigationFrames` 的 Map/Odom 合同本身是
   `T_map_odom = I`；真正错位的是二维先验底图的旧 odom `origin`。修复后底图与
   地形、车辆、轨迹统一在 Map=World 画布。
2. **当前默认推荐**：短程/中程综合看，`grid_esdf_ego + mpc` 是时间、路径和
   计算量的平衡点；`cruise_speed_mps` 0.7～0.8 有效，但 0.8 的局部 P95 更高。
   `omni_pid` 需要更高的 `translation_kp`，否则会显著变慢或无法到达。
3. **MINCO Opt 和 MPPI 不能只按短程最优调参**：短程最优配置在中程可能倒退。
   对这两者，建议先固定默认或中等参数，再按具体路线验证。
4. **先处理动态跟踪误报**：Gazebo 仿真的静态墙/场地会生成 1～7 条确认航迹，
   触发大量 `local_rejected`，是本次到点时间的主要噪声源。建议给 Gazebo 提供
   类似 MuJoCo 的 `nonstatic_returns` 过滤，或给仿真 CLI 增加
   `--dynamic-obstacles none/cluster_tracker/m_detector` 消融开关，然后再做纯
   规划器/控制器对比。当前结果更适合回答“现有仿真系统表现如何”，不宜直接
   推断真实动态场景中的规划器优劣。
5. **覆盖边界**：没有运行 NeuPAN 环境、M-detector 消融、实车数据或硬件驱动；
   所有视频来自快速确定性真值仿真，不是 Gazebo 渲染传感器画面。
