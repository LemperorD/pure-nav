# 全仓库模块启用状态与未充分利用模块审计

> 审计时间：2026-12-27  
> 范围：`src/navigation/`、`src/auto_aim/`、`src/common/`、`src/driver/`、`src/simulation/`、`src/ui/`、`src/utils/`

本页系统盘点仓库中所有已实现算法与工具模块的实际接入状态，明确区分**默认主线启用**、**可选配置启用**、**曾闲置/未充分接入并已完成修复**以及**历史遗留/仅理论对照**四类，避免优秀实现被埋没在代码树中。

## 一、本次重点盘点与已修复接入的模块

| 模块 | 源码位置 | 审计发现的问题 | 本次落地改进 |
|---|---|---|---|
| **M-Detector 动态前景分割** | [M-detector](../../../src/navigation/perception/M-detector) | 默认未启用；原 `config/perception/m_detector.yaml` 沿用 KITTI 室外大车参数（`depth_map_dur=0.4s`、`depth_thr1=0.5m`、`occluded_map_thr1=3`），在 RoboMaster 室内小尺寸低速目标上召回仅 0.378–0.404，P95 耗时 3.2–12 ms；且无法在调试视图中看到动点前景。 | 1. 针对室内赛场重新标定 [m_detector.yaml](../../../config/perception/m_detector.yaml) 与稀疏复位路径，静态夹具 P95 耗时从 **3.19–3.23 ms 降至 0.78–0.80 ms（4× 加速）**，0.30 m 遮挡测试通过；<br>2. 在 [DynamicPipeline](../../../src/navigation/perception/terrain/dynamic_pipeline.cpp) 新增 **`hybrid`（`kHybrid`）融合模式**：同时运行 M-Detector 与全扫描聚类跟踪，遮挡前景加速运动确认、单帧漏检不断轨，并暴露 `lastMovingPoints()`；<br>3. `config/navigation.yaml` 默认启用 `algorithms.dynamic_obstacles: hybrid`，并将动态障碍航迹与 M-Detector 前景点云输出到快照与 Web/本地 RViz 视图。 |
| **本地 3D RViz 调试视图** | [src/ui/visual](../../../src/ui/visual) | 原 `PURE_NAV_UI_VISUAL` 默认 `OFF`，仅含极简 Pangolin 线框，无网格、扫描、体素、地形、动态障碍与交互选点，仿真脚本也未接入。 | 默认开启 `PURE_NAV_UI_VISUAL=ON`，新增基于 **Qt5 + OpenGL** 的本地 RViz 风格调试程序 `bin/pure_nav_rviz`（自动回退 Pangolin），支持图层树、真三维透视、地面射线 2D Nav Goal 选点、动态障碍与模块运行结果面板；`scripts/runSimulation.sh --rviz` 与 `arena.py --rviz` 一键启动。 |
| **分层日志与全量落盘** | [src/common/log](../../../src/common/log) | `sim_navigation` 未接入日志库，仿真运行期终端无模块执行结果；且不手动设置 `PURE_NAV_LOG_DIR` 时不保存本地全量日志。 | 升级 `pure::common::log` 新增 `configureForApp()` 与内存环形缓冲 `recentRecords()`：终端固定显示带 `[模块]` 标签的 `INFO+` 操作执行结果，全量 `DEBUG` 日志默认自动落盘到 `run/logs/<process>-<时间>-<pid>.log`（并维护 `-latest.log` 链接），同时实时推送至 Web/本地 RViz 底部日志栏。 |
| **导航运行时小陀螺信箱** | [navigation_runtime.cpp](../../../src/navigation/nav_common/runtime/navigation_runtime.cpp) | `GoalMailbox::pollMotion()` 仅在仿真中调用，实车自主 `NavigationRuntime::decide()` 未轮询 `.motion.json`。 | 已在 `NavigationRuntime::decide()` 接入 `goal_mailbox_.pollMotion()`，实现 Web / 本地 RViz 小陀螺切换全链路打通。 |

## 二、已编译但按需切换的算法后端（配置即用）

| 领域 | 默认后端 | 已完整编译并可切换的后端 | 切换配置入口 |
|---|---|---|---|
| **定位 SLAM** | `pointlio`（24 维 `InputState`） | `fasterlio`、`superlio`，以及 `Point-LIO-new` 的 30 维抗饱和 `OutputState`（`solver.imu_model: output`） | `config/navigation.yaml` → `algorithms.slam`；`config/slam/pointlio.yaml` |
| **规划 Planner** | `grid_esdf_ego` | `grid_esdf_minco`、`grid_esdf_minco_opt`、`grid_esdf_mppi`、`grid_esdf_neupan`、`astar`、`astar_bspline`、`jps`、`jps_bspline` | `config/navigation.yaml` → `algorithms.planner`；`config/simulation.yaml` `runtime.planner` |
| **底盘控制 Controller** | 仿真 `mpc` / 实车 `omni_pid` | `mpc`（acados + HPIPM）、`omni_pid` | `config/navigation.yaml` → `algorithms.controller` |
| **动态障碍感知** | `hybrid`（M-Detector + 聚类融合） | `cluster_tracker`、`m_detector` | `config/navigation.yaml` → `algorithms.dynamic_obstacles` |
| **自瞄检测/预测/云台** | `onnxruntime` + `vehicle_ekf` + `gimbal`（`pure_nav.yaml` 默认启用自瞄进程，需在 `config/autoaim.yaml` 配置设备后端） | `color_detector`、`cuda`（TensorRT）、`openvino`；`constant_velocity`（含雷达辅助速度保持）、`outpost`、`rune_small`、`rune_large`；`gimbal_pid`、`gimbal_mpc`、`gimbal_ballistic` | `config/autoaim.yaml`、`config/pure_nav.yaml` |
| **仿真后端** | `gazebosim`（Gazebo Harmonic） | `mujoco`、`classic`（Gazebo Classic），以及独立哨兵双通道动力学工具 `bin/pure_nav_sentry` | `config/simulation/*.yaml`、`scripts/runSimulation.sh` |
| **自动录包 & 标定工具** | 录包默认注释关闭；标定为独立 CLI | `pure_nav_recording`（MCAP 自动录包）、`bin/tools/imu_calibration_cli`、`bin/tools/pure_nav_dynamic_replay`、`bin/tools/pure_nav_slam_cli` | `config/navigation.yaml` `recording:` 段；`bin/tools/` |

## 三、待后续工程化接入或清理的遗留模块

1. **地形分析内核缺少独立 `core::ITerrain` 工厂产品**：[PersistentVoxelMap](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp) 与 [PerFrameHeightMap](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp) 已编译在 `pure_nav_perception` 中，但目前 `NavigationRuntime` 依赖外部 `.so` 后端注入 `modules_.terrain`，仿真使用 `terrainTruth()`。后续实车自主导航可直接基于这两个内核封装默认 `ITerrain` 产品。
2. **ROG-Map 进阶特征未向下游规划器暴露**：`ROG-Map` 的 `ESDFMap::distanceSlice()` 目前仅输出到调试视图，`InfMap` 膨胀与前沿提取在 `validateConfig()` 中关闭；当前局部规划使用独立的 2D `grid_esdf`。
3. **自瞄雷达辅助仅接入 `ConstantVelocityTracker`**：`AutoAimInput::lidar_obstacles` 尚未接入 `VehicleEkfTracker`，且 `src/app/auto_aim.cpp` 在实车链路尚未订阅导航侧动态障碍。
4. **未参与编译的历史/冗余源码**：
   - `src/navigation/slam/Point-LIO/`：已被 `Point-LIO-new/` 取代的旧版本目录（未进入 CMake）。
   - `src/common/common_libs/src/pure_math_tools.cpp`：未加入 `src/common/CMakeLists.txt` 且无引用。
   - `src/common/common_libs/src/filters.cpp`、`src/common/ring_buffer/ring_buffer.cpp`、`src/common/replay/timeline.hpp`：当前仅由单元测试使用。
5. **仅作原理对照的文档条目（无独立 C++ 工厂）**：`DIJKSTRA.md`、`HYBRID_A_STAR.md`、`RRT.md`、`RRT_STAR.md` 均已在各自文档的「公式与代码逐项对应」章节明确标注为理论对照并列出仓库内最相近的实现。
