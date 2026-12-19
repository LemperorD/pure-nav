# 20261218 分支合入、功能清单与自动 MCAP 录包

> 本文记录 2026-12-18 合入时的分支位置和测试结果。文中的远端状态仅对应当时的快照。日常操作请看[录包与性能采样](../guides/RECORDING_AND_PROFILING.md)。

本次工作分两部分：先把当前所有分支的新功能合入 `main`，审计合并前后已有的功能并
给出仿真测试方案；再实现按车辆运动自动开始/停止的调试录包。录包输出标准 MCAP，
可以直接用 Foxglove 打开，不引入 ROS。

## 1. 分支审计与合入结果

合并前 `main` 位于 `e1b9db0`，唯一不在主线历史中的本地分支是
`feat/thread-budget`（`0f8b8e8`）。本次执行：

```bash
git switch main
git merge --ff-only feat/thread-budget
```

结果 `main` 快进到 `0f8b8e8`，所有检查过的本地和远端分支都成为 `main` 的祖先。
随后在 `feat/debug-recording` 上新增自动录包（代码提交 `6a062b1`、`3d03fb2`、
`6c955a7`）及本文档，测试通过后合回 `main`。`origin/main` 仍停在 `aabd892`，
最终本地 `main` 领先 15 个提交，未推送到远端。

| 分支/引用 | 提交 | 与 `main` 的关系 | 说明 |
| --- | --- | --- | --- |
| `feat/thread-budget` | `0f8b8e8` | 本次合入 | 分阶段性能采样与线程预算方案 |
| `feat/autoaim-lidar-assist` | `e1b9db0` | 合并前就是 `main` | 雷达动态航迹视觉丢失保持 |
| `feat/autoaim-ballistics` | `b83f5d0` | 已是祖先 | 弹道拦截与发射许可及归档 |
| `feat/hwsentrynav-dynamic-obstacles` | `856dc4c` | 已是祖先 | 动态障碍时间轴与入门指南 |
| `feat/sentry-nav-migration` | `a833f5e` | 已是祖先 | 仿真目录分层与 MINCO 接入 |
| `codex/step-chassis-mjcf` | `b881d56` | 已通过 `aabd892` 合入 | STEP 底盘 MuJoCo 场景 |
| `mujoco`、`origin/mujoco` | `92d6440` | 已通过 `224156b` 合入 | 运动学 MuJoCo 后端 |
| `origin/slam` | `d0dc9df` | 已是祖先 | 多后端检测、API 手册等 |
| `origin/codex/pointlio-ikfom` | `a5539db` | 已通过 `aabd892` 合入 | Point-LIO 模板化实现 |
| `origin/codex/replanning` | `4f7c9e1` | 已是祖先 | 导航数据流与调试文档 |

工作区另有一个未跟踪的 `assets/简化模型.STEP`，既不属于任何分支，也没有被本次
合入或录包功能引用，保持原样。

## 2. 合并前后新增功能清单

以远端合并前基线 `origin/main`（`aabd892`）为“合并前”，本地 `main` 的
`0f8b8e8` 为“合并后”，共增加 11 个提交。除 `0f8b8e8` 外的 10 个提交在合并前
就已经位于本地 `main`，本次 merge 动作本身只新增性能采样这一项；下表按功能
归并，便于对照代码与验证方案。

| 功能 | 主要提交 | 现在能做什么 | 详细文档 |
| --- | --- | --- | --- |
| MINCO 规划后端 | `4bdd9da`、`3472140`、`c68abb2` | 两级规划可选择 `grid_esdf_minco` 与 `grid_esdf_minco_opt`，提供 Gazebo 用例 | [导航入门指南](../navigation/NAVIGATION_TUTORIAL.md) |
| 仿真目录分层 | `a833f5e` | `src/simulation` 按后端、桥接、公共构造和测试分层，下游只走公共路径 | [仿真说明](../../../src/simulation/README.md) |
| 动态障碍时间轴 | `c24ad74`、`856dc4c` | 航迹身份/确认、速度关联、预测时间索引与局部避障，目标在到达前离开则可通过 | [动态障碍报告](HWSENTRYNAV_DYNAMIC_OBSTACLES_20261217.md) |
| 导航教学文档重整 | `7262a65`、`856dc4c` | 按“我在哪、周围有什么、怎么走、怎么走稳、出错怎么办、跨地形”组织并保留数学建模 | [导航入门指南](../navigation/NAVIGATION_TUTORIAL.md) |
| 自瞄弹道与发射许可 | `2b60de0`、`b83f5d0` | `gimbal_ballistic` 输出拦截 yaw/pitch、飞行时间与 `fire_authorized` | [弹道报告](AUTOAIM_BALLISTICS_20261217.md) |
| 雷达辅助自瞄 | `e1b9db0` | 雷达动态航迹在视觉丢失时保持目标，支持噪声/延迟仿真 | [雷达辅助报告](AUTOAIM_LIDAR_ASSIST_20261217.md) |
| 性能采样与线程预算 | `0f8b8e8` | 仿真 `--profile` 输出各阶段调用数、均值、p50/p95/max；记录跨地图占用与线程预算 | [线程预算报告](THREAD_BUDGET_20261217.md) |
| 自动调试录包（本次新增） | `6a062b1`、`3d03fb2`、`6c955a7` | 按运动/事件自动开始，静止后自动停止，输出 MCAP 供 Foxglove 查看 | [自动录包模块](../../../src/common/recording/README.md) |

## 3. 新功能仿真测试方案

### 3.1 通用准备

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
```

本次最终构建的完整 CTest 为 83/83（见第 5 节）；2026-12-17 的历史记录是 80/80。
下列“已有自动测试”可以直接由 CTest 选择执行，手动命令用于观察指标和复现实验。

### 3.2 MINCO 规划

已有自动测试：`grid_esdf_ego`、`grid_esdf_minco`、`grid_esdf_minco_opt` 以及
`gazebosim_navigation_minco_opt`。

```bash
ctest --test-dir build -R '^grid_esdf_(ego|minco|minco_opt)$' --output-on-failure
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --planner grid_esdf_minco_opt --goal -3.8 3.5 --duration 12 --fast \
  --require-arrival --snapshot /tmp/pure-nav-minco.json
```

预期：`arrived` 为 true，终点距离小于 0.2 m；与默认 `grid_esdf_ego` 相比可观察
到达时间和 `local_plan` 耗时变化。有效性范围是短距离仿真闭环，不代表所有地图
都能复现；更长的多地图对照见线程预算报告。

### 3.3 动态障碍

已有自动测试：`dynamic_tracker` 和 `grid_esdf_ego` 中的交叉目标、过期证据和
时间点碰撞用例。

```bash
ctest --test-dir build -R '^(dynamic_tracker|grid_esdf_ego)$' --output-on-failure
ctest --test-dir build -R '^gazebosim_navigation_recovery$' --output-on-failure
```

当前仿真场地没有持续运动的第三方障碍车，因此**导航闭环**还没有“移动目标从
路线前方穿过”的完整用例。建议的扩展方案：在 `config/simulation` 新增一个
带移动盒体或目标车的世界，使用 `perception::DynamicTracker` 把真值轨迹送入
`terrain.dynamic_obstacles`；用 `--record` 同时录包，验收条件是：

1. 障碍未确认或速度低于门限时按静态几何处理，不产生漂移预测；
2. 目标在车体到达前离开路线时，局部轨迹允许通过其后方；
3. 目标恰好在到达时刻占据终点时，规划不发布有效路径；
4. 目标移开后录制中的手动/自动事件保留，后续重规划可恢复。

`gazebosim_autoaim_lidar_closed_loop` 覆盖的是自瞄消费雷达航迹，不是导航避障，
不能替代上述场景。

### 3.4 仿真目录分层

```bash
ctest --test-dir build -R \
  '^(simulation_contracts|gazebosim_contracts|mujoco_contracts|simulation_navigation_frames)$' \
  --output-on-failure
```

预期：各后端合同测试通过，`simulation` 公共入口可独立构建。

### 3.5 文档与索引

```bash
python3 scripts/buildDocs.py --check
python3 scripts/docs/testDocs.py
```

修改或新增 `assets/docs` 下 Markdown 后应先运行 `python3 scripts/buildDocs.py`，
再检查门户与链接；接口声明变化还需运行 `python3 scripts/generateApiManual.py`。

### 3.6 弹道拦截与发射许可

已有自动测试：`autoaim_gimbal_control`，覆盖低弧飞行时间、拦截方向、发射延迟、
预测覆盖和 `fire_authorized` 撤销条件。

```bash
ctest --test-dir build -R '^autoaim_gimbal_control$' --output-on-failure
```

现有虚拟相机闭环固定使用 `gimbal` 几何解算，没有把 `gimbal_ballistic` 接入
`AutoAimSimulation`。闭环验收的下一步是在
`src/simulation/bridge/autoaim_simulation.cpp` 增加可选解算器配置，并让
`gazebosim_autoaim_closed_loop` 对运动目标检查 `fire_authorized` 只在准误差、
目标年龄、反馈年龄和预测覆盖同时满足时保持；当前只能用单测验证数学和许可
逻辑，不能用仿真声称实弹命中率。

### 3.7 雷达辅助自瞄

已有自动测试：`gazebosim_autoaim_lidar_closed_loop`，使用
`config/simulation/autoaim_lidar.yaml` 在视觉遮挡后提供带噪声和延迟的雷达航迹。

```bash
ctest --test-dir build -R '^gazebosim_autoaim_lidar_closed_loop$' --output-on-failure
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --autoaim-config config/simulation/autoaim_lidar.yaml \
  --autoaim-snapshot /tmp/pure-nav-aim.json \
  --snapshot /tmp/pure-nav-nav.json --duration 8 --fast
```

预期：遮挡开始后快照中 `prediction.lidar_assisted` 置位，目标航迹速度仍可预测，
恢复视觉后回到普通检测；该测试只验证动态航迹合同，不运行 M-detector 或真实
MID360。

### 3.8 性能采样与线程预算

```bash
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --goal -3.8 3.5 --duration 15 --fast --profile --require-arrival \
  --snapshot /tmp/pure-nav-profile.json
```

预期：末尾 JSON 出现 `profile.stages`，包含 `terrain_truth`、`lidar_scan`、
`occupancy_mapper`、`dynamic_tracker`、`global_plan`、`local_plan`、`control`、
`physics` 等阶段的调用次数、总耗时、均值、p50/p95/max；重复至少 3 次并记录峰值
RSS。仿真物理和真值扫描不能直接当作实机负载，线程预算与多地图结果见
[线程预算报告](THREAD_BUDGET_20261217.md)。

### 3.9 自动录包

新增自动测试：

```bash
ctest --test-dir build -R \
  '^(common_recording|gazebosim_navigation_recording)$' --output-on-failure
```

- `common_recording`：校验 MCAP 结构、DataEnd CRC、预录、静止不创建文件、运动
  自动开始、静止自动停止、事件触发和停止原因。
- `gazebosim_navigation_recording`：在 Gazebo 中先跑 2 秒无目标静止场景，要求
  `recording_files` 为 0 且目录没有 `.mcap`；再跑 13 秒目标导航，要求到达、恰好
  产生一个文件、录制事件中开始原因为 `motion`、停止原因为 `stationary`，并检查
  状态/命令/点云/地形/路线主题和 Schema。

手动复现和 Foxglove 验证：

```bash
rm -rf /tmp/pure-nav-recording
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --goal -3.8 3.5 --duration 13 --fast --require-arrival \
  --snapshot /tmp/nav.json --record /tmp/pure-nav-recording \
  --record-start-motion 0.2 --record-stationary-stop 3 \
  --record-event-hold 0.2
ls -lh /tmp/pure-nav-recording/*.mcap
```

在 Foxglove 中打开 `.mcap`：3D 面板固定 `map` 坐标系，添加 `/pn/scan`、
`/pn/surface`、`/pn/global_route_points`、`/pn/local_trajectory_points` 和
`/pn/pose`；Raw Messages 查看 `/pn/state`、`/pn/command`、`/pn/terrain`、
`/pn/dynamic_obstacles` 与 `/pn/recording`；Plot 面板可用 `/pn/state` 的
`speed_mps` 或 `/pn/command` 的 `vx`、`vy` 观察自动停止前后的速度。当前没有
Chunk 压缩和 Summary 索引，文件较大、加载时可顺序扫描数据段。

实机导航进程的验证需要同时具备 `recording.directory` 和实际后端（或 Livox 输入）。
没有真实后端时，仓库的离线回放脚本只处理单帧，不能证明连续运动自动停止；
`NavigationConfig` 的解析、字段校验以及录包器本身分别由 `app_runtime` 和
`common_recording` 覆盖。实机验证步骤：

```yaml
# config/navigation.yaml 片段
recording:
  directory: ../run/recordings
  stationary_stop_s: 10
```

启动 `bin/pure_nav` 或 `bin/pure_nav_navigation_process` 后用 Web 目标让车运动，
停车等待超过 10 秒，确认目录中生成一个 `.mcap` 且日志出现
`recording files=...`；再给新目标确认生成第二个文件。若定位/后端缺失，录包线程
随导航进程一起停止，不会遗留未完成的帧。

## 4. 自动录包设计与实现

### 4.1 文件与数据流

新增 `pure_nav_recording` 库：

- `mcap_writer.*`：最小 MCAP 写入器，写 magic、Header、Schema、Channel、Message、
  DataEnd（带 CRC32）和 Footer；不写 Chunk/Summary，不依赖 MCAP SDK。
- `auto_recorder.*`：独立工作线程、有界命令队列、预录缓冲、运动/事件状态机、
  自动停止、大小/时长轮转和文件状态统计。
- `navigation_recorder.*`：把 `NavigationState`、`ChassisCommand`、`TerrainMap`、
  `Trajectory`、点云、IMU 和事件编码成 JSON 与 Foxglove Schema，并接入导航运行时。

数据流为：

```text
运动/事件 -> AutoRecorder 命令队列 -> 工作线程 -> MCAP 文件
                     ↑                           ↑
导航状态/命令/点云/地形/路线/事件     /pn/state /pn/command /pn/scan ...
```

写盘不阻塞导航线程；队列满时丢弃并计数，开始阶段的点云可能比首次状态晚一帧
出现。当前记录的是导航数据主题，不是 Livox 原始 UDP 以太网数据包。

### 4.2 自动开始与自动停止

- 运动判断使用 `NavigationState.linear_velocity` 的水平速度和
  `angular_velocity.z` 的偏航角速度；任一连续超过门限达 `start_motion_s` 后开始，
  原地小陀螺会持续录制而不会因平移速度为零被误判静止。
- 重要事件包括定位丢失/退化、会话切换和仿真卡滞恢复的 `backing_off`/
  `replanning`/`blocked`；`checking_stall` 和正常 `tracking` 只记录事件，不触发
  开始，避免启动瞬间误产生文件。
- 静止超过 `stationary_stop_s` 且距最近事件超过 `event_hold_s` 后停止。默认
  10 秒静止停止、5 秒事件保持；仿真 CLI 可以覆盖这两个值。
- 达到 `max_file_bytes` 或 `max_file_duration_s` 时写轮转事件并新建文件。文件
  名含本地时间、PID 和递增序号。
- 开始前保留 `pre_roll_s` 内轻量主题，默认 2 秒；点云不预录，开始后才复制，
  避免车辆静止时持续序列化大数组。

### 4.3 主题与 Foxglove

主要主题：`/pn/state`、`/pn/pose`、`/pn/command`、`/pn/global_route`、
`/pn/local_trajectory`、`/pn/terrain`、`/pn/dynamic_obstacles`、`/pn/scan`、
`/pn/map`、`/pn/surface`、`/pn/esdf`、`/pn/imu`、`/pn/event`，以及
`/pn/recording` 的内部启停记录。完整频率、字段和 Schema 说明见
[自动录包模块](../../../src/common/recording/README.md)。

点云与位姿使用 Foxglove 内置 Schema 名称（`foxglove.PointCloud`、
`foxglove.FrameTransform`），消息编码为 JSON；自定义 64 位时间/会话/任务标识
使用字符串以避免浏览器精度损失。当前未做 Chunk 压缩、Summary、附件和自动清理。

### 4.4 配置入口

- 导航进程：`config/navigation.yaml` 中的可选 `recording` 段。`directory` 为空或
  缺少该段时完全关闭；目录不能与配置、地图、扫描、后端或调试快照同路径。
- 仿真：`pure_nav_sim_navigation --record DIR`，以及
  `--record-start-motion`、`--record-stationary-stop`、`--record-event-hold`。
- 录制状态可通过 `NavigationRecorder::status()` 读取；仿真正在末尾 JSON 输出
  `recording_files`、`recording_packets`、`recording_dropped`。

## 5. 验证记录与边界

2026-12-18 本机验证：

- `bash scripts/autoBuild.sh project`：通过；
- `bash scripts/autoBuild.sh project --tests`：通过；
- `ctest --test-dir build --output-on-failure`：83/83 通过，总耗时 187.99 秒；
- 独立运行 `src/navigation/nav_common/runtime` 配置与构建，`common_recording`
  通过；`python3 scripts/generateApiManual.py`、`python3 scripts/buildDocs.py`、
  `python3 scripts/docs/testDocs.py` 通过；
- 录包端到端：仿真命令生成可被 `mcap` Python reader 顺序读取的文件，包含
  `foxglove.PointCloud`、`foxglove.FrameTransform` 和全部自定义主题，DataEnd
  CRC 与 Python CRC32 一致；`common_recording` 覆盖静止不启动、平移/原地旋转
  启动、静止停止、事件触发、文件轮转和停止原因；
- `gazebosim_navigation_recording` 在 Gazebo Sim 中通过：静止 2 秒不产生文件，
  13 秒导航产生一个文件并因停车自动停止，主题和 Schema 完整；
- 未验证：Foxglove 桌面端的实际渲染、真实的 Livox 原始数据包录制、实机连续
  导航时 10 秒静止自动停止、长时间大文件磁盘占用与 Chunk 压缩。

## 6. 后续工作

1. 给导航闭环增加移动障碍车/动态目标场景，并用录包检查预测时间轴与避障行为。
2. 给 `AutoAimSimulation` 增加可选 `gimbal_ballistic` 解算器，形成发射许可闭环。
3. 评估 MCAP Chunk + zstd 压缩、Summary 索引、按磁盘配额自动清理，以及录包状态
   在 Web 调试台显示。
4. 若需要完整驱动级回放，再在 `driver` 或导航输入层把原始 Livox/串口数据包
   发布为独立的 MCAP 主题；当前录包不包含底层 UDP 包。
