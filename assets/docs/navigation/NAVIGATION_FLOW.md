# 导航流程与执行入口

![感知、决策、规划和控制的数据流](../media/navigation-pipeline.svg)

本页按一次导航从输入到速度命令的实际调用顺序，串起代码入口、数据交接和有效期限。
数学定义见[导航框架](NAVIGATION_OVERVIEW.md)，模块与配置的对应关系见
[导航接入说明](NAVIGATION_INTEGRATION.md)，线程调度细节见
[导航线程与数据流](../architecture/NAVIGATION_THREAD_TOPOLOGY.md)。

## 1. 入口层次

| 入口 | 职责 | 当前边界 |
| --- | --- | --- |
| [`bin/pure_nav`](../../../src/app/pure_nav.cpp) + [`config/pure_nav.yaml`](../../../config/pure_nav.yaml) | 进程组管理：启动、监测和停止驱动、导航、UI、自瞄等子进程 | 不调度算法，不承担导航数据流 |
| [`bin/pure_nav_navigation_process`](../../../src/app/navigation.cpp) + [`config/navigation.yaml`](../../../config/navigation.yaml) | 导航进程：输入、SLAM、地形、规划、控制 | 需要实时设备后端才能自主运行；内置 Livox 输入只用于遥控建图 |
| [`bin/pure_nav_sim_navigation`](../../../src/app/sim_navigation.cpp) | Gazebo Sim / MuJoCo 导航仿真入口 | 复用规划和控制工厂，但绕开真实运行时；使用真值定位与地形 |
| [`bin/pure_nav_sim_robot`](../../../src/app/sim_robot.cpp) | 独立仿真机器人步进或检查入口 | 不读取导航快照，不执行规划 |
| [`bin/pure_nav_ui_process`](../../../src/app/ui.cpp) | Web/Pangolin 可视化、参数页和 Web 目标入口 | 只读写快照文件和目标信箱，不直接控制规划线程 |

导航进程支持 `mapping` / `navigation` 与 `remote` / `autonomous` 两组选择，
合法组合、地图必填项和实时后端要求见
[导航接入说明](NAVIGATION_INTEGRATION.md)。`remote` 不创建规划控制线程；
`autonomous` 才按 `algorithms.planner` 和 `algorithms.controller` 创建算法产品。

## 2. 自主运行时流程

自主模式入口在 [`src/app/navigation.cpp`](../../../src/app/navigation.cpp) 的
`runAutonomous()`。`NavigationRuntime` 保存定位、地形、目标、全局路线、局部轨迹和设备状态，
不创建线程；入口负责创建并回收线程。自主模式核心流程有 1 个协调线程和 7 个工作线程：
定位、预处理、地形汇合各 1 个，决策、全局规划、局部规划、控制各 1 个。
配置了 `debug_snapshot` 时（默认导航配置非空）另有一个 20 Hz 调试快照线程。

| 顺序 | 环节 | 代码位置 | 输入到输出 |
| --- | --- | --- | --- |
| 1 | 取帧 | `backend.next(input)` | 同步扫描与 IMU → `LocalizationInput`；回调须在有界时间内返回 |
| 2 | 定位 | [`NavigationRuntime::localize`](../../../src/navigation/nav_common/runtime/navigation_runtime.cpp) | 扫描与 IMU → `NavigationState`、新配准扫描；mapping 模式另更新累计地图 |
| 3 | 预处理 | `NavigationRuntime::preprocess` | 可选的传感器系预处理；必须保留扫描身份、时间和参考系 |
| 4 | 感知 | `NavigationRuntime::perceive` | 同帧配准扫描 → `TerrainMap`、三维占据、调试切片和动态障碍预测 |
| 5 | 决策 | `NavigationRuntime::decide` | 状态 → `NavigationGoal`；可选 Web 目标覆盖并由任务信箱校验 |
| 6 | 全局规划 | `NavigationRuntime::planGlobal` | 状态、目标、地形 → 带任务身份和有效期的全局路线 |
| 7 | 局部规划 | `NavigationRuntime::planLocal` | 最新状态、地形和目标 + 全局路线 → 局部时间轨迹 |
| 8 | 控制 | `NavigationRuntime::control` | 最新状态、地形、目标、轨迹和车体能力 → 底盘系 `ChassisCommand` |
| 9 | 输出 | `backend.publish` | 底盘速度命令与截止时间；设备侧仍需看门狗 |

mapping 和离线回放按顺序调用 `NavigationRuntime::process()`，其中依次执行
`localize`、`perceive`、`decide`、`planGlobal`、`planLocal`；自主模式则按上表拆成
独立工作线程。定位和预处理并行处理同一原始帧，地形线程等待这两路 future 后再配准，
不会拿最近一帧位姿代替该帧扫描的位姿。

### 目标与任务编号

目标可以来自后端 `decide` 回调，也可以来自打开 `web_goals` 后的
[`GoalMailbox`](../../../src/navigation/nav_common/decision/goal_command.hpp)。
Web 入口写入 `<debug_snapshot>.goal.json`，导航决策线程校验任务编号、主机时钟、
会话、参考系、动作和期限后接管。任务几何、类型或参考系变化时必须更换 `task_id`，
否则控制器无法区分新旧任务。

任务变化会清空旧全局路线和局部轨迹；`Hold` 不伪造路径并停止运动；定位丢失、
会话切换或地形失效时运行时清理相关状态。过期的全局、局部结果不能覆盖已更新的状态、
目标或地形快照。

### 数据一致性约束

- 定位结果必须携带当前帧的扫描身份；配准扫描的 `frame`、`session`、`sequence` 必须与
  状态一致。
- 地形快照同时保存生成时刻、参考系、会话和序号；执行前还要检查格子观测年龄。
- 全局路线和局部轨迹都带任务编号、参考系、地形版本和有效期。局部规划结果提交时
  会检查计算期间是否切换了定位、任务或地形代际；慢任务的结果会被丢弃。
- 控制读取快照时不持规划锁，但会复核定位有效、目标有效、地形有效、轨迹有效、
  任务编号、地形会话与序号；任一项不满足就输出无效零速。
- 当前 `tracking_from_base`、`register_scan`、`decide`、`next` 和 `publish` 由设备后端
  提供。它们不是通用的整车 TF 树实现；地图到里程计的固定初始化关系也不代表持续重定位。

## 3. 规划器选择与回退

进程只填写 `algorithms.planner` 名称，工厂从
[`nav_common/planner/backends/<algorithm>/config.yaml`](../../../src/navigation/nav_common/planner/backends)
读取该算法的参数。全局规划与局部规划各有一个独立 `IPlan` 实例，禁止依赖同一个
有状态算法对象并发运行。各后端的选择和参数见[规划产品](../../../src/navigation/nav_common/planner/README.md)。

当前二维产品的共同结构是：全局层在最新 `TerrainMap.surface` 上搜索，`grid_esdf_*`
后端在此基础上做二维 ESDF 全局优化，其他后端按自身配置平滑或保留搜索点。
`grid_esdf_*` 局部层沿全局路线截取近端子目标，在局部窗口内重新搜索和复核；
基础 A* / JPS 产品按最终目标重搜。无论使用哪种后端，规划器只生成参考，控制端仍按
最新定位和地形复核，地图与证据的时效约束不可省略。

| 后端 | 全局/局部结构 | 局部失败时 |
| --- | --- | --- |
| `grid_esdf_ego`（默认） | JPS 全局 + 二维 ESDF 样条；局部 EGO 反弹 | 局部返回不安全，由上层决定停车或恢复 |
| `grid_esdf_minco` | 复用全局路线和局部 JPS 引导；固定引导点五次 MINCO | 几何回退到 EGO 样条，再退回引导线检查 |
| `grid_esdf_minco_opt` | 同一引导上两阶段 ESDF/时间/动力学联合优化 | 先退回固定引导点 MINCO，再退回 EGO，仍失败则不安全 |
| `grid_esdf_mppi` | 局部 JPS 引导 + 固定段数采样加权 | 无可行解返回不安全，不切换到其他算法 |
| `grid_esdf_neupan` | 局部引导 + 独立 CPU 求解进程 | 求解或复核失败返回不安全，不切换到其他算法 |
| `astar` / `jps` 及其 B 样条变体 | 逐格或跳点搜索；可选局部样条平滑 | 平滑结果复核失败时退回已检查的搜索结果 |

`grid_esdf_minco_opt` 的局部引导、ESDF 距离场、按时间点复核的动态障碍和地形足迹由
[`grid_local.cpp`](../../../src/navigation/planner/grid_local/src/grid_local.cpp) 组织；
两阶段 L-BFGS、ESDF/速度/加速度/时间软代价和固定引导点回退见
[`minco_opt.cpp`](../../../src/navigation/planner/minco/src/minco_opt.cpp)。
该后端只优化平移轨迹，航向仍由控制器根据普通路径法线或小陀螺模式生成；
ESDF、速度和加速度是软代价，最终仍以局部规划器的速度、碰撞和动态障碍复核为准。

默认配置为 `grid_esdf_ego`。需要测试局部轨迹优化时可在
[`config/navigation.yaml`](../../../config/navigation.yaml) 或仿真命令中选择：
`grid_esdf_minco`、`grid_esdf_minco_opt`、`grid_esdf_mppi` 或 `grid_esdf_neupan`。
先验点云目前只用于 SLAM 定位，不会自动变成规划使用的先验地图；规划仍然使用实时地形。

## 4. 控制与底盘输出

`IControl` 的周期独立于局部规划。PID 和 MPC 都接收 `ControlInput` 并输出车体系
`vx/vy/ω` 与命令有效期。控制器按当前 `ChassisMotion` 决定普通路径法线或小陀螺航向，
平移参考由轨迹的 `translation` 字段区分逐点速度跟踪和分段定时速度；控制器按该模式
解释参考，不能混用两种时间语义。
命令帧、有效期、定位状态、任务和地形不满足要求时，控制返回无效零速。
细节和示意见[控制与底盘模式](MOTION_CONTROL.md)。

## 5. 仿真验证路径

`pure_nav_sim_navigation` 不经过 `NavigationRuntime` 和真实设备后端。它在一个进程内：

1. 从 Gazebo Sim / MuJoCo 读取真值位姿、扫描和静态场景真值地形；
2. 用 `NavigationFrames` 维持与真实运行时相同的 map/odom/base 坐标合同；
3. 用 `DynamicTracker` 和 ROG-Map 生成带身份的跟踪结果与调试占据，再由
   `dynamic_forecast` 展开为当前帧和未来帧的时间轴；
4. 直接用同一套规划、控制工厂产品调用 `globalPlan`、`localPlan` 和
   `control`，全局约每 0.2 s、局部约每 0.1 s 重新请求；
5. 用 `StuckRecovery` 在车体叠加障碍时执行低速退出，写出调试快照并统计轨迹时长。

它验证的是规划/控制接口、坐标链、碰撞复核和仿真闭环，不验证真实 LIO 漂移、
真实地形语义、后端线程时效或实车底盘动力学。仿真快速启动和已有对比结果见
[仿真上手](../getting-started/SIMULATION_QUICK_START.md)，具体实现见
[仿真说明](../../../src/simulation/README.md)。本轮新增的
`gazebosim_navigation_minco_opt` 用例也走这条路径。

## 6. 代码入口与修改位置

| 想修改什么 | 先看哪里 |
| --- | --- |
| 进程组启动/退出 | [`src/app/pure_nav.cpp`](../../../src/app/pure_nav.cpp)、[`config/pure_nav.yaml`](../../../config/pure_nav.yaml) |
| 导航模式与参数校验 | [`src/navigation/nav_common/runtime/navigation_config.cpp`](../../../src/navigation/nav_common/runtime/navigation_config.cpp)、[参数体系](../guides/CONFIGURATION.md) |
| 运行时线程与快照 | [`src/app/navigation.cpp`](../../../src/app/navigation.cpp)、[`navigation_runtime.cpp`](../../../src/navigation/nav_common/runtime/navigation_runtime.cpp) |
| 设备后端接口 | [`navigation_backend.hpp`](../../../src/navigation/nav_common/runtime/navigation_backend.hpp)、[导航 API](../reference/NAVIGATION_API.md) |
| 算法选择与参数 | [`nav_common/planner/factory.cpp`](../../../src/navigation/nav_common/planner/factory.cpp)、对应 `backends/*/config.yaml` |
| 局部引导与碰撞复核 | [`grid_local.cpp`](../../../src/navigation/planner/grid_local/src/grid_local.cpp) |
| MINCO 固定引导点/两阶段优化 | [`minco.cpp`](../../../src/navigation/planner/minco/src/minco.cpp)、[`minco_opt.cpp`](../../../src/navigation/planner/minco/src/minco_opt.cpp) |
| MPPI/NeuPAN | [`mppi.cpp`](../../../src/navigation/planner/mppi/src/mppi.cpp)、[`neupan/solver.cpp`](../../../src/navigation/planner/neupan/src/solver.cpp) |
| 控制器与底盘模式 | [`nav_common/controller/factory.cpp`](../../../src/navigation/nav_common/controller/factory.cpp)、[控制文档](MOTION_CONTROL.md) |
| 仿真入口 | [`src/app/sim_navigation.cpp`](../../../src/app/sim_navigation.cpp)、[仿真说明](../../../src/simulation/README.md) |

新增规划器的最小改动路径是：实现 `core::IPlan` 产品并通过工厂注册，新增算法参数文件，
接入配置校验，在 Web 参数页提供选择和展示（如需要），添加单元测试与仿真用例，最后在
[规划产品](../../../src/navigation/nav_common/planner/README.md)和本目录文档中补充边界说明。
新增控制器沿用相同流程，但需要同时检查 `IControl` 的有效期、坐标系和运动模式合同。

## 7. 快速检查

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
python3 scripts/generateApiManual.py --check
python3 scripts/buildDocs.py --check
```

仿真最小检查：

```bash
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --planner grid_esdf_minco_opt --controller mpc \
  --goal -3.8 3.5 --duration 12 --fast --require-arrival
```

`--fast` 表示用固定时间推进物理仿真，不等待真实时钟；它不能替代实车验证。
