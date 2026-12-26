# pure-nav

面向 RoboMaster 哨兵机器人的 **纯 C++17 导航与自瞄工程**，核心运行链路不依赖 ROS。

> **30 秒看懂这个项目：** 把哨兵想象成一个边跑边瞄的运动员——
> - **导航管脚下**：用激光雷达点云和 IMU 搞清楚“我在哪、周围哪里能走”，规划路线并控制底盘稳稳跑过去；
> - **自瞄管眼睛和云台**：用相机识别装甲板或能量机关，算清对方怎么动、提前量该打多少，再控制云台跟住目标；
> - **离线门户与仿真**：自带完整的离线中文文档门户和 Gazebo/MuJoCo 仿真，没车也能先把整套算法跑起来看明白。

**[打开离线文档门户](assets/docs/index.html)** · [项目总览](assets/docs/learning/INTRODUCTION.md) · [导航入门指南](assets/docs/navigation/NAVIGATION_TUTORIAL.md) · [构建与依赖](assets/docs/getting-started/BUILD.md) · [仓库目录](assets/docs/guides/REPOSITORY.md) · [API 手册](assets/docs/reference/API_MANUAL.md)

下载仓库后直接用浏览器打开 `assets/docs/index.html`（完全离线，按 `Ctrl+K` 全文搜索，所有数学公式已编译为原生 MathML）。在 GitHub 上也可直接阅读下方与 `assets/docs/` 中的 Markdown。

---

## 一、先选你的起点

| 你现在想做什么 | 从这里开始 | 怎么算第一次跑通 |
|---|---|---|
| **还没装车，先跑仿真看看效果** | [仿真快速上手](assets/docs/getting-started/SIMULATION_QUICK_START.md) | 在 Web 界面选一个近距离目标点，看到规划轨迹、底盘跟随与平稳停车 |
| **手上有 MID360，先跑实车建图** | [实车快速上手](assets/docs/getting-started/HARDWARE_QUICK_START.md) → [Point-LIO 实机测试](assets/docs/getting-started/POINTLIO_LIVE_TEST.md) | 核对雷达外参、时间同步，完成一次遥控建图并保存点云 |
| **想把导航和自瞄的原理搞透** | [导航入门指南](assets/docs/navigation/NAVIGATION_TUTORIAL.md) · [自瞄总览](assets/docs/autoaim/AUTOAIM_OVERVIEW.md) | 建立“感知 → 估计 → 规划 → 控制”的整体心智模型和数学直觉 |
| **排查一次运行或对比算法耗时** | [MCAP 录包与性能采样](assets/docs/guides/RECORDING_AND_PROFILING.md) · [SLAM 实车调试经验](assets/docs/guides/SLAM_DEBUGGING.md) | 对照录包里的轨迹、指令、事件和各阶段耗时定位根因 |

启动入口、脚本和参数文件的对应关系见 [脚本入口索引](scripts/README.md) 和 [参数目录索引](config/README.md)。

---

## 二、快速运行命令

### 1. 仿真演示（无需硬件）

先按[构建说明](assets/docs/getting-started/BUILD.md)安装公共依赖、第三方库和 Gazebo Harmonic 开发库，然后在仓库根目录执行：

```bash
bash scripts/autoBuild.sh project --tests \
  -D PURE_NAV_WITH_GAZEBO_SIM=ON \
  -D PURE_NAV_WITH_IGNITION_GAZEBO=OFF \
  -D PURE_NAV_WITH_GAZEBO_CLASSIC=OFF
bin/pure_nav_sim_navigation --check-config
bash scripts/runSimulation.sh --world rmul_2026
```

检查输出应包含 `backend=gazebosim` 和 `available=1`。启动后打开[导航工作台](http://127.0.0.1:8080)或[自瞄工作台](http://127.0.0.1:8081)，按 `Ctrl+C` 结束。只看导航可加 `--no-autoaim`，三维场景窗口默认开启，可用 `--no-gui` 关闭。车型、后端和蓝车巡逻区见 [arena.yaml](config/simulation/arena.yaml)。

> **注意验证边界：** 默认仿真演示使用物理真值位姿和真值地形，自瞄使用 Gazebo 渲染相机观察三台随机巡逻的蓝车。它适合验证规划、控制、坐标链和调试工作台，不能替代实车 LIO 漂移、雷达时间同步和真实相机标定。更换场地/机器人见[仿真资源](assets/docs/guides/SIMULATION_ASSETS.md)，MuJoCo 运动学后端见[仿真模块](src/simulation/README.md)。

### 2. 实车运行（MID360 + Point-LIO 遥控建图起步）

先在 [config/navigation.yaml](config/navigation.yaml) 核对雷达安装位置（底盘 `chassis` 或云台 `gimbal`）与外参，再确认[进程组配置](config/pure_nav.yaml)，完成构建后先跑静态配置检查：

```bash
bin/pure_nav --check-config
bin/pure_nav_navigation_process --config config/navigation.yaml --check-config
```

确认设备连通、共享内存和输出路径后，直接运行 `bin/pure_nav`。默认配置会启动驱动、导航和 Web UI，以 MID360 + Point-LIO 进行遥控建图（默认关闭自瞄、Web 下发目标和录包）。若要跑实车自主导航，还需准备先验地图与设备后端，详见[导航接入说明](assets/docs/navigation/NAVIGATION_INTEGRATION.md)。

---

## 三、文档地图：按问题找入口

| 你关心的问题 | 先读通俗原理与流程 | 再看源码与接口 |
|---|---|---|
| **导航全链路**：定位、地图、规划、底盘控制 | [导航入门指南](assets/docs/navigation/NAVIGATION_TUTORIAL.md) · [导航框架与数学链](assets/docs/navigation/NAVIGATION_OVERVIEW.md) · [代码调用流程](assets/docs/navigation/NAVIGATION_FLOW.md) | [导航目录](src/navigation/README.md) · [导航 API](assets/docs/reference/NAVIGATION_API.md) |
| **自瞄全链路**：检测、PnP、预测、云台控制 | [自瞄总览](assets/docs/autoaim/AUTOAIM_OVERVIEW.md) · [视觉几何](assets/docs/autoaim/VISION_GEOMETRY.md) · [目标估计](assets/docs/autoaim/TARGET_ESTIMATION.md) · [云台控制](assets/docs/autoaim/AIM_CONTROL.md) | [自瞄模块](src/auto_aim/README.md) · [自瞄 API](assets/docs/reference/AUTO_AIM_API.md) |
| **数学与算法专题**：公式推导、参数表、论文来源 | [数学建模基础](assets/docs/learning/MODELING.md) · [算法与论文目录](assets/docs/learning/ALGORITHMS.md) · [建模验证](assets/docs/learning/VALIDATION.md) | [模块输入输出总表](assets/docs/architecture/MODULE_CONTRACTS.md) |
| **工程配置、调试与排障** | [参数目录](assets/docs/guides/CONFIGURATION.md) · [调参指南](assets/docs/guides/TUNING.md) · [SLAM 实车调试经验](assets/docs/guides/SLAM_DEBUGGING.md) | [驱动](src/driver/README.md) · [运行时](src/navigation/nav_common/runtime/README.md) · [UI](src/ui/README.md) |

---

## 四、近期主线能力与验证

- **导航与局部规划**：默认采用 `grid_esdf_ego`（二维全局 JPS + ESDF 平滑，局部三维占据 + 无 ESDF 反弹优化）；同时提供 [MINCO / MINCO 联合优化](assets/docs/planning-algorithms/MINCO.md)、[MPPI](assets/docs/planning-algorithms/MPPI.md) 和 [NeuPAN](assets/docs/navigation/NEUPAN.md) 等局部后端。[动态障碍跟踪](assets/docs/research/HWSENTRYNAV_DYNAMIC_OBSTACLES_20261217.md)按轨迹各点的预计到达时刻做时空碰撞复核。
- **自瞄与弹道**：支持颜色原型与神经网络关键点检测、PnP/IPPE、恒速 / 11 维整车 / 前哨站 / 大小符预测，以及几何 / PID / MPC / [弹道拦截](assets/docs/autoaim-algorithms/GIMBAL_BALLISTIC.md)云台后端。[雷达辅助实验](assets/docs/research/AUTOAIM_LIDAR_ASSIST_20261217.md)记录视觉短时丢失时的雷达速度保持效果。
- **调试与观测**：仿真支持 `--profile` 输出分阶段耗时、`--record DIR` 自动录 MCAP；实车通过 `recording.directory` 开启。调试 SLAM、雷达频率或时间同步前，请先读[SLAM 实车调试经验](assets/docs/guides/SLAM_DEBUGGING.md)。更多实测见[线程预算](assets/docs/research/THREAD_BUDGET_20261217.md)与[2026-12-18 合入与测试记录](assets/docs/research/INTEGRATION_20261218.md)。
- **仿真修复**：[2026-12-24 停走与自瞄修复](assets/docs/research/STOP_GO_AND_AUTOAIM_FIX_20261224.md)记录 Gazebo 静态扫描误入动态跟踪器导致的周期性停车，以及默认自瞄渲染相机/虚拟相机修复。
- **仿真实验**：修复后重跑的 8 种规划器 × 2 种控制器矩阵、EGO/PID/MINCO/MPPI 调参、中程验证和渲染相机自瞄结果见[20261224 组合与调参实验](assets/docs/research/SIMULATION_STUDY_20261224.md)，含视频与 CSV/JSON 数据。

启用 `--tests` 构建后，运行 `ctest --test-dir build --output-on-failure` 执行回归测试。正式应用、手动工具和诊断测试分别位于 `bin/`、`bin/tools/` 和 `bin/test/`。文档门户的重新生成与校验见[仓库目录导航](assets/docs/guides/REPOSITORY.md)。
