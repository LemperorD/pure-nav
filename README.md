# pure-nav

面向 RoboMaster 哨兵的 C++17 导航与自瞄工程。导航从点云和 IMU 估计位姿，结合地形与障碍生成轨迹和底盘指令。自瞄从图像估计目标运动，生成云台参考。核心运行链路不依赖 ROS。

**[离线文档门户](assets/docs/index.html)** · [项目总览](assets/docs/learning/INTRODUCTION.md) · [构建依赖](assets/docs/getting-started/BUILD.md) · [仓库目录](assets/docs/guides/REPOSITORY.md) · [API 手册](assets/docs/reference/API_MANUAL.md)

下载后用浏览器打开 `assets/docs/index.html`，按 Ctrl+K 全文搜索。在 GitHub 上可直接阅读下方 Markdown。

## 选择运行路线

| 目标 | 从这里开始 | 首次验收 |
|---|---|---|
| 没有硬件，先跑导航 | [仿真快速上手](assets/docs/getting-started/SIMULATION_QUICK_START.md) | 在 Web 选近距离目标，观察轨迹、跟随与停车 |
| 接入 MID360 和内置 IMU | [实车快速上手](assets/docs/getting-started/HARDWARE_QUICK_START.md) → [Point-LIO 测试](assets/docs/getting-started/POINTLIO_LIVE_TEST.md) | 核对安装外参、时间同步和遥控建图 |
| 分析一次运行 | [MCAP 录包与性能采样](assets/docs/guides/RECORDING_AND_PROFILING.md) | 对照事件、轨迹、指令与分阶段耗时 |

启动入口、脚本和参数文件的对应关系见
[脚本入口索引](scripts/README.md) 和 [参数目录索引](config/README.md)。

### 仿真

从仓库根目录执行。先按[构建说明](assets/docs/getting-started/BUILD.md)安装公共依赖、第三方库和 Gazebo Harmonic 开发库。

```bash
bash scripts/autoBuild.sh project --tests \
  -D PURE_NAV_WITH_GAZEBO_SIM=ON \
  -D PURE_NAV_WITH_IGNITION_GAZEBO=OFF \
  -D PURE_NAV_WITH_GAZEBO_CLASSIC=OFF
bin/pure_nav_sim_navigation --check-config
bash scripts/runSimulation.sh --world rmul_2026
```

检查输出应包含 `backend=gazebosim` 和 `available=1`。打开[导航工作台](http://127.0.0.1:8080)或[自瞄工作台](http://127.0.0.1:8081)，按 Ctrl+C 结束。仅运行导航可追加 `--no-autoaim`，开启场景渲染可追加 `--gui`。

默认演示使用真值位姿和地形，自瞄使用理想虚拟相机。实车 LIO 和相机标定需独立验证。更换世界与机器人见[仿真资源](assets/docs/guides/SIMULATION_ASSETS.md)，MuJoCo 运动学验证及其他后端见[仿真模块](src/simulation/README.md)。

### 实车

先在 [navigation.yaml](config/navigation.yaml) 核对雷达安装位置（底盘 `chassis` 或云台 `gimbal`）、外参和输入，再检查[进程组](config/pure_nav.yaml)。完成构建与设备准备后执行静态检查。

```bash
bin/pure_nav --check-config
bin/pure_nav_navigation_process --config config/navigation.yaml --check-config
```

确认设备、共享内存和地图输出路径后，运行 `bin/pure_nav`。默认启动驱动、导航和 Web UI，使用 MID360 + Point-LIO 遥控建图，关闭自瞄、Web 目标和录包。自主运行还需先验地图与设备后端，详见[导航接入](assets/docs/navigation/NAVIGATION_INTEGRATION.md)。

## 按任务查文档

| 任务 | 使用与原理 | 实现与接口 |
|---|---|---|
| 理解定位、感知、规划与控制 | [导航入门](assets/docs/navigation/NAVIGATION_TUTORIAL.md) · [调用流程](assets/docs/navigation/NAVIGATION_FLOW.md) · [调参](assets/docs/guides/TUNING.md) | [导航目录](src/navigation/README.md) · [导航 API](assets/docs/reference/NAVIGATION_API.md) |
| 理解目标检测、预测与云台控制 | [自瞄总览](assets/docs/autoaim/AUTOAIM_OVERVIEW.md) · [云台接入](assets/docs/guides/GIMBAL_CONTROL.md) | [自瞄模块](src/auto_aim/README.md) · [自瞄 API](assets/docs/reference/AUTO_AIM_API.md) |
| 修改设备、进程或界面 | [参数体系](assets/docs/guides/CONFIGURATION.md) · [数据链路](assets/docs/architecture/SENSOR_DATA_PIPELINE.md) | [驱动](src/driver/README.md) · [运行时](src/navigation/nav_common/runtime/README.md) · [UI](src/ui/README.md) |

## 主线更新与验证

- **导航** · [MINCO 规划](assets/docs/planning-algorithms/MINCO.md)支持两级规划中的局部优化。[动态障碍跟踪](assets/docs/research/HWSENTRYNAV_DYNAMIC_OBSTACLES_20261217.md)按轨迹到达时刻检查预测占用。
- **自瞄** · [雷达辅助实验](assets/docs/research/AUTOAIM_LIDAR_ASSIST_20261217.md)记录视觉丢失期间的目标保持效果。[弹道模型](assets/docs/autoaim-algorithms/GIMBAL_BALLISTIC.md)提供拦截解和发射许可建议。
- **调试** · 仿真可用 `--profile` 分析阶段耗时，用 `--record DIR` 自动录包。实车通过 `recording.directory` 启用。参见[线程预算](assets/docs/research/THREAD_BUDGET_20261217.md)及[2026-12-18 合入清单与测试记录](assets/docs/research/INTEGRATION_20261218.md)。
- **仿真修复** · [2026-12-24 停走与自瞄修复](assets/docs/research/STOP_GO_AND_AUTOAIM_FIX_20261224.md)记录 Gazebo 静态扫描误入动态跟踪器导致的周期性停车，以及默认自瞄渲染相机/虚拟相机修复。
- **实验** · 修复后重跑的 8 种规划器 × 2 种控制器矩阵、EGO/PID/MINCO/MPPI 调参、中程验证和渲染相机自瞄结果见[20261224 组合与调参实验](assets/docs/research/SIMULATION_STUDY_20261224.md)，含视频与 CSV/JSON 数据。

启用 `--tests` 构建后，执行 `ctest --test-dir build --output-on-failure`。应用、手动工具和诊断测试分别位于 `bin/`、`bin/tools/` 和 `bin/test/`。文档生成和校验见[维护说明](assets/docs/guides/REPOSITORY.md)。
