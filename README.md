# pure-nav

**[打开 HTML 文档门户](assets/docs/index.html)** · [导航入门指南](assets/docs/navigation/NAVIGATION_TUTORIAL.md) · [快速上手](assets/docs/getting-started/QUICK_START.md) · [导航流程](assets/docs/navigation/NAVIGATION_FLOW.md) · [调参指南](assets/docs/guides/TUNING.md) · [API 查询](assets/docs/reference/API_MANUAL.html) · [目录导航](assets/docs/guides/REPOSITORY.md)

下载仓库后可直接用浏览器打开 `assets/docs/index.html`，支持离线全文搜索和深浅主题。
本地 HTTP 预览：`python3 -m http.server 8088`，访问 `http://localhost:8088/assets/docs/`。

C++17 哨兵导航项目，提供驱动工厂、原生 SLAM、多种全局/局部规划与 PID/MPC 控制接口。
`pure_nav` 是进程管理总入口，按 YAML 启动、监测并停止子进程。

首次使用请先按 [快速上手](assets/docs/getting-started/QUICK_START.md) **选择雷达安装在底盘或云台**，
确认坐标链和外参，再构建、检查并启动。

日常修改 `config/` 下的进程配置后运行：

```bash
bin/pure_nav
```

默认实机调试配置为 MID360 驱动 + Point-LIO 遥控建图（仅 SLAM），同时启动
局域网 Web 可视化，可选启用 Pangolin。完整接线、参数和验证步骤见
[Point-LIO 实机测试](assets/docs/getting-started/POINTLIO_LIVE_TEST.md)。

进程 YAML 选择算法/模块；各算法读取自身默认参数，SLAM 配置集中在 `config/slam/`。
目录与读取规则见 [参数体系](assets/docs/guides/CONFIGURATION.md)，
模式、进程生命周期及实时后端接入见 [应用运行时](src/navigation/nav_common/runtime/README.md)。

使用项目自定义脚本构建与测试：

```bash
scripts/autoBuild.sh all --tests
ctest --test-dir build --output-on-failure
```

应用程序输出到 `bin/`，手动工具输出到 `bin/tools/`，名称含 `test` 的测试和诊断程序
输出到 `bin/test/`。自定义 `PURE_NAV_BIN_DIR` 时沿用这两个子目录。

`thirdparty` 安装第三方库，`project` 构建本项目并在缺少 acados 时先安装 MPC 依赖。默认完整构建包含已有驱动、
三种 SLAM、地形、规划、控制和应用入口；共享内存使用 POSIX 环，不构建 iceoryx。
独立模式可用 `scripts/autoBuild.sh project -D PURE_NAV_DRIVER_ONLY=ON` 等命令选择。
每次脚本运行会清除上次缓存的独立模式，再应用本次显式 `-D` 参数。
完整依赖、产物和验证边界见 [构建说明](assets/docs/getting-started/BUILD.md)。

基础依赖为 CMake ≥ 3.22、C++17、Eigen3、yaml-cpp；原生 SLAM 另需 PCL 与 Boost。
旧版定位、决策和仿真源码已删除；当前工程通过独立模块接入 SLAM、决策信箱和仿真。
MID360 内置 IMU 与点云的共享内存同步已接入遥控 SLAM；自主运行的地形适配、
决策和底盘输出仍需接入实时后端；自瞄已提供颜色检测、TensorRT/CUDA、
ONNX Runtime、OpenVINO 检测、整车/前哨站/大小能量机关预测、四路并行
调度、弹道拦截与发射许可建议，以及云台解算的工厂、进程闭环和设备后端接口，见 [自瞄说明](src/auto_aim/README.md)。
UI 进程默认运行局域网 Web，可选同时运行 Pangolin 本地可视化，见 [UI 说明](src/ui/README.md)。

模块说明：[驱动](src/driver/README.md)、[SLAM](src/navigation/nav_common/slam/README.md)、
[规划](src/navigation/nav_common/planner/README.md)、[控制](src/navigation/nav_common/controller/README.md)、
[common YAML](src/common/config/README.md)。

Navigation 的算法区与接入层布局见 [导航目录说明](src/navigation/README.md)，
一次自主运行的实际调用顺序见[导航流程](assets/docs/navigation/NAVIGATION_FLOW.md)。
地图公共工具放在 nav_common；跨模块坐标变换放在整体 common/geometry。

已接入：[MPC 控制](src/navigation/nav_common/controller/README.md)、
[Web 选点与三维地图](src/ui/README.md)、[Gazebo 自主仿真](src/simulation/README.md)。
仿真快速启动：`bash scripts/runSimulation.sh`（需启用 `PURE_NAV_WITH_GAZEBO_SIM=ON` 构建）。
导航工作台默认在 `127.0.0.1:8080`，自瞄工作台在 `127.0.0.1:8081`。
`--no-autoaim` 只启动导航工作台，`--gui` 加开 Gazebo GUI。详见[仿真上手](assets/docs/getting-started/SIMULATION_QUICK_START.md)。
全仓库 API 手册：[Markdown](assets/docs/reference/API_MANUAL.md) / [离线 HTML](assets/docs/reference/API_MANUAL.html)，
覆盖公共接口、驱动通信、导航、自瞄、仿真、可视化、Web、公共工具及进程管理。
专题参考：[导航 API](assets/docs/reference/NAVIGATION_API.md)、[自瞄 API](assets/docs/reference/AUTO_AIM_API.md)。
更新文档：`python3 scripts/generateApiManual.py`，然后 `python3 scripts/buildDocs.py`；两者追加 `--check` 可校验产物。

## 仿真资源

默认仿真使用原 guganav 的 RMUL 2026 世界和 simulation_robot。可直接切换资源：

```bash
bash scripts/runSimulation.sh --world rmuc_2025 --robot pb2025_sentry_robot --team blue --gui
```

原世界、机器人和传感器资源集中存放于 [`assets/simulation`](assets/docs/guides/SIMULATION_ASSETS.md)，
四种整车、九个世界及原启动逻辑见 [仿真说明](src/simulation/README.md)。
原导航的点云先验和二维地图加载流程不接入本项目规划栈；二维 PGM 现在可作为 Web 调试参考层显示。
GUI 模式包含 GPU MID360、IMU、相机与雷达显示面板；底盘/云台由独立原生 C++ 控制，
材质兼容分析和 Fortress/Harmonic 实际渲染对照见 [仿真说明](src/simulation/README.md)。


20261130 自瞄计划的开源对照、12 段视频回放和模型/预测效果边界见
[实施与评测报告](assets/docs/research/AUTOAIM_20261130.md)。

20261203 计划已接入导航地形/ESDF/坐标轴显示、双车真实相机调试及障碍重叠脱困；
[实施与验证报告](assets/docs/research/IMPLEMENTATION_20261203.md)。

20261217 计划完成仿真目录整理、HWSentryNav 动态障碍时间轴接入、问题驱动的导航入门指南和自瞄弹道/发射许可建议，分支、验证与边界见
[实施与验证报告](assets/docs/research/IMPLEMENTATION_20261217.md)。

20261218 将 `feat/thread-budget` 合入主线，审计全部本地/远端分支的合入情况，
并新增按车速和事件自动启停、静止后自动停止的 MCAP 调试录包（Foxglove 可打开）。
功能清单、仿真测试方案与录包用法见
[分支合入与自动录包报告](assets/docs/research/INTEGRATION_20261218.md)。
