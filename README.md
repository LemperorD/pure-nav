# pure-nav

面向 RoboMaster 哨兵机器人的 **纯 C++17 导航与自瞄工程**（核心链路零 ROS 依赖），内置 Gazebo/MuJoCo 仿真、本地 Qt5/OpenGL RViz 调试窗口、Web 3D RViz 工作台与离线中文算法文档门户。

- **离线文档门户（推荐，含全部算法公式 ↔ 代码对照与全文检索）**：[assets/docs/index.html](assets/docs/index.html)
- **开发与提交规范**：[AGENTS.md](AGENTS.md)
- **SLAM 实车调试经验（必读）**：[assets/docs/guides/SLAM_DEBUGGING.md](assets/docs/guides/SLAM_DEBUGGING.md)
- **全仓库模块启用审计**：[assets/docs/architecture/MODULE_AUDIT.md](assets/docs/architecture/MODULE_AUDIT.md)

---

## 一、快速启动

### 1. 构建完整工程（含本地 RViz 与单元测试）

```bash
bash scripts/autoBuild.sh project --tests
```

正式程序输出至 `bin/`（包含 `bin/pure_nav`、`bin/pure_nav_sim_navigation`、`bin/pure_nav_rviz`），工具位于 `bin/tools/`，测试位于 `bin/test/`。完整依赖说明见 [构建指南](assets/docs/getting-started/BUILD.md)。

### 2. 一键仿真（Web 3D RViz + 可选本地 Qt5 RViz）

```bash
# 默认启动 Gazebo 赛场 + 导航 + 自瞄 + Web 调试台（8080 导航 / 8081 自瞄）
bash scripts/runSimulation.sh --world rmul_2026

# 同时弹出本地 Qt5/OpenGL RViz 调试窗口（支持真三维选点、图层树与模块运行结果）
bash scripts/runSimulation.sh --world rmul_2026 --rviz
```

- 所有进程终端仅输出各模块的**关键操作执行结果**（`[INFO] [模块] ...`）；
- **全量 `DEBUG` 诊断日志**自动保存至 `run/logs/<进程名>-<时间戳>-<pid>.log`（并维护 `run/logs/<进程名>-latest.log` 快捷链接）。

### 3. 实车运行

先核对 [config/navigation.yaml](config/navigation.yaml)（雷达安装位置与外参）和 [config/pure_nav.yaml](config/pure_nav.yaml)，完成静态检查后启动：

```bash
bin/pure_nav --check-config
bin/pure_nav
```

驱动进程默认启用 Livox、底盘串口和海康相机；导航进程读取 Livox 驱动进程发布的
共享内存，不再单独打开设备。自瞄进程默认启用，但必须在
[config/autoaim.yaml](config/autoaim.yaml) 填写实车设备后端；未接自瞄时先把
[config/pure_nav.yaml](config/pure_nav.yaml) 的 `auto_aim.enabled` 改为
`false`。所有进程入口无参数时读取各自的默认 YAML，`--config` 只用于覆盖，
`--help` 会显示实际默认路径。

---

## 二、核心目录与文档入口

| 目的 | 直接入口 |
|---|---|
| **快速上手（仿真 / 实车 / 录包）** | [仿真快速上手](assets/docs/getting-started/SIMULATION_QUICK_START.md) · [实车快速上手](assets/docs/getting-started/HARDWARE_QUICK_START.md) · [录包与采样](assets/docs/guides/RECORDING_AND_PROFILING.md) |
| **算法原理（公式 ↔ C++ 代码逐项对照）** | [全仓库算法目录](assets/docs/learning/ALGORITHMS.md) · [导航总览](assets/docs/navigation/NAVIGATION_OVERVIEW.md) · [自瞄总览](assets/docs/autoaim/AUTOAIM_OVERVIEW.md) |
| **工程架构、配置与模块审计** | [模块审计](assets/docs/architecture/MODULE_AUDIT.md) · [参数说明](assets/docs/guides/CONFIGURATION.md) · [API 手册](assets/docs/reference/API_MANUAL.md) |
| **代码布局** | `src/app/`（统一精简 `main()` 入口） · `src/navigation/`（SLAM/感知/规划/控制） · `src/auto_aim/` · `src/ui/`（Web 3D RViz + Qt5/Pangolin 本地 RViz） · `config/` |

回归测试：`ctest --test-dir build --output-on-failure`；重新生成文档门户：`python3 scripts/buildDocs.py`。
