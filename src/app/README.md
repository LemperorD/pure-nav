# 应用入口

日常运行 `bin/pure_nav`，默认读取 `config/pure_nav.yaml`。
本目录顶层只保留进程入口；共享辅助代码与导航运行状态按职责归属。
进程、脚本与参数文件的对应关系见
[config/README.md](../../config/README.md) 和
[scripts/README.md](../../scripts/README.md)。

```text
app/
  pure_nav.cpp       总进程：读取配置、启动、监测和停止进程组
  navigation.cpp     导航进程：装配算法，直接安排各工作线程
  driver.cpp         驱动进程：选择设备、初始化、运行与退出
  auto_aim.cpp       自瞄进程入口：顺序执行检测、跟踪与云台解算
  ui.cpp             界面入口：Web 与可选 Pangolin 面板
  sim_navigation.cpp Gazebo 导航、自瞄联合仿真入口
  sim.cpp            同步物理步进工具
  sim_robot.cpp      底盘与云台诊断工具
  app_common/        通用进程辅助、驱动配置、线程辅助及其测试

navigation/nav_common/
  runtime/          导航配置、算法状态、设备后端适配及其测试
  slam/slam_cli.cpp 单算法离线调试入口
```

应用与导航公共目录不设置 `include/`、`src/` 和包名转发层。
声明与实现放在同一职责目录；算法模块自身的内部组织不受这次整理影响。
原 `driver_main.cpp` 已合并到 `driver.cpp`，不再保留未编译的旧驱动入口。

| 入口 | 可执行文件 | 配置 |
|---|---|---|
| `pure_nav.cpp` | `pure_nav` | `config/pure_nav.yaml` |
| `navigation.cpp` | `pure_nav_navigation_process` | `config/navigation.yaml` |
| `ui.cpp` | `pure_nav_ui_process` | `ui.yaml`，同时启动两种视图，见 [UI 说明](../ui/README.md) |
| `driver.cpp` | `pure_nav_driver_process` | `config/driver.yaml` |
| `auto_aim.cpp` | `pure_nav_auto_aim_process` | `config/autoaim.yaml`，后端动态库提供图像与云台，见 `../auto_aim/README.md` |
| `sim_navigation.cpp` | `pure_nav_sim_navigation` | `config/simulation.yaml`，由 `scripts/runSimulation.sh` 启动 |
| `../ui/config_check.cpp` | `pure_nav_config_check` | Web 参数校验时按需调用 |

以上进程入口和仿真入口在未传 `--config` 时都加载自己的默认 YAML；`--config`
只用于覆盖，`--help` 会打印实际默认路径。默认文件、模块默认加载规则和线程
参数归属见 [config/README.md](../../config/README.md#默认参数加载)。
当前默认进程组启用 driver、navigation、auto_aim、ui 四个进程；`auto_aim`
需要 `config/autoaim.yaml` 配置实车设备后端后才能运行。

交互仿真由 `scripts/runSimulation.sh` 启动 `pure_nav_sim_navigation` 和一个 Python Web 服务。
Gazebo 物理、导航与可选自瞄在同一个 C++ 进程中运行，Web 的导航和自瞄端口由同一个 Python 进程监听。
`--gui` 另外启动 Gazebo GUI。`--no-autoaim` 只监听导航端口。
同步物理步进、底盘与云台诊断、SLAM 离线调试和 IMU 标定工具位于 `bin/tools/`。

总入口使用普通函数管理子进程，没有额外的进程管理类。
导航线程编排直接写在 `navigation.cpp` 的 `runAutonomous()` 中，
全局规划、局部规划和控制各自的循环在同一处可见。
队列、线程回收和周期等待的通用实现见 [app_common](app_common/README.md)。

导航保留一个 `NavigationRuntime` 类集中持有算法和快照锁；设备后端是回调结构，
无需继承基类。抽象取舍、模式、动态库接入和测试说明见
[导航运行状态](../navigation/nav_common/runtime/README.md)。
驱动协议见 [driver README](../driver/README.md)，参数体系见
[配置说明](../../assets/docs/guides/CONFIGURATION.md)。

```bash
cmake -S . -B build/app-cleanup -DPURE_NAV_APP_ONLY=ON
cmake --build build/app-cleanup -j4
ctest --test-dir build/app-cleanup --output-on-failure
```

`PURE_NAV_DRIVER_ONLY=ON` 可单独构建驱动，`PURE_NAV_SLAM_ONLY=ON` 构建定位与导航入口。
尚未提供完整实车导航后端；仿真和自瞄的可用程度以对应模块实现为准。
