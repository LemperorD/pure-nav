# 应用入口

`pure_nav.cpp` 构建为 `pure_nav`，默认读取 `config/pure_nav.yaml`，
按配置启动和管理各子进程。日常只需运行 `bin/pure_nav`。
各进程的 `config` 路径相对总 YAML，启动时自动转换为绝对路径。

| 文件 | 可执行文件 | 配置与职责 |
|---|---|---|
| `pure_nav.cpp` | `pure_nav` | `config/pure_nav.yaml`；启动、监测与停止进程组 |
| `navigation.cpp` | `pure_nav_navigation_process` | `config/navigation.yaml`；建图/导航模式、地图、实时后端 |
| `driver_main.cpp` | `pure_nav_driver_process` | `config/driver.yaml`；装配 Livox/串口驱动并管理生命周期 |
| `slam.cpp` | `pure_nav_slam_cli` | 通过算法名选择nav_common 内部后端配置；单算法扫描调试 |
| `sim.cpp` | `pure_nav_simulation_cli` | 仿真库可用时构建的仿真入口 |

`driver.cpp` 保留旧命令行驱动入口实现，当前 CMake 不编译此文件；
实际驱动进程使用 `driver_main.cpp`，默认从外层 YAML 选择模块，各驱动自行读取内部设备参数。
驱动消息协议与共享内存使用见 [driver README](../driver/README.md)。

链接 `pure_nav_driver` 可获得驱动依赖，`PURE_NAV_DRIVER_ONLY=ON` 可独立构建和测试。
`PURE_NAV_APP_ONLY=ON` 构建应用框架；`PURE_NAV_SLAM_ONLY=ON` 构建 SLAM 与导航进程。
完整构建方法、模式约束、后端接入与验证边界见 [运行时说明](../navigation/nav_common/runtime/README.md)。
导航实时数据与自主算法仍需后端适配，自瞄和 UI 进程尚未实现。

进程配置只选择算法/模块，内部调参路径见 [参数体系](../../assets/docs/CONFIGURATION.md)。
