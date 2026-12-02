# Pure Nav 全仓库 API 手册

这份手册面向使用、扩展和集成本仓库的开发者，以**当前工作区源码**为准。
提供 [离线 HTML](API_MANUAL.html) 和 Markdown，HTML 支持章节目录、全文搜索、
上/下一个匹配及浏览器打印。适用平台为本工程实际使用的 Linux / C++17；Web 服务为 Python，
浏览器客户端为原生 JavaScript。文档整理不改变业务接口或程序行为。

## 1. 范围、阅读顺序与模块索引

导航章节纳入原 [导航 API 参考](NAVIGATION_API.md) 的调用约定、工厂、SLAM、
地形、规划、控制、运行时、地图与验证索引；原导航文档中的仿真和 Web 内容在本手册
独立章节扩展。自瞄章节与重新整理的 [自瞄 API 参考](AUTO_AIM_API.md) 共用同一来源。
专题文档和精确声明附录均可由脚本重新生成。

| 模块 / 本手册章节 | 主要命名空间、入口 | CMake 目标 |
|---|---|---|
| 2 公共数据与工厂 | `pure::core`，`data/*.hpp`、`factory/*.hpp` | `pure_nav_core` |
| 3 硬件驱动与 IPC | `pure::driver`，Livox/Hik/Serial | `pure_nav_livox_driver`、`pure_nav_hik_driver`、`pure_nav_serial_driver` |
| 4 导航 | `pure::slam/planner/controller/perception/navigation/app`，`nav_common` | `pure_nav_slam`、`pure_nav_perception`、`pure_nav_planner`、`pure_nav_controller`、`pure_nav_runtime`、`pure_nav_navigation_tools` |
| 5 自瞄 | `pure::autoaim` 工厂、`pure::core::IDetector/ITracker/IAimSolver` | `pure_nav_auto_aim` |
| 6 仿真 | `pure::simulation`，`simulation.hpp`、`gazebo_sim.hpp` | `pure_nav_simulation` |
| 7 可视化和快照 | `pure::ui`，`debug_snapshot.hpp`、`visual/viewer.hpp` | `pure_nav_ui_snapshot`、可选 `pure_nav_ui_visual` |
| 8 Web HTTP / Python / 浏览器 | `src/ui/web/server.py`、`parameters.py`、`scene.js` | 由 `pure_nav_ui_process` 装配 |
| 9 公共库和标定 | `pure::common`、`bspline_optimizer`、`imu_calibration` | 见该章节 |
| 10 进程与线程 | `pure::app`，`app_common/*.hpp` | `pure_nav_app_common` 及各进程目标 |
| 11 CLI、配置和可选依赖 | `bin/`、`config/`、`scripts/` | 默认完整构建与可选 SDK |
| 12 验证和维护 | 文档再生成、链接校验、模块测试索引 | 文档生成无需重编译 C++ |
| 13 / 14 精确声明与 Python 符号 | 去重后的头文件原文；Python 调用签名 | 与当前工作区同步 |

业务接入优先依赖 core 接口和各模块工厂。产品 `detail` 类、算法内核及仿真 System
属于模块扩展接口；可用并不代表跨版本 ABI 稳定。第三方源码树、原 ROS 工程、测试
内部辅助类和生成的资源不作为本仓库稳定 API；其来源或使用入口在相应模块注明。

推荐顺序：先读第 2 章，再选择驱动/导航/自瞄/仿真链路；调用 Web 的工具直接查
第 8 章。需要完整字段类型、默认值或重载时在声明附录搜索头文件或方法名。
