# pure-nav

C++17 哨兵导航项目，提供驱动工厂、原生 SLAM、JPS/B 样条规划和全向 PID 控制接口。
`pure_nav` 是进程管理总入口，按 YAML 启动、监测并停止子进程。

日常修改 `config/` 下的进程配置后运行：

```bash
bin/pure_nav
```

进程 YAML 选择算法/模块；各算法从自己的源码目录读取调参文件。
目录与读取规则见 [参数体系](assets/docs/CONFIGURATION.md)，
模式、进程生命周期及实时后端接入见 [应用运行时](src/navigation/nav_common/runtime/README.md)。

独立构建与测试：

```bash
# 驱动与进程入口；真实 Livox 取流需要 Livox-SDK2
cmake -S . -B build/driver -DPURE_NAV_DRIVER_ONLY=ON
cmake --build build/driver -j2
ctest --test-dir build/driver --output-on-failure

# SLAM、规划/控制、导航入口及回放测试
cmake -S . -B build -DPURE_NAV_SLAM_ONLY=ON
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

基础依赖为 CMake ≥ 3.22、C++17、Eigen3、yaml-cpp；原生 SLAM 另需 PCL 与 Boost。
完整历史仿真构建仍有缺失目录，不属于上述独立构建的验证范围。
实车传感器同步、地形适配、决策和底盘输出仍需接入实时后端；自瞄/UI 进程尚未实现。

模块说明：[驱动](src/driver/README.md)、[SLAM](src/navigation/nav_common/slam/README.md)、
[规划](src/navigation/nav_common/planner/README.md)、[控制](src/navigation/nav_common/controller/README.md)、
[common YAML](src/common/config/README.md)。

Navigation 的算法区与接入层布局见 [导航目录说明](src/navigation/README.md)。
地图公共工具放在 nav_common；跨模块坐标变换放在整体 common/geometry。
