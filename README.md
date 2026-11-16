# pure-nav

C++17 导航项目。已从 guganav 迁入 JPS、B-spline、PID、simple_decision 和地形分析核心，提供不依赖 ROS 的二维导航闭环。

```bash
./scripts/acceptance.sh
```

验收报告：`build/standalone/acceptance/index.html`。手动运行：

```bash
cmake --preset standalone
cmake --build --preset standalone
ctest --preset standalone
./bin/pure_nav_simulation_cli --scenario navigation
./bin/pure_nav_simulation_cli --help
```

依赖 CMake ≥ 3.22、C++17、Eigen3、yaml-cpp；测试需 GTest。

**目前不是完整的 guganav 等价迁移**：Point-LIO/small_gicp、Gazebo 原物理仿真、MPC/MPPI、实车接线仍未完成。定位目前使用新建二维 ICP，仿真使用新建二维底盘。详见 [迁移范围、接口、验收及剩余工作](assets/docs/MIGRATION.md)。

原硬件/共享内存工程和第三方子模块仍保留：

```bash
git submodule update --init --recursive
./scripts/autoBuild.sh
```

SLAM 产品接入：Super-LIO、Point-LIO、Faster-LIO 已提供 `ISlam` 实现及现有工厂调用入口。
编译、输入格式及与上游的差异见 [SLAM 接入说明](src/navigation/slam/README.md)。

修改 `config/slam.yaml` 的 `algorithm` 切换算法，修改 `config/slam/*.yaml` 调参；
`./bin/pure_nav_slam_cli` 默认读取该配置，配置更改后重启生效，无需重新编译。

应用入口与 20261116 计划的构建、模式配置、进程管理和接入边界见
[应用运行时说明](src/app/runtime/README.md)。
