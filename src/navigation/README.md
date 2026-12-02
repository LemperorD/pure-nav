# Navigation 目录

算法实现区保留各算法仓库的源码、原配置、资源、原构建文件和算法单元测试；
本工程的接口转接、工厂、参数读取及构建装配统一放在 `nav_common`。

```text
navigation/
  slam/                 Super-LIO、Point-LIO、faster-lio 原算法目录
  planner/              JPS 算法实现
  controller/           全向 PID 算法实现
  perception/           terrain、M-detector、ROG-Map 算法目录
  decision/             simple_decision 算法实现
  nav_common/
    *_common.hpp        SLAM、规划和控制的公共工厂声明
    include/pure_nav/   稳定公共 include 路径、地形点云兼容类型
    slam/               SLAM 共享管线、工厂及各后端桥接
    planner/            规划产品及参数解析
    controller/         控制产品及参数解析
    perception/         地形与 ROG-Map 占据建图接入
    decision/           决策模块构建接入
    maps/               导航地图读写实现
    map_io.hpp          地图公共工具接口
    terrain_guard.hpp   规划和控制共用的地形校验
    test/               接入合同和集成测试
    legacy/             未参与构建的旧追踪适配代码
```

新增算法时，算法文件放到对应类别；工厂、core 接口实现、参数读取、构建规则和
相关配置放到 `nav_common/<类别>/`，避免往原算法仓库中加入本工程的 native/common 层。
算法自己的原始构建文件留在原位；本工程 CMake 不依赖修改这些文件进行接入。
原算法测试仍放在算法目录，集成构建从 `nav_common/test` 注册它们。

进程通过算法名称选择产品，不提供调参文件路径。当前接入配置位于
`nav_common/{slam,planner,controller}/backends/<算法名>/config.yaml`。
Point-LIO 实际参数集中在根目录 `config/slam/pointlio.yaml`；原算法仓库内的 ROS/上游配置保留，调试本工程产品时编辑 backends 中的配置。

地图工具属于导航，链接 `pure_nav_navigation_tools`，包含 `map_io.hpp`，
使用 `pure::navigation::readPointMap/writePointMap` 读写 XYZ/XYZI 静态点云地图。

坐标系变换属于整体 common，位于 `src/common/geometry`，链接 `pure_nav_geometry`。
它可供导航、自瞄等模块共用，不依赖导航的 Frame 枚举或消息类型。

`pure_nav_navigation` 是原生产品的聚合链接目标。旧二维导航入口源码已移除，
没有恢复原先的 Navigation/Pursuit 主链；实际进程入口仍在 `src/app`。
遥控 SLAM 已提供 MID360 点云/内置 IMU 同步输入；地形/决策适配和底盘输出仍需接入。

详细接口见 [nav_common](nav_common/README.md)，配置位置见
[参数体系](../../assets/docs/guides/CONFIGURATION.md)。

ROG-Map 的原生适配、输入要求和占据快照接口见
[感知说明](nav_common/perception/README.md)；模块论文与 PDF 见
[论文索引](../../assets/docs/research/papers/README.md)。
