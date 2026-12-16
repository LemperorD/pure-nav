# 导航模块

导航通过 `core::ISlam`、`ITerrain`、`IOccupancyMap`、`IMotionSegmentation`、`IPlan` 和 `IControl` 交换带时间和参考系的数据。应用进程从同帧 LiDAR 与 IMU 得到里程计和配准扫描，再更新环境、接收目标、规划并生成底盘速度。实时运行时的调用顺序和与仿真入口的差异见[导航流程](../../assets/docs/navigation/NAVIGATION_FLOW.md)。

| 目录 | 内容 |
| --- | --- |
| `slam/` | Faster-LIO、Point-LIO、Super-LIO 的原生滤波、空间索引与具体产品。 |
| `perception/` | 地形、二维栅格 ESDF、ROG-Map 射线占据和三维 ESDF、M-detector 动态分割。 |
| `planner/` | A*、JPS、局部栅格引导、EGO、MINCO、两阶段 MINCO 优化、[MPPI](../../assets/docs/planning-algorithms/MPPI.md) 与 [NeuPAN](../../assets/docs/navigation/NEUPAN.md)。 |
| `controller/` | `pid_controller` 前视点与航向控制，以及基于 acados 的 `mpc_controller`。 |
| `nav_common/` | 工厂、地图读写、任务信箱、运行时装配、公共地形校验和所有导航测试。 |

算法配置通过名称选择。SLAM 参数位于 `config/slam/`，感知参数位于
`config/perception/`，规划和控制产品参数位于 `nav_common/{planner,controller}/backends/`。
配置文件路径与运行目录无关。默认构建使用 `bash scripts/autoBuild.sh project`。

[导航流程](../../assets/docs/navigation/NAVIGATION_FLOW.md) ·
[导航总览](../../assets/docs/navigation/NAVIGATION_OVERVIEW.md) ·
[导航接入层](nav_common/README.md) ·
[论文索引](../../assets/docs/research/papers/README.md)
