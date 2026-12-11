# 感知与 ROG-Map

算法原件位于 `navigation/perception/ROG-Map`，版本见其中 `UPSTREAM_COMMIT`，
来源为 [hku-mars/ROG-Map](https://github.com/hku-mars/ROG-Map)。
上游文件和许可证保留；本工程在 CMake 配置阶段生成无 ROS 编译副本，
不运行 catkin、ROS 回调、动态参数或上游可视化节点。

## 数据链路

默认 `config/navigation.yaml` 的 `occupancy_mapping: true` 启用 ROG-Map：

- 遥控建图：SLAM `localize/map` → `registeredScan()` → `RogMap::update()`。
  原生三种 SLAM 导出去畸变后的当前扫描和扫描末雷达位姿，复用估计器的外参
  和运动补偿结果，不拿累计点云地图当作每帧激光观测。
- 自主模式：设备后端 `register_scan` → 同帧地形分析和 ROG-Map →
  `TerrainMap::volume`。地表语义仍由地形模块提供。
- `NavigationRuntime::occupancySnapshot()` 返回独立只读 `GridMap3D` 快照。
  轴与 Map/Odom 平行，origin 为最小角点，索引为 `(z*height+y)*width+x`，
  分别表达 unknown/free/occupied。只有 Tracking 状态融合观测；新会话、
  坐标系变化和失定位会清除旧证据。

参数集中在 `config/perception/rog_map.yaml`：默认 0.2 m 分辨率、20×20×6 m
滑动局部窗口，实际格数按上游规则调整为奇数。全局高度边界需按场地调整。
概率射线更新和增量膨胀复用上游内核；导出的 volume 是原始概率分类，
没有把膨胀层或三维空闲区域直接当成二维可通行地面。
ROG 三维 ESDF 默认关闭。启用后，`distanceSlice(z)` 导出固定高度的距离调试切片。
地面规划的二维距离场从 `surface` 派生。规划器按地表支撑、坡度、净高和车体足迹
生成通行栅格，拟合全局样条时调用二维距离变换。局部 EGO 和 MINCO 直接检查地表、
三维占据和动态预测。[二维 Grid ESDF](../../perception/grid_esdf/)

## 原生适配差异

`prepare_rog_map.py` 在构建目录生成改写副本：用 YAML 参数树替换 ROS 参数源，
移除 ROS 消息可视化接口及进程级初始化静态锁，允许多个实例与会话重建；
去掉首帧盲目清空雷达附近未知区域的逻辑。跨窗口大幅移动先滑图再融合，
避免上游在该分支丢弃当前观测。射线、概率、索引和膨胀计算保留上游实现。
依赖 Eigen3、PCL common、yaml-cpp 和配置期 Python3，随默认项目构建，
不需要下载构建期依赖或单独启用可选目标。

占据快照通过进程内接口读取，自主模式附加到地形结果；Web 调试支持点云、
占据、地形和 ESDF 切片显示。XYZ 地图保存仍是 SLAM 点云，不保存这些完整快照。未提供 `registeredScan()` 的外部
SLAM 产品在遥控模式不产生占据快照；自主后端须保证已配准扫描的身份、
时间、坐标系和真实雷达位姿一致。

验证：`bash scripts/autoBuild.sh project`，随后
`bash scripts/autoBuild.sh project --tests` 和 `ctest --test-dir build --output-on-failure`。
`rog_map` 测试覆盖射线空闲证据、重复命中、未观测区域、滑图、跳变、实例隔离、
会话清图、失定位、输入身份及非法点；不代表已经验证实车实时性与地图精度。

论文索引见 [assets/docs/paper](../../../../assets/docs/research/papers/README.md)。

## 本次验证记录

2026-11-21：默认完整构建及 `project --tests` 均通过。全量 CTest 共 37 项通过；
UI Web 测试需要本地回环 socket，在允许本地网络的环境运行通过。
`rog_map_runtime` 对 Super-LIO、Point-LIO、Faster-LIO 分别验证当前帧配准扫描
可生成占据格，定位降级后撤销占据快照。尚未验证真实 MID360 数据、实车精度、
CPU/内存峰值及图形显示。
