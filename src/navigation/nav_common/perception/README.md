# 感知接入

感知读取同一个定位时刻的配准扫描、雷达位姿和底盘状态。遥控建图由 SLAM
的 `registeredScan()` 提供当前扫描，自主模式由设备后端的 `register_scan` 提供。
运行时在定位会话改变或中断时重置局部证据。

| 实现 | 输出 |
| --- | --- |
| 地形分析 | 支撑、法向、净空、代价等单层地表属性 |
| [ROG-Map](../../perception/ROG-Map/README.md) | 融合雷达射线的三维占据 `GridMap3D`，可查询水平 ESDF 切片 |
| [M-detector](../../perception/M-detector/README.md) | 同帧运动点，可选地在地面跟踪器之前运行 |
| 地面聚类跟踪 | 自主模式下的常速度航迹：聚类、匈牙利关联、卡尔曼滤波与稳定身份，设备回调可替换 |
| 动态时间轴 | `nav_common/dynamic_forecast.hpp` 把跟踪目标展开为当前帧与未来帧，供规划按到达时刻查询 |
| 二维 Grid ESDF | 基于规划通行栅格的二维距离数组 |

自主模式在启动时通过地图读写接口读取先验 XYZ/XYZI，并把它交给 SLAM 作为配准几何。
现场感知使用实时扫描刷新地表和体素。占据分类与地形通行状态分别提供给规划器。

[地图数据表示](../../../../assets/docs/navigation/MAP_REPRESENTATIONS.md) ·
[感知输入和输出](../../../../assets/docs/navigation/PERCEPTION.md)
