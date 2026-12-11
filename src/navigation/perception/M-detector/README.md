# M-detector

本目录移植 [hku-mars/M-detector](https://github.com/hku-mars/M-detector) 的三类
遮挡事件判定、球面深度历史与体素聚类。许可证见 `LICENSE`。

`MDetector::movingPoints()` 接收 `core::TerrainInput` 中的去畸变世界系扫描与
扫描末雷达位姿，输出同帧运动点子集。原生产品从
[MID360 参数](../../../../config/perception/m_detector.yaml) 加载雷达角域和深度图参数，
按输入时间维护历史。体素聚类使用稀疏存储，保留原来的体素分辨率和邻域规则。

在自主导航中选择 `algorithms.dynamic_obstacles: m_detector` 可把运动点交给
地面聚类跟踪器，形成带速度和有效期的障碍预测。[遮挡模型与参数](../../../../assets/docs/perception-algorithms/M_DETECTOR.md)
