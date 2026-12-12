# Point-LIO

本模块沿用 [hku-mars/Point-LIO](https://github.com/hku-mars/Point-LIO) 的状态布局和
iVox 近邻搜索。[状态定义](../Point-LIO-new/state.hpp)和
[IKFoM 模板](../Point-LIO-new/ikfom.hpp)由 C++17 和 Eigen 实现。
原来的 MTK 宏和两个旧滤波器源文件留作对照，不参与默认构建。

滤波器按扫描点的采集时刻分组更新。24 维输入模型将
IMU 读数用于传播。30 维输出模型估计角速度和比力，在真实惯性采样时刻更新，
按轴拒绝达到饱和门限的读数。

[原生参数](../../../../config/slam/pointlio.yaml)中的 `solver.imu_model` 选择
`input` 或 `output`。角速度和比力的饱和门限分别采用 rad/s 和 m/s²。
固定雷达外参与先验地图入口由公共 SLAM 产品处理。

[逐点建模](../../../../assets/docs/slam-algorithms/POINT_LIO.md) · [许可证](LICENSE)
