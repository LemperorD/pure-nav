# Faster-LIO

本模块使用 [gaoxiang12/faster-lio](https://github.com/gaoxiang12/faster-lio) 的
误差状态模型、迭代 IKFoM 和线性 iVox 搜索。IMU 推进状态并提供去畸变轨迹，
配准扫描在末端进行点面更新。增量索引和可持久化的采样地图分别维护。

[原生配置](../../../../config/slam/fasterlio.yaml) ·
[滤波与增量体素](../../../../assets/docs/slam-algorithms/FASTER_LIO.md) · [许可证](LICENSE)
