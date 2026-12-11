# ROG-Map

本目录保留 [hku-mars/ROG-Map](https://github.com/hku-mars/ROG-Map) 的概率占据、
滑动窗口、膨胀与增量 ESDF 内核。上游版本见 `UPSTREAM_COMMIT`，原许可证见
`LICENSE`。构建直接编译 `rog_map/src` 下的源码。

`RogMap` 实现 `core::IOccupancyMap`。输入为已去畸变并配准的当前扫描及其雷达位姿。
概率占据快照以三维栅格表达，网格原点是最小角点，下标为
`(z * height + y) * width + x`。启用 ESDF 时可查询当前更新窗口的水平切片。

原生版本通过 YAML 读取参数，按实例保存状态。未观测区域保持未知，雷达跃出窗口时
先滑动窗口再融合该帧。配置在 [rog_map.yaml](../../../../config/perception/rog_map.yaml)。

[算法模型](../../../../assets/docs/perception-algorithms/ROG_MAP.md)
