# 公共 IKFoM

FAST-LIO2 和 Faster-LIO 通过 CMake 目标 `pure_nav_ikfom` 使用这里的头文件。
该目标只导出本模块的 `include` 目录和 Eigen、Boost、OpenMP 依赖。
新算法使用 `target_link_libraries(算法目标 PRIVATE pure_nav_ikfom)`，
在自己的目录定义状态、过程模型与观测回调。

- [流形组合](include/ikfom/manifold_toolkit/build_manifold.hpp) 生成复合状态与误差索引。
- [迭代滤波](include/ikfom/esekfom/esekfom.hpp) 提供预测和观测更新。
- [FAST-LIO2 状态](../../Fast-LIO2/include/use-ikfom.hpp) 与
  [Faster-LIO 状态](../../faster-lio/include/faster_lio_state.hpp) 分别由算法维护。
- Point-LIO 的输出模型需要专用 IMU 更新接口，仍使用隔离的上游实现。

运行 `ctest --test-dir build -R 'fastlio_|slam_products|pointlio_product'`
检查流形、稠密和稀疏滤波、点云流程以及多个算法在同一进程中的调用。
