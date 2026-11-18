# 坐标系变换管理

链接 `pure_nav_geometry`，包含 `geometry/frame_transforms.hpp`。
`pure::common::FrameTransforms` 仅依赖 Eigen3 和 Threads，不依赖导航或自瞄的数据结构。

```cpp
pure::common::FrameTransforms frames;
Eigen::Isometry3d base_from_lidar = Eigen::Isometry3d::Identity();
base_from_lidar.translation() = Eigen::Vector3d(0.1, 0, 0.2);
frames.setTransform("base", "lidar", base_from_lidar);
auto point_in_base = frames.transformPoint("base", "lidar", point_in_lidar);
```

`setTransform(parent, child, parent_from_child)` 存储从 child 到 parent 的变换，
每个 child 只有一个 parent，重复设置会更新或重新挂接；禁止环、空帧名和非刚体矩阵。
`lookup(target, source)` 自动组合或求逆；同名帧返回单位变换，不连通时抛 out_of_range。
`canTransform` 查询连通性。点变换包含平移，向量仅旋转，位姿采用完整三维刚体变换。
位置单位必须由调用方统一，旋转矩阵必须正交且行列式为正。

读取与更新通过共享/独占锁同步。这是当前变换快照管理，不包含时间历史、
插值、设备时钟同步或点云去畸变；这些操作由相应数据适配层处理。
批量点云可先调用 lookup 获取一次变换，然后自行应用到整批数据。

可独立构建：

```sh
cmake -S src/common/geometry -B build/geometry
cmake --build build/geometry
ctest --test-dir build/geometry --output-on-failure
```
