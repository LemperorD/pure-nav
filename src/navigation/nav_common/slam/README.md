# 原生 SLAM 产品与工厂调用

对外仅暴露统一工厂入口 `nav_common/slam.hpp`，调用方使用 `ISlam` 接口。
具体产品、滤波和地图索引位于 `navigation/slam/` 对应算法目录。
配置集中在 `config/slam/{fasterlio,fastlio2,pointlio,superlio}.yaml`。
本目录提供输入同步、固定外参、配准输出、工厂和离线 CLI。测试在 `../test/slam`。

```cpp
#include "nav_common/slam.hpp"

auto factory = pure::slam::makeFactoryFor("superlio");
auto product = factory->createTypedProduct();
auto* slam = dynamic_cast<pure::core::ISlam*>(product.get());
slam->init();
auto state = slam->localize(input);
auto snapshot = slam->map(input);
```

## 编译与验证

使用项目现有自动编译脚本：

```bash
./scripts/autoBuild.sh project -j 2 --tests -D PURE_NAV_SLAM_ONLY=ON
ctest --test-dir build --output-on-failure
./bin/tools/pure_nav_slam_cli
./bin/tools/pure_nav_slam_cli --algorithm superlio
```

依赖系统 Eigen3、Boost 头文件、yaml-cpp、PCL common；不依赖 ROS、SDK、GUI。
`PURE_NAV_SLAM_ONLY` 用于离线构建导航算法与入口。实车导航进程直接链接 SLAM 工厂库，
Gazebo 导航演示使用仿真真值位姿。

CLI 不带扫描文件时只验证工厂创建及初始化；可带多个扫描文件真正执行算法：

```bash
./bin/tools/pure_nav_slam_cli --algorithm superlio scan_001.txt scan_002.txt
```

每个文件包含一帧，空行及以 `#` 开头的注释会被跳过，字段以空白分隔：

```text
scan 0 10000000 1 1
imu 0 0 0 9.81 0 0 0
imu 5000000 0 0 9.81 0 0 0
imu 10000000 0 0 9.81 0 0 0
point 1 0 0 20 5000000
```

`scan` 字段依次为开始时间 ns、结束时间 ns、扫描序号、会话号；
`imu` 为时间 ns、三轴加速度 m/s²、三轴角速度 rad/s；
`point` 为 xyz m、强度、相对扫描开始的时间 ns。
一帧仅一个点的示例只演示格式，正常匹配需要有足够几何结构的点云。

## 输入与生命周期约定

- 完整扫描使用 `Frame::kLidar`；每点 `offset_ns` 必须落在扫描区间。
- IMU 已经标定并变换到 `Frame::kBase`，加速度为包含重力的比力。
  IMU 时间严格递增，覆盖扫描以及上次积分边界，相邻间隔不超过 `imu.max_gap_s`。
- 所选算法 `config/slam/<算法名>.yaml` 中的 `frames.lidar_in_base` 为雷达在 base/IMU 坐标系的标定外参。
  `frames.initial_pose`、`imu.gravity_mps2` 由调用方配置；初始位姿和外参需按设备标定。
- 扫描按时间、序号递增；切换传感器会话前调用 `init()`。
  同一扫描可依次调用 `localize` 和 `map`，但不能用相同身份提交不同内容。
- 建图首帧建立地图，状态为 `kInitializing`；有有效点面匹配后为 `kTracking`。
  无足够匹配为 `kDegraded`，其有效期限不延长；数值异常为 `kLost`，需要重置。
- 定位模式先 `setPriorMap()` 安装 `Frame::kMap` 的地图，再 `setMode(kLocalization)`。
  定位模式拒绝 `map()`，不融合扫描；地图会复制保存。
- `init()`、模式切换及安装地图都会重置滤波历史，并重新装载已安装的先验。
  产品实例不能并发调用；不同实例有独立滤波器和地图。

## 与上游实现的关系与范围

| 产品 | 运行中的计算内核 | 更新节奏 |
| --- | --- | --- |
| Super-LIO | ESKF 与 OctVox 子体素和查表近邻搜索 | 扫描末迭代更新 |
| [Point-LIO](../../slam/Point-LIO/) | 上游 IKFoM、iVox 近邻搜索、24 维输入状态或带饱和屏蔽的 30 维输出状态 | 按逐点采集时间分组更新 |
| Faster-LIO | IKFoM 与线性 iVox | 扫描末迭代更新 |
| [FAST-LIO2](../../slam/Fast-LIO2/) | 23 维流形 IKFoM 与 ikd-Tree 增量 k-d 树 | 扫描末迭代更新 |

各产品按世界系点面残差校正状态。对外持久化地图按配置体素采样，内部索引随
定位产品维护。先验定位由标定好的初始位姿启动局部匹配。测试覆盖配准纠正、
逐点时间、降级、先验、会话、非法输入和 Point-LIO IMU 饱和轴处理。

Point-LIO 的 IKFoM 是上游 Point-LIO 的定制 fork（含 2h/3h 观测和输出模型 IMU
更新接口），仍通过编译宏与公共 IKFoM 隔离。
Faster-LIO 与 Fast-LIO2 共用 [IKFoM](../../slam/common/ikfom/)；共享实现使用
`ikfom` 与 `ikfom::manifold` 命名空间，旧副本已移除。

## 配置入口

在 `config/navigation.yaml` 的 algorithms.slam 中选择 superlio、pointlio、fasterlio 或 fastlio2。
各算法自动读取其 `config/slam/<算法名>.yaml`，文件包含公共几何/IMU/匹配参数以及 solver/noise，
不再使用外部 profiles 路径列表。模式和先验地图由进程传给 makeFactoryFor。
参数目录与通用读取器见 [参数体系](../../../../assets/docs/guides/CONFIGURATION.md)。

makeFactory(path) 仍支持单独调试内部参数文件；工厂读取后保存快照，
后续产品创建不再读取磁盘，修改 YAML 后重启进程。
