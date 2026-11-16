# 原生 SLAM 产品与工厂调用

对外仅暴露统一工厂入口 `pure_nav/slam.hpp`，调用方使用 `ISlam` 接口。
具体产品、具体工厂和滤波器实现均保存在对应算法的 `native/` 目录，
每个算法单独编译，依赖头文件和 IKFoM 命名空间互相隔离。
`common/` 只保留同步、地图处理、内部产品基类及抽象滤波接口。

目录结构：

```text
include/pure_nav/slam.hpp      对外统一工厂入口，返回核心抽象接口
common/                       私有运行管线、配置读取及工厂路由
Super-LIO/native/             Super-LIO 产品、工厂、参数解析、滤波器及构建规则
Point-LIO/native/             Point-LIO 产品、工厂、参数解析、滤波器及构建规则
faster-lio/native/            Faster-LIO 产品、工厂、参数解析、滤波器及构建规则
test/                         产品合同及配置行为测试
```

```cpp
#include "pure_nav/slam.hpp"

auto factory = pure::slam::makeFactory(); // 默认读取 config/slam.yaml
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
./bin/pure_nav_slam_cli
./bin/pure_nav_slam_cli --config config/slam.yaml
```

依赖系统 Eigen3、Boost 头文件、yaml-cpp、PCL common/kdtree；不依赖 ROS、SDK、GUI。
`PURE_NAV_SLAM_ONLY` 只构建 core、SLAM、工厂主函数和相关测试。
仓库旧的完整导航/仿真构建仍引用已迁移或缺失的目录、头文件和二维定位实现，
不属于这个选项的验证范围；原 `pure_nav` 仿真主程序保持原用途。
自动脚本的 `-D VAR=VALUE` 和 `-DVAR=VALUE` 已修正为保留 CMake 所需的 `-D` 前缀。

CLI 不带扫描文件时只验证工厂创建及初始化；可带多个扫描文件真正执行算法：

```bash
./bin/pure_nav_slam_cli --config config/slam.yaml scan_001.txt scan_002.txt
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
- `config/slam.yaml` 中的 `frames.lidar_in_base` 为雷达在 base/IMU 坐标系的标定外参。
  `frames.initial_pose`、`imu.gravity_mps2` 由调用方配置；这里不执行上游 ROS 节点的自动启动标定流程。
- 扫描按时间、序号递增；切换传感器会话前调用 `init()`。
  同一扫描可依次调用 `localize` 和 `map`，但不能用相同身份提交不同内容。
- 建图首帧建立地图，状态为 `kInitializing`；有有效点面匹配后为 `kTracking`。
  无足够匹配为 `kDegraded`，其有效期限不延长；数值异常为 `kLost`，需要重置。
- 定位模式先 `setPriorMap()` 安装 `Frame::kMap` 的地图，再 `setMode(kLocalization)`。
  定位模式拒绝 `map()`，不融合扫描；地图会复制保存。
- `init()`、模式切换及安装地图都会重置滤波历史，并重新装载已安装的先验。
  产品实例不能并发调用；不同实例有独立滤波器和地图。

## 与上游实现的关系与范围

这是适配 `ISlam` 的无 ROS 产品实现，复用上游滤波数学内核，并统一了数据同步、
外参、运动补偿、点面观测和地图接口：

| 产品 | 复用计算内核 | 更新节奏 |
| --- | --- | --- |
| SuperLio | Super-LIO `ESKF.cpp` 与 basic Manifold | 扫描末尾迭代观测 |
| PointLio | Point-LIO 的 24 维 input-state、原传播/Jacobian 方程及 IKFoM | 每个不同逐点时间分组传播及观测 |
| FasterLio | Faster-LIO `use-ikfom.hpp` 与迭代误差状态 IKFoM | 扫描末尾迭代观测 |

原生产品使用统一的体素去重地图、PCL KD-tree 邻域及点面残差；**没有照搬上游全部节点行为**。
Super-LIO 的 OctVox 概率/混合残差、上游专用 iVox 加速策略、Point-LIO 30 维 output-state
与饱和 IMU 模型、在线外参估计、ROS 发布订阅和自动重定位搜索不在本次原生接入内。
定位由 `frames.initial_pose` 给定初始猜测；不能把先验局部匹配当作全局重定位。
地图到达 `map.max_points` 后只更新已有体素，不继续扩大覆盖范围。
原有 ROS 源码仍保留，可继续单独构建其 ROS 包。

Point-LIO 的状态定义拆到 `state_types.h` 供原节点与产品共享，其观测回调支持捕获实例。
两份 IKFoM 在原生链接时使用独立命名空间，避免同名、不同实现的模板符号冲突。
Super-LIO 的重力归一化大小改为滤波器实例成员，防止不同配置的实例相互影响。

测试覆盖工厂类型、真实点面位姿纠正、逐点时间、状态降级、模式、先验地图、重置、
实例隔离、重复扫描及非法输入。尚未使用实车日志验证精度或上游性能等价性。

## 配置入口

只修改 `config/slam.yaml` 的 `algorithm` 即可切换 `superlio`、`pointlio`、`fasterlio`，
并自动加载 `profiles` 中对应的调参文件。公共参数包含模式、先验地图路径、
初始位姿、外参、重力、IMU 间隔、地图容量、平面匹配阈值及状态有效期。

算法参数在 `config/slam/superlio.yaml`、`pointlio.yaml`、`fasterlio.yaml`，
包括测量方差、初始协方差和四类过程噪声方差；Super/Faster 的迭代次数与收敛阈值也在这里。
Point-LIO 每个逐点时间分组更新一次，不接受不生效的 `iterations` 参数。
未知字段、重复字段、缺失字段、非法数值、算法与参数文件不匹配都会报错。
工厂创建时读取并保存参数快照；修改文件后重新启动或重新创建工厂生效，无需编译。

路径相对于主配置文件所在目录解析。定位模式设置 `mode: localization`，并填写
`prior_map`；地图使用 XYZ 或 XYZI 文本，每行三个坐标（m）和可选强度，支持空行及 `#` 注释行。
坐标必须位于地图坐标系；定位仍需提供合理初始位姿。

完整参数含义和使用示例见 [配置说明](../../../config/slam/README.md)。
配置行为测试还会验证参数改变后的实际位姿修正、地图分辨率、重力响应、状态有效期，
以及工厂参数快照、配置相对路径和文件先验地图加载。
