# Auto Aim 目录

算法实现区保留各算法仓库的源码、原配置与资源；本工程的接口转接、工厂、
参数读取及构建装配统一放在 `autoaim_common`，与导航 `navigation/nav_common`
的排布一致。

```text
auto_aim/
  detector/             检测算法实现区（颜色连通域、装甲板网络和三种推理引擎）
  predictor/            跟踪算法实现区（恒速、整车 EKF、三板前哨与大小符运动内核）
  gimbal/               云台算法实现区（几何解算、双轴 PID、有限时域 MPC 与弹道拦截）
  autoaim_common/
    detector.hpp        检测工厂公共声明
    tracker.hpp         跟踪工厂公共声明
    solver.hpp          解算工厂公共声明
    factory_detail.hpp  参数读取与数值校验辅助
    detector/           检测产品、工厂与后端配置
    tracker/            跟踪产品、工厂与后端配置
    solver/             解算产品、工厂与后端配置
    runtime/            进程配置加载、设备后端回调表与动态库加载
    test/               接入合同测试
```

算法内核不依赖 core 接口；基础内核依赖 Eigen 与标准库，网络检测使用
OpenCV 和可选推理 SDK。产品类在 `autoaim_common`
中包装内核并实现 `IDetector/ITracker/IAimSolver`。新增真实算法时，算法源码
放入对应类别目录，产品、core 接口实现、参数读取与构建规则放入
`autoaim_common/<类别>/`，避免往算法目录加入本工程的 native/common 层。
各类别的 `factory.cpp` 负责参数校验与产品创建，`product.hpp/.cpp` 负责产品
生命周期、core 数据转换和运行状态；产品实现位于内部 `detail` 命名空间。

进程通过算法名称选择产品，不提供调参文件路径。当前接入配置位于
`autoaim_common/{detector,tracker,solver}/backends/<算法名>/config.yaml`。

数据流为 `Image → IDetector → DetectionFrame → ITracker::track → TargetState；
ITracker::predict → TargetPrediction → IAimSolver → AimSolution`，支持 `gimbal` 几何角度、
`gimbal_pid` 与 `gimbal_mpc` 角速度控制，以及 `gimbal_ballistic` 位置模式的
无阻力弹道拦截与 `fire_authorized` 建议位。恒速跟踪器可用
`AutoAimInput.lidar_obstacles` 在视觉短时丢失时做雷达速度辅助，保持状态标记为
`lidar_assisted` 且不授权发射；该字段的跨进程供给由设备/应用层接入。
云台模型、配置与设备输出约定见 [云台控制](../../assets/docs/guides/GIMBAL_CONTROL.md)，完整接口与坐标约定见
[接入层说明](autoaim_common/README.md)，进程入口见 [应用目录](../app/README.md)。

新增网络检测产品 `cuda`（TensorRT 10+）、`onnxruntime`、`openvino`，共享
RobotPilots V5/V8 装甲板四关键点预处理与解码，仍通过 `IDetector` 接入。
设备选型、模型下载、输入范围和构建说明见
[检测接入分析](autoaim_common/detector/README.md)。


新增 `outpost`、`rune_small`、`rune_large` 专用预测器，以及独立五关键点
`rune_onnxruntime/rune_openvino/rune_cuda` 检测。默认实战配置同步更新四路
目标，由设备输入模式选定输出；参数 UI 与配置检查共用工厂校验。视频工具、
算法调研与实测边界见 [20261130 评测](../../assets/docs/research/AUTOAIM_20261130.md)。
