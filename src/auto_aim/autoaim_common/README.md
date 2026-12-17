# 自瞄公共接入层

算法原目录（`../detector`、`../predictor`、`../gimbal`）负责算法内核本身；
本目录负责把它们接入 core 与自瞄进程。公共头文件直接位于本目录，通过
`autoaim_common/模块名.hpp` 引用；工厂命名空间为 `pure::autoaim`，库名为
`pure_nav_auto_aim`。

| 文件/目录 | 职责 |
|---|---|
| `detector.hpp` | 检测工厂公共声明 |
| `tracker.hpp` | 跟踪工厂公共声明 |
| `solver.hpp` | 解算工厂公共声明 |
| `factory_detail.hpp` | 三个工厂共用的序列读取与频率校验 |
| `detector/`、`tracker/`、`solver/` | `factory.cpp` 读取参数、创建工厂；`product.hpp/.cpp` 实现 core 产品；`backends/` 保存配置 |
| `runtime/` | 进程配置加载、设备后端回调表与动态库加载 |
| `test/` | 接口合同测试 |

```cpp
#include "autoaim_common/detector.hpp"

auto factory = pure::autoaim::makeDetectorFactoryFor("color_detector");
auto product = factory->createTypedProduct();
auto* detector = dynamic_cast<pure::core::IDetector*>(product.get());
detector->init();
auto frame = detector->detect(image);
```

链接 `pure_nav_auto_aim` 获得公共头与 core 接口。工厂创建时校验并保存配置
快照，每次 `createTypedProduct()` 返回独立、未初始化的产品；`makeFactory(path)`
保留供模块单独调试与测试。

## 产品与算法

| 模块 | 算法 | 内核（算法区） | 产品（本目录） | 参数 |
|---|---|---|---|---|
| 检测 `IDetector` | `color_detector` | `detector/` 颜色连通域分割 | `detector/product.cpp` | `detector/backends/color_detector/config.yaml` |
| 检测 `IDetector` | `cuda` / `onnxruntime` / `openvino` | `detector/armor_network.cpp` 与对应推理引擎 | `detector/neural_product.cpp` 三个产品 | `detector/backends/<名称>/config.yaml` |
| 跟踪 `ITracker` | `constant_velocity` | `predictor/` 恒速卡尔曼 + 针孔三角化 | `tracker/product.cpp` | `tracker/backends/constant_velocity/config.yaml` |
| 跟踪 `ITracker` | `vehicle_ekf` | `predictor/armor_pose.cpp` 四角点 PnP 与 `predictor/vehicle_ekf.cpp` 整车 EKF | `tracker/vehicle_product.cpp` | `tracker/backends/vehicle_ekf/config.yaml` |
| 跟踪 `ITracker` | `outpost` | `predictor/outpost.cpp` 三板固定中心 EKF | `tracker/special_product.cpp` | `tracker/backends/outpost/config.yaml` |
| 跟踪 `ITracker` | `rune_small` / `rune_large` | `predictor/rune_motion.cpp` 线性/积分正弦相位模型 | `tracker/special_product.cpp` 五点 PnP + 固定平面 | `tracker/backends/rune_*/config.yaml` |
| 检测 `IDetector` | `rune_cuda` / `rune_onnxruntime` / `rune_openvino` | `detector/armor_network.cpp` 独立 18 通道五点符契约 | `detector/neural_product.cpp` | `detector/backends/rune_*/config.yaml` |
| 控制 `IAimSolver` | `gimbal_pid` / `gimbal_mpc` | `gimbal/pid_controller.cpp` / `gimbal/mpc_controller.cpp` | `solver/controller_product.cpp` | `solver/backends/<名称>/config.yaml` |
| 解算 `IAimSolver` | `gimbal` | `gimbal/` yaw/pitch 几何解算 | `solver/product.cpp` | `solver/backends/gimbal/config.yaml` |
| 解算 `IAimSolver` | `gimbal_ballistic` | `gimbal/ballistics.cpp` 无阻力拦截与发射许可 | `solver/product.cpp` | `solver/backends/gimbal_ballistic/config.yaml` |

内核不依赖 core 接口；基础内核依赖 Eigen 与标准库，网络检测增加 OpenCV
图像处理及可选 TensorRT/CUDA、ONNX Runtime、OpenVINO SDK。产品类负责格式
转换和生命周期。颜色检测、恒速跟踪与几何解算保留为原型闭环；网络检测已
支持 RobotPilots V5/V8 四角点、类别与颜色输出。模型契约、设备选择、构建
配置及跟踪接入约定见 [检测接入分析](detector/README.md)。整车跟踪使用
OpenCV 四角点 PnP 和 11 维 EKF，输出四面状态与几何不确定度；
`constant_velocity` 继续保留为基础原型。

## 数据流

```text
Image → IDetector → DetectionFrame
AutoAimInput(图像+标定+同步观察者) + DetectionFrame → ITracker → TargetState
TargetState + 控制器采样请求 → ITracker::predict → TargetPrediction
TargetPrediction + ObserverState → IAimSolver → AimSolution
```

检测空但有效（`DataStatus::kValid` + 空 detections）与推理失败（`kInvalid`）
严格区分。跟踪器在无观测时于 `max_prediction_s` 内预测，超期返回 `kLost`。
解算器对丢失、过期目标或无效观察者返回 `DataStatus::kInvalid` 的空解。

## 坐标约定

- 相机系：针孔模型，光轴向前为 +z、向右 +x、向下 +y；`constant_velocity` 原型按检测框和 `target_size_m` 反投影，整车/前哨后端
  使用四角点 PnP，符后端使用五点初始化平面。
- 跟踪输出在观察者消息头参考系，速度同系，m/s。恒速原型朝向未知、四元数为单位；整车/前哨/符后端
  按各自几何模型输出朝向。
- 解算输入目标与观察者须处于同一参考系。输出 `AimSolution.header.frame`
  为 `kBase`，yaw 绕 +z、pitch 绕 +y（向上为正），单位 rad。
- `AutoAimInput.lidar_obstacles` 为可选的雷达动态航迹，参考系须与 observer
  相同；当前只由恒速跟踪器用于视觉丢失时的速度保持，不刷新视觉观测年龄，
  并拒绝参与弹道发射许可。
- 云台相对 base 仅有旋转叠加（yaw/pitch/roll），安装平移未在
  `GimbalState` 中表达，`gimbal_offset_m` 仅补偿平移；实车按标定扩展外参。

## 进程与设备后端

进程入口为 `src/app/auto_aim.cpp`（`pure_nav_auto_aim_process`），读取
`config/autoaim.yaml` 的 `algorithms` 三项算法名。输入输出由 `backend` 动态库
提供，导出 `pure_nav_create_autoaim_backend` / `pure_nav_destroy_autoaim_backend`
两个 C 接口，回调结构见 `runtime/autoaim_backend.hpp`。旧配置顺序执行
`next → detect → track → predict → solve → publish`；默认实战配置启用
`special_targets.enabled`，由 `runtime/parallel_predictors.hpp` 更新整车、
前哨、小符、大符四路，符网络独立运行一次。`AutoAimInput.mode` 显式选择
送给解算器的结果，可选 `publish_targets` 回调提供四路诊断快照。

各预测器实例独占其状态，同帧任务全部完成后再进入下一帧；非零轨迹号高两位
编码目标模式。结构已扩展，设备动态库需要一同重编译。关闭并行后也可单独
选择专用跟踪算法。大小符模式不能从“已激活”分类猜测。

进程与 UI 通过 `runtime/autoaim_config.hpp` 的 `loadAutoAimConfig()` 共用配置
结构和校验规则；设备库路径相对 YAML 所在目录解析。配置加载只读取算法名与
后端路径，算法名称及内部参数由工厂校验，校验配置时不加载设备动态库。

```bash
bin/pure_nav_auto_aim_process --check-config
bin/pure_nav_auto_aim_process --config config/autoaim.yaml --backend /path/to/lib.so
```

无后端时进程报错退出，因为图像、标定与同步观察者状态只能由设备适配层提供。

## 验证

```bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R 'autoaim' --output-on-failure
```

`test_autoaim` 覆盖工厂类型、参数拒绝、颜色检测边界、卡尔曼收敛、丢失/预测
状态切换与几何解算有效性；不代表实车检测精度或云台标定验证。

`autoaim_armor_detector` 另覆盖三类网络检测工厂、图像预处理、RobotPilots
V5/V8 解码、FP16 转换与失败状态。`test_armor_inference` 随默认构建生成，
可使用真实模型单独检查已启用的 SDK，调用方式见检测接入说明。

`autoaim_vehicle_ekf` 覆盖部分可见装甲板关联、双半径与高度估计、协方差、
四角点 PnP、坐标变换、跟踪生命周期和配置拒绝。


`test_autoaim_video` 随默认构建生成，只运行检测/预测并保存 MP4、逐帧 CSV
和汇总；未提供标定时在视频上明确标记近似几何，不把结果报告为三维精度。
完整视频清单、多个战队的算法比较、模型契约、复现命令与真实视频限制见
[20261130 评测](../../../assets/docs/research/AUTOAIM_20261130.md)。

`autoaim_special_targets` 覆盖三板正反转/停止/倍速、协方差、大小符连续相位
与换叶、三维 PnP/观察者变换、生命周期、五点解码和四路分发。实际大符回放
尚未达到持续拟合就绪，真实小符与实车效果未验收。


## PID 与 MPC 云台控制

在 `config/autoaim.yaml` 中选择 `algorithms.gimbal: gimbal`、`gimbal_pid`、`gimbal_mpc` 或 `gimbal_ballistic`。
两者都以同步 `GimbalState` 为反馈，通过 `AimSolution.control_mode=kVelocity`
输出 yaw/pitch 角速度；角度字段保留瞄准参考。设备端须执行速度环并核对输出有效期。
默认 `gimbal` 继续输出位置模式。`AimSolution` 结构已扩展，设备动态库需要重新编译。

PID 的两个轴独立配置增益和积分限幅；MPC 以角度/角速度状态和一阶速度环模型进行
盒约束 QP 优化。算法公式、时间与重置合同、配置和验证见
[云台控制指南](../../../assets/docs/guides/GIMBAL_CONTROL.md)。
`autoaim_gimbal_control` 验证静止与移动目标闭环、最短 yaw、限速、抗饱和、
MPC 两步独立网格最优解对照、配置拒绝、失效与状态重置；不代表实机电机整定完成。


## 当前与未来状态统一序列

`TargetState` 为图像时刻的估计和模型诊断快照；`TargetPrediction` 为控制器消费的
带绝对时间戳状态序列，保留原始估计 header 与期限。进程在滤波后向
`ITracker::predict()` 请求当前控制时刻起的状态；PID 取首点，MPC 使用当前点和
后续时域点，目标运动只由预测器负责。整车、前哨和大小符保留各自的非线性传播。
空序列、过期或 MPC 时域覆盖不足使输出失效；预测不会改变在线滤波或关联历史。
`ITracker/IAimSolver` 接口已变更，自定义预测器和设备动态库需同步更新并重编译。
