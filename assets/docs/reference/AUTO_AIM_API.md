# 自瞄 API 参考

以当前工作区 C++17 声明与实现为准。统一手册见 [全仓库 API 手册](API_MANUAL.md)，
本专题的 [离线 HTML](AUTO_AIM_API.html) 支持目录、全文搜索和打印。
稳定接入入口为 core 接口与 `pure::autoaim` 工厂；`detail` 产品和算法内核属于
模块扩展接口。相机采集、姿态同步、设备指令转换由设备后端负责。

## 1. 链路、所有权与时间

```text
AutoAimBackend::next → AutoAimInput
  image → IDetector::detect → DetectionFrame
  input + detections → ITracker::track → TargetState
  target snapshot + prediction request → ITracker::predict → TargetPrediction
  prediction + observer + now_ns → IAimSolver::solve → AimSolution
  → AutoAimBackend::publish
```

进程在单线程中顺序执行，不创建推理流水线程。一个可变产品实例由一个调度线程
独占，多个相机或并发任务应创建独立实例。工厂返回 `unique_ptr`；图像拥有像素，
SDK 推理输出复制到自有张量后再返回。不要将已经归还相机 SDK 的缓冲伪装为有效图像。

| 项目 | 约定 |
|---|---|
| 长度、角度、速度 | m、rad、m/s、rad/s；图像坐标为像素 |
| 时间 | `Timestamp=int64_t`，主机单调 ns；图像时刻应为曝光中点 |
| 帧身份 | `DataHeader{stamp_ns,sequence,session,frame}`；重启来源更换 session |
| 像素格式 | `PixelFormat`：Unknown=0、Mono8=1、Bgr8=2、Rgb8=3 |
| 相机坐标 | 针孔坐标约定：+z 光轴向前、+x 向右、+y 向下；外参须匹配实际安装 |
| 观察者与目标 | `base_pose`、目标位置及速度使用观察者消息头参考系 |
| 解算输出 | `Frame::kBase`，yaw 绕 z，pitch 输出约定为向上正；设备侧完成零位和符号映射 |
| 状态 | `DataStatus`：Unavailable=0、Valid=1、Stale=2、Invalid=3 |
| 跟踪状态 | `TrackingState`：Lost=0、Acquiring=1、Tracking=2、Predicting=3 |

同帧身份、曝光时刻姿态和标定有效性属于输入契约，不能把最新云台反馈直接配给历史图像。
当前 tracker 的实际检查范围见第 7 节，不应据接口注释推断已实现完整同步保护。

## 2. 公共数据结构

入口：[autoaim_ds.hpp](../../../src/core/data/autoaim_ds.hpp)，链接 `pure_nav_core`。

| 类型 | 字段与意义 |
|---|---|
| `Image` | `header,width,height,stride_bytes,format,pixels`；缓冲至少 `stride_bytes*height` 字节，允许行填充 |
| `ImageRect` / `ImagePoint` | `x,y,width,height` / `x,y`，原图左上为原点 |
| `DetectResult` | `bounding_box,confidence,class_id,color_id,keypoints`；`-1` 类别/颜色表示未知 |
| `DetectionFrame` | 原图 `header`、执行 `status` 和检测数组；`kValid` + 空数组为成功未检出 |
| `GimbalState` | `header,pitch,yaw,roll,pitch_rate_rps,yaw_rate_rps,status` |
| `CameraModel` | `calibrated,intrinsics,distortion,camera_in_gimbal`；外参将相机点变换至云台系 |
| `ObserverState` | `header,base_pose,gimbal,status`；调用者提供曝光时刻的同步快照 |
| `AutoAimInput` | `image,camera,observer`，一次自瞄更新的全部输入 |
| `TargetState` | `header,track_id,pose,velocity,tracking,confidence,valid_until_ns` |
| `TargetPredictionRequest` | `start_ns,step_ns,count`；含当前控制时刻的采样网格 |
| `TargetPredictionPoint` | `stamp_ns,pose,velocity`；模型预测时刻的靶位、姿态及瞬时速度 |
| `TargetPrediction` | `header,track_id,tracking,confidence,valid_until_ns,points`；保留原估计来源的控制序列 |
| `AimSolution` | `header,track_id,yaw_rad,pitch_rad,valid_until_ns,status,control_mode,yaw_rate_rps,pitch_rate_rps`；角度/速度执行模式显式区分，不代表设备已执行 |

网络检测的四角点顺序为**左上、左下、右下、右上**；颜色连通域产品只给出一个质心，
不得以角点索引解释它。`DetectResult` 新增颜色字段后，使用该结构的二进制模块需重编译。

## 3. 产品接口和工厂

入口：[autoaim_factory.hpp](../../../src/core/factory/autoaim_factory.hpp)，
算法库 `pure_nav_auto_aim`。`AutoAimModule` 的 Detector/Tracker/Solver 值为 0/1/2。

| API | 输入与返回 |
|---|---|
| `IAutoAimProduct::module()` | 查询模块类别 |
| `IDetector::detect(const Image&)` | 返回 `DetectionFrame` |
| `ITracker::track(const AutoAimInput&, const DetectionFrame&)` | 返回 `TargetState` |
| `IAimSolver::solve(const TargetPrediction&, const ObserverState&, Timestamp)` | 返回 `AimSolution` |
| `defaultDetectorConfigPath(name="color_detector")` | 检测模块参数的绝对路径 |
| `defaultTrackerConfigPath(name="constant_velocity")` | 跟踪模块参数的绝对路径 |
| `defaultSolverConfigPath(name="gimbal")` | 解算模块参数的绝对路径 |
| `makeDetectorFactoryFor(name)` / `makeTrackerFactoryFor(name)` / `makeSolverFactoryFor(name)` | 按算法名创建 `unique_ptr<core::IAutoAimFactory>` |
| `makeDetectorFactory(path=default)` / `makeTrackerFactory(path=default)` / `makeSolverFactory(path=default)` | 显式 YAML 参数文件创建工厂 |

工厂阶段校验参数并保存快照，修改 YAML 不会影响已有工厂。每次
`createTypedProduct()` 返回独立、尚未初始化的产品。未知名称、非法字段/版本、
数值越界会抛 `invalid_argument`。模块参数路径基于编译时模块位置，不依赖运行 cwd。

```cpp
#include "autoaim_common/detector.hpp"

auto factory = pure::autoaim::makeDetectorFactoryFor("onnxruntime");
auto product = factory->createTypedProduct();
auto& detector = dynamic_cast<pure::core::IDetector&>(*product);
product->init();  // 此时加载模型、创建会话；失败抛异常。
auto detections = detector.detect(image);
if (detections.status == pure::core::DataStatus::kValid) {
  // detections.detections 允许为空。
}
```

## 4. 三种网络检测产品

入口：[neural_product.hpp](../../../src/auto_aim/autoaim_common/detector/neural_product.hpp)。
产品在 `pure::autoaim::detail`；业务装配优先使用上述工厂。

| 名称 | 产品 | 模型 / 推理设备 | 特有配置 |
|---|---|---|---|
| `cuda` | `CudaDetector` | TensorRT 10+ / CUDA，加载预先构建的 `.engine` | `device_id` |
| `onnxruntime` | `OnnxRuntimeDetector` | ONNX Runtime CPU EP，ONNX；启用图优化 | `num_threads` |
| `openvino` | `OpenVinoDetector` | OpenVINO ONNX 或 IR，按配置编译到 CPU/GPU 等设备 | `device` |
| `color_detector` | `ColorDetector` | CPU 颜色连通域，无神经网络模型 | 见第 6 节 |

`NeuralDetector::Options` 包含 `network: detector::NetworkOptions` 与
`frequency_hz`；每个产品构造函数接收此 Options。公共生命周期：

| API | 行为、失败与线程 |
|---|---|
| `init()` | 释放旧会话，校验模型文件并创建新会话；失败抛异常且不会继续使用旧会话 |
| `getFreq() const noexcept` | 返回建议调度 Hz，不自动创建定时器 |
| `detect(image)` | 同步预处理、推理、后处理，保留原图消息头；坏输入、未初始化、推理失败返回 `kInvalid`，清空部分结果 |
| `lastError() const noexcept` | 返回最近失败原因的内部字符串引用；成功检测后清空，不能跨并发调用持有使用 |

三个 SDK 可同时编入同一库。某 SDK 未启用时对应产品类型仍存在，`init()` 明确
报不可用；不会静默替换为其他后端。初始化失败可读取 `lastError()`；调用方还应捕获异常。
RGB/BGR/Mono 均可输入，缓冲和行跨度先校验。

## 5. 模型契约、预处理与配置

参考 [RobotPilots 装甲板模型部署库](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models)，
固定模型版本、哈希与许可说明见 [模型目录](../../models/robotpilots/README.md)。
此处的输出契约不适用于任意普通 YOLO 模型。

| `model_format` | 典型输入 | 输出形状 | 候选字段 |
|---|---|---|---|
| `robotpilots_v5` | `[1,3,640,640]` | `[1,N,22]` | 0–7 四角点，8 总体 logit，9–12 颜色，13–21 数字类别 |
| `robotpilots_v8` | `[1,3,480,640]` | `[1,21,N]` | 0–3 颜色，4–12 类别，13–20 四角点 |

V5 对总体 logit 做稳定 Sigmoid；V8 取最高类别分数。类别 0–8 分别为哨兵、英雄、
工程、3/4/5 号步兵、前哨站、基地底部、基地顶部。颜色 0 蓝、1 红、2 白、3 紫；
紫色始终丢弃。V8 特定版本不再识别部分旧类别，编号仍按原输出契约保留。

共享预处理将图像转 RGB，按比例双线性缩放、以灰度 124 居中填充，生成 NCHW，
像素乘 `input_scale`。后处理还原原图角点，剔除非有限、越界、退化框，执行跨类别
外接矩形 IoU NMS，再按置信度限制数量。本层不包含白色装甲板的历史颜色关联策略。

参数位于 `src/auto_aim/autoaim_common/detector/backends/<名称>/config.yaml`：

| 参数 | 约束 / 作用 |
|---|---|
| `version,algorithm` | 版本 1；algorithm 与所属产品名称一致 |
| `frequency_hz` | `(0,10000]`，建议 Hz |
| `model_path` | 非空，路径相对本模块 YAML 所在目录解析；文件在 init 时检查 |
| `model_format` | 上表两个枚举；不自动按张量猜测普通 YOLO 版本 |
| `input_width,input_height` | 整数 `[1,8192]`，实际静态模型尺寸必须相符；动态输入固定为本配置尺寸 |
| `input_scale` | `(0,1]`；固定下载版本 ONNX/IR 实测使用 `1.0`，其他导出需核对范围 |
| `confidence_threshold` | `(0,1)` |
| `nms_threshold` | `(0,1]`，IoU |
| `max_detections` | `[1,10000]`，NMS 后结果上限 |
| `target_color` | -1 保留蓝红白，0/1/2 只保留对应颜色 |
| `device_id` | CUDA 非负设备编号，仅 cuda 配置接受 |
| `num_threads` | `[1,1024]` CPU intra-op 线程数，仅 onnxruntime 接受 |
| `device` | 非空 OpenVINO 设备名称，仅 openvino 接受 |

TensorRT 使用 profile 0，要求一个输入、一个输出、线性 device 张量及可由输入形状
确定的输出维度。SDK 边界支持 FP32/FP16，公共张量为自有 `vector<float>`。
自定义外部插件、打包 I/O、数据相关动态输出不在当前实现范围。

```bash
python3 scripts/fetchArmorModel.py
# 在目标 NVIDIA 设备上创建匹配的 engine：
trtexec --onnx=assets/models/robotpilots/armor_v8.onnx \
  --saveEngine=assets/models/robotpilots/armor_v8.engine --fp16
```

CMake：`PURE_NAV_DETECTOR_TENSORRT`、`PURE_NAV_DETECTOR_ONNXRUNTIME`、
`PURE_NAV_DETECTOR_OPENVINO` 支持 AUTO/ON/OFF。AUTO 找到 SDK 即启用，ON 缺失即
配置失败。SDK 查找支持第三方安装前缀，以及 `TENSORRT_ROOT`、`ONNXRUNTIME_ROOT`、
`OpenVINO_DIR`。输入范围和完整接入细节见
[检测实现分析](../../../src/auto_aim/autoaim_common/detector/README.md)。

算法扩展接口位于 `detector/armor_network.hpp`：`validate`、`elementCount`、
`validateInputShape`、`validateOutputShape`、`preprocess`、`postprocess`、
`floatToHalf`、`halfToFloat`；`InferenceEngine::infer` 及三个 `make*Engine` 工厂
用作内部同步推理桥接。直接调用内核前应验证 Options，图像视图不拥有像素。

## 6. 颜色检测原型

`ColorDetector` 包装 `detector/color_detector.hpp` 的 `detect(rgb,width,height,stride,options)`。
内核按颜色欧氏距离提取四邻域连通域，按面积降序输出；置信度为框内前景占比。
参数为 `target_rgb` 三通道 `[0,255]`、`tolerance`、`min_area`、
`max_detections` 和 `frequency_hz`。产品输出类别 0、一个面积质心关键点，颜色字段保持未知。
`init()` 无跨帧状态，坏像素布局返回无效检测；它不依赖网络会话的初始化标志。

## 7. 跟踪与实际检查边界

工厂入口 `autoaim_common/tracker.hpp`，当前算法 `constant_velocity`。
`ConstantVelocityTracker::init()` 清除滤波、身份及时间历史；未 init 调用 track 抛
`logic_error`。每次按 `observer.header.stamp_ns` 推进；重复/倒退时间返回 `kLost`。

实现选取**严格大于** `min_confidence` 的最高分检测，按固定 `target_size_m` 与
检测框宽高估深；可用宽/高各给一个深度，再取平均。相机点经过
`camera_in_gimbal → Rz(yaw)Ry(pitch)Rx(roll) → base_pose` 转到观察者参考系，
再做六维恒速卡尔曼更新。观测跳变距离超过 `gate_distance_m` 时重置并增加 track_id。
首个有效轨迹 ID 为 1。无观测在 `max_prediction_s` 内预测，超期 Lost；当前实现
不输出 Acquiring 状态，目标朝向保持单位四元数。

| 配置 | 当前默认 |
|---|---|
| `frequency_hz` | 30 |
| `target_size_m` | `[0.135,0.055]` m |
| `max_prediction_s` | 0.3 s |
| `process_noise,measurement_noise` | 5.0、0.05 |
| `gate_distance_m,min_confidence` | 1.0 m、0.3 |

当前代码只以 observer 的总 status 和 camera.calibrated 作为观测前置条件，尚未
逐项校验 `DetectionFrame.status`、检测与图像的 header 一致性、云台自身 status、
完整标定矩阵或坐标变换有限性。调用方必须提供满足契约的输入，并自行拦截失败检测。
关键点、类别、颜色和畸变数组目前不参与估深；没有四点 PnP、多目标关联、
按装甲板大小选尺寸或完整云台安装平移。这些是实现边界，不能当作已实现能力。

## 8. 几何云台解算与闭环控制

`ITracker::track()` 更新图像时刻估计，`predict(TargetPredictionRequest)` 只读生成
控制时刻起的状态序列；`IAimSolver::predictionRequest(now_ns)` 定义所需网格。
首点必须为 now_ns；PID/几何解算仅用首点，MPC 使用后续点，不在控制层重建目标运动。
序列保留原始估计时间和身份，期限截断尾部，时域不足或时间错配使 MPC 返回无效解。

入口 `autoaim_common/solver.hpp`，算法 `gimbal`，产品 `GimbalSolver`。
`init()` 无跨帧状态。`solve(target,observer,now_ns)` 在目标 Lost、observer 非 Valid、
目标过期或两者参考系不一致时返回 `kInvalid`。实现将预测序列首点的位置经 base_pose 逆变换，
减 `gimbal_offset_m` 后求 `atan2(y,x)` 和 `atan2(z,hypot(x,y))`；水平距离小于
`1e-9` 或角度非有限时无解。有效解输出 base 系、保留 track_id，期限为
`min(target.valid_until_ns, now_ns + validity_s)`。设备输出前仍需检查有效性及期限。

默认 `frequency_hz:100`、`gimbal_offset_m:[0,0,0]`、`validity_s:0.1`。
此接口提供几何跟随角度，不包含弹道、发射控制、延迟补偿或机械限位。

`gimbal_pid` / `gimbal_mpc` 由 `GimbalController` 接入同一工厂，输出
`AimSolution.control_mode=kVelocity`，`yaw_rate_rps/pitch_rate_rps` 为设备速度环指令。
`yaw_rad/pitch_rad` 保留瞄准参考角；原 `gimbal` 输出 `kPosition`。
控制器要求有效、未过期且曝光时刻同步的 `kBase` 云台角度/角速度反馈，
目标和观察者位于同一参考系。PID 包含速度前馈、反馈阻尼及抗饱和积分；
MPC 预测一阶速度环响应并求解有界角速度 QP，固定迭代预算内不收敛则返回无效零速。
目标/会话切换、长间隔或失效输入重置历史。详细参数与模型见
[云台控制指南](../guides/GIMBAL_CONTROL.md)。

## 9. 设备后端与进程配置

入口 `autoaim_common/runtime/autoaim_backend.hpp`，命名空间 `pure::app`。

| API | 契约 |
|---|---|
| `AutoAimBackend::next(AutoAimInput&)` | 有界返回；kWaiting=0、kReady=1、kFinished=2 |
| `AutoAimBackend::publish(const AimSolution&)` | 有界输出回调；按 control_mode 执行，根据 status/期限决定设备动作 |
| `loadAutoAimBackend(library_path,config_path)` | 返回绑定销毁函数与 dlclose 的独占句柄 |
| `loadAutoAimConfig(path)` | 解析算法名及 backend 路径；不加载动态库，算法名由工厂验证 |

动态库必须导出：

```cpp
extern "C" pure::app::AutoAimBackend* pure_nav_create_autoaim_backend(const char* config);
extern "C" void pure_nav_destroy_autoaim_backend(pure::app::AutoAimBackend* backend);
```

这是同编译器/同结构定义的 C++ ABI，函数名称使用 C linkage；不是跨语言稳定 C ABI。
所有捕获对象和 SDK 资源须在卸载动态库前销毁，销毁函数不得抛异常。

`config/autoaim.yaml` 的 `algorithms.detector/predictor/gimbal` 选择名称，backend
为相对该 YAML 的动态库路径，可由命令行 `--backend` 覆盖。无后端时正常运行入口报错，
因为输入图像、标定和同步姿态需要设备提供。`--check-config` 只做静态校验，
不证明 SDK、模型、相机或云台可用。进程遇到 Waiting 等待 1 ms，Finished 退出。
算法 getFreq 在当前顺序进程中不承担独立调度。

## 10. 示例与验证入口

```bash
bin/pure_nav_auto_aim_process --config config/autoaim.yaml --check-config
bin/pure_nav_auto_aim_process --config config/autoaim.yaml --backend /path/to/lib.so
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R autoaim --output-on-failure
bin/test/test_armor_inference onnxruntime assets/models/robotpilots/armor_v8.onnx v8 1
bin/test/test_armor_inference openvino assets/models/robotpilots/armor_v8.xml v8 1
```

`autoaim_contracts` 检查基础工厂/检测/跟踪/解算；`autoaim_armor_detector` 检查
图像预处理、模型解码、FP16、失败状态、参数与工厂快照。真实模型诊断需对应 SDK，
可追加 `image.rgb width height` 检查实际检出。单元测试不代表真实相机精度或云台标定。

## 11. 精确声明附录

以下从当前工作区头文件生成，包含公共接口和供扩展使用的模块声明；`detail`
类不视为稳定二进制 API。维护命令：`python3 scripts/docs/generateAutoAimApi.py`。

<!-- API_HEADERS_BEGIN -->

### src/core/data/type_alias.hpp

[查看源文件](../../../src/core/data/type_alias.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>

namespace pure::core {
  using Mat3f = Eigen::Matrix3f;           ///< 三阶浮点矩阵。
  using Vec3f = Eigen::Vector3f;           ///< 三维浮点向量。
  using Vec3d = Eigen::Vector3d;           ///< 三维双精度向量。
  using Quaterniond = Eigen::Quaterniond;  ///< 姿态四元数，使用前须归一化。
  using Timestamp = std::int64_t;          ///< 本机单调时钟时间，单位 ns。

  /// @brief 数据坐标系；变换由应用层提供，禁止仅改标识冒充变换。
  enum class Frame : std::uint8_t {
    kUnknown,
    kMap,
    kOdom,
    kBase,
    kLidar,
    kCamera,
    kGimbal,
    kImu
  };
  /// @brief 一次观测的身份；时间 0 合法，业务字段显式表达有效性。
  struct DataHeader {
    Timestamp stamp_ns{0};         ///< 采样时刻，不是处理完成时刻。
    std::uint64_t sequence{0};     ///< 会话内递增序号。
    std::uint64_t session{0};      ///< 来源重启后更换的会话号。
    Frame frame{Frame::kUnknown};  ///< 数据坐标系。
  };
  /// @brief 三维位姿；orientation 将局部坐标旋转到消息头参考系。
  struct Pose3D {
    Vec3d position{Vec3d::Zero()};                     ///< 位置，m。
    Quaterniond orientation{Quaterniond::Identity()};  ///< 单位四元数。
  };
  /// @brief 数据健康状态；有效期限由调度方按单调时钟检查。
  enum class DataStatus : std::uint8_t {
    kUnavailable,
    kValid,
    kStale,
    kInvalid
  };
}  // namespace pure::core
```

### src/core/data/autoaim_ds.hpp

[查看源文件](../../../src/core/data/autoaim_ds.hpp)

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "data/nav_ds.hpp"
#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 相机像素布局；应用层负责厂商缓冲转换。
  enum class PixelFormat : std::uint8_t { kUnknown, kMono8, kBgr8, kRgb8 };
  /// @brief 拥有像素数据的图像；不借用已经归还的相机缓冲。
  struct Image {
    DataHeader header;  ///< 曝光中点时刻，坐标系为相机。
    std::uint32_t width{0}, height{0}, stride_bytes{0};  ///< 图像尺寸及行跨度。
    PixelFormat format{PixelFormat::kUnknown};           ///< 像素格式。
    std::vector<std::uint8_t> pixels;  ///< 至少 stride_bytes * height 字节。
  };
  /// @brief 图像中的矩形区域，以左上角为原点。
  struct ImageRect {
    double x{0}, y{0}, width{0}, height{0};  ///< 像素单位。
  };
  /// @brief 图像关键点，用于目标几何与位姿估计。
  struct ImagePoint {
    double x{0}, y{0};  ///< 像素坐标，顺序由检测模型契约定义。
  };
  /** @brief 模型任务域，防止符激活类别与装甲板数字类别混用。 */
  enum class DetectionKind : std::uint8_t { kArmor, kRune };
  /// @brief 一次比赛目标检测，尚不代表已经获得三维位置。
  struct DetectResult {
    ImageRect bounding_box;  ///< 图像框。
    double confidence{0};    ///< [0,1]。
    int class_id{-1};        ///< 模型类别，-1 表示未知。
    int color_id{-1};        ///< -1 未知；装甲板模型为 0 蓝、1 红、2 白、3 紫。
    std::vector<ImagePoint>
        keypoints;  ///< 可选几何关键点，缺失时估计器应降级。
    DetectionKind kind{DetectionKind::kArmor};  ///< 分类编号所属模型任务域。
  };
  using DetectResults = std::vector<DetectResult>;  ///< 单帧检测集合。
  /// @brief 带来源与状态的单帧检测，空结果可表示有效的未检出。
  struct DetectionFrame {
    DataHeader header;  ///< 原图时刻、序号和相机坐标系。
    DataStatus status{DataStatus::kUnavailable};  ///< 检测是否成功执行。
    DetectResults detections;                     ///< 检测集合。
  };
  /// @brief 云台反馈，角度方向为右手系，零位与外参由标定定义。
  struct GimbalState {
    DataHeader header;                            ///< 反馈时刻，参考系为车体。
    double pitch{0}, yaw{0}, roll{0};             ///< rad。
    double pitch_rate_rps{0}, yaw_rate_rps{0};    ///< rad/s。
    DataStatus status{DataStatus::kUnavailable};  ///< 是否有效。
  };
  /// @brief 已标定的相机参数，矩阵和畸变模型由估计器解释。
  struct CameraModel {
    bool calibrated{false};  ///< 是否完成本相机标定。
    Eigen::Matrix3d intrinsics{Eigen::Matrix3d::Identity()};  ///< 像素内参。
    std::vector<double> distortion;  ///< 模型约定的畸变系数。
    Pose3D camera_in_gimbal;         ///< 相机到云台的外参。
  };
  /// @brief 目标跟踪状态。
  enum class TrackingState : std::uint8_t {
    kLost,
    kAcquiring,
    kTracking,
    kPredicting
  };
  /// @brief 同步后的观察者状态，防止历史图像配上最新位姿。
  struct ObserverState {
    DataHeader header;   ///< 参考系与曝光时刻。
    Pose3D base_pose;    ///< 车体在参考系中的姿态，含坡面俯仰横滚。
    GimbalState gimbal;  ///< 插值到曝光时刻的云台反馈。
    DataStatus status{DataStatus::kUnavailable};  ///< 同步是否有效。
  };
  /**
   * @brief 两组对向装甲板的几何估计，不表示四块板均已被实际观测。
   * @note A 组为面 0/2，B 组为面 1/3；高度差为 B 组减 A 组。
   */
  struct VehicleGeometry {
    std::array<double, 2> radii_m{};  ///< A/B 组半径，m。
    double height_difference_m{0};    ///< B-A 高度差，m。
    Eigen::Matrix3d covariance{Eigen::Matrix3d::Zero()};
    ///< 参数顺序 [r_A,r_B,delta_h]，元素单位 m²，保留交叉协方差。
    std::array<double, 3> stddev_m{};  ///< 上述协方差对角线的平方根，m。
    std::array<std::uint64_t, 2> observation_count{};  ///< A/B 有效量测数。
    std::array<bool, 3> ready{};  ///< 各参数满足观测次数及标准差门限。
    bool all_ready{false};        ///< ready 全为真；不等同于实车精度保证。
  };
  /** @brief 由整车模型生成的单面状态；坐标系、时刻继承 TargetState。 */
  struct ArmorState {
    Pose3D pose;  ///< 板中心位姿；局部 +x 指向车辆中心，+z 为参考系向上。
    Vec3d velocity{Vec3d::Zero()};  ///< 包括整车平移和绕中心转动，m/s。
    Eigen::Matrix4d covariance{Eigen::Matrix4d::Zero()};
    ///< [x,y,z,yaw] 协方差，单位依次为 m、m、m、rad 的乘积。
  };
  /**
   * @brief 11 维、两组半径/高度的四装甲板整车状态。
   * @note covariance 顺序为 [cx,vx,cy,vy,z_A,vz,theta,omega,r_A,r_B,
   * delta_h]；各维单位依次为 m,m/s,m,m/s,m,m/s,rad,rad/s,m,m,m。
   * 面索引在一次 track_id 内固定，以首次观测面为 0，逆时针每面增加 pi/2；
   * 不对应裁判系统编号。目标假定直立，四面水平法向相隔 pi/2。
   */
  struct VehicleState {
    Vec3d center_position{Vec3d::Zero()};  ///< xy 为中心，z 为 A 组板高，m。
    Vec3d linear_velocity{Vec3d::Zero()};  ///< 中心平移速度，m/s。
    double yaw_rad{0}, yaw_rate_rps{0};    ///< 面 0 内向法向及角速度。
    VehicleGeometry geometry;              ///< 几何参数及不确定度。
    Eigen::Matrix<double, 11, 11> covariance{
        Eigen::Matrix<double, 11, 11>::Zero()};  ///< 完整状态协方差。
    std::array<ArmorState, 4> armors;    ///< 含遮挡面的模型估计，不是伪量测。
    std::uint8_t observed_face_mask{0};  ///< 本帧接受量测的面，bit i 对应面 i。
    int selected_face_index{0};  ///< TargetState.pose/velocity 对应的面。
  };
  /** @brief 三板前哨站状态，坐标、时间继承 TargetState。 */
  struct OutpostState {
    Vec3d center_position{Vec3d::Zero()};  ///< 固定旋转中心，m。
    double radius_m{0}, phase_rad{0},
        angular_speed_rps{0};  ///< 几何先验与运动。
    Eigen::Matrix<double, 5, 5> covariance{Eigen::Matrix<double, 5, 5>::Zero()};
    ///< [cx,cy,z,phase,omega] 协方差，不含固定半径的标定误差。
    std::array<ArmorState, 3> armors;          ///< 当前三面，非实际检测结果。
    std::array<Vec3d, 3> predicted_positions;  ///< horizon_s 后的三面位置，m。
    double horizon_s{0};                       ///< 预测时长，s。
    unsigned observed_face_mask{0};            ///< 当前真实接受量测面位图。
    int selected_face{0};                      ///< TargetState 对应面。
  };
  /** @brief 能量机关状态，世界参考系中三维圆周与连续运动拟合。 */
  struct RuneState {
    bool large{false}, motion_ready{false};  ///< 大符标识、完整运动拟合就绪。
    Vec3d center_position{Vec3d::Zero()};    ///< R 中心，m。
    Vec3d plane_normal{Vec3d::UnitX()};      ///< 有向旋转轴，单位向量。
    double radius_m{0}, phase_rad{0}, angular_speed_rps{0};  ///< 被选扇叶运动。
    double fit_rms_rad{0};  ///< 角度域拟合误差；未就绪时可为 inf。
    double horizon_s{0};    ///< 预测时长，s。
    Vec3d predicted_position{Vec3d::Zero()};  ///< horizon_s 后靶心，m。
  };
  /// @brief 三维目标状态，用于比赛目标观测和云台跟随。
  struct TargetState {
    DataHeader header;                             ///< 估计时间和位置参考系。
    std::uint64_t track_id{0};                     ///< 会话内跟踪标识。
    Pose3D pose;                                   ///< 目标位姿。
    Vec3d velocity{Vec3d::Zero()};                 ///< 同一参考系速度，m/s。
    TrackingState tracking{TrackingState::kLost};  ///< 跟踪状态。
    double confidence{0};                          ///< [0,1]。
    Timestamp valid_until_ns{0};                   ///< 预测有效期限。
    std::optional<VehicleState> vehicle;  ///< 整车后端的扩展输出，旧后端为空。
    std::optional<OutpostState> outpost;  ///< 前哨站专用输出。
    std::optional<RuneState> rune;        ///< 大小能量机关专用输出。
    bool lidar_assisted{false};  ///< 当前估计是否依赖雷达动态航迹保持。
  };
  /** @brief 控制器向预测器请求的采样网格，包含控制时刻本身。 */
  struct TargetPredictionRequest {
    Timestamp start_ns{0};        ///< 首元素的绝对单调时间，ns。
    Timestamp step_ns{10000000};  ///< 相邻元素间隔，ns，必须为正。
    std::size_t count{1};  ///< 含首元素的样本数，[1,201]，总跨度不超过 2 s。
  };
  /** @brief 某个绝对时刻、固定参考系内的被选目标状态。 */
  struct TargetPredictionPoint {
    Timestamp stamp_ns{0};          ///< 样本绝对时间，ns。
    Pose3D pose;                    ///< 该时刻的靶位和朝向。
    Vec3d velocity{Vec3d::Zero()};  ///< 该时刻同参考系中的瞬时速度，m/s。
  };
  /**
   * @brief 预测器生成的目标状态序列，控制器只做几何变换，不重建运动模型。
   * @note header 保留估计快照的时间/参考系/来源，不能用未来样本刷新其年龄。
   * points.front() 为请求的当前控制时刻；后续点严格按请求网格排列。
   * 序列不跨 track_id、面或扇叶；超过 valid_until_ns 的尾部截断。
   * 失效、获取中或过期输出为空；消费者须检查覆盖范围，禁止补造预测点。
   */
  struct TargetPrediction {
    DataHeader header;          ///< 原始估计时刻与样本共用的参考系。
    std::uint64_t track_id{0};  ///< 整个序列的目标身份。
    TrackingState tracking{TrackingState::kLost};
    double confidence{0};                       ///< 估计快照置信度。
    Timestamp valid_until_ns{0};                ///< 整个序列的有效期限。
    std::vector<TargetPredictionPoint> points;  ///< 当前状态及模型预测状态。
    bool lidar_assisted{false};  ///< 序列是否来自雷达辅助的视觉丢失保持。
  };
  /** @brief 由设备/操作手显式选择，分类器不推断大小符工作模式。 */
  enum class AutoAimMode : std::uint8_t {
    kVehicle,
    kOutpost,
    kSmallRune,
    kLargeRune
  };
  /// @brief 单帧自瞄输入快照，标定与同步由应用层提供。
  struct AutoAimInput {
    Image image;                              ///< 当前图像。
    CameraModel camera;                       ///< 对应相机标定。
    ObserverState observer;                   ///< 曝光时刻的姿态和云台反馈。
    AutoAimMode mode{AutoAimMode::kVehicle};  ///< 本帧需输出的目标类型。
    std::vector<DynamicObstacle> lidar_obstacles;
    ///< 可选雷达动态航迹，参考系须与 observer 相同；仅用于视觉丢失辅助。
  };
  /** @brief 云台输出语义；设备后端必须按此字段选择位置环或速度环。 */
  enum class AimControlMode : std::uint8_t { kPosition, kVelocity };
  /// @brief 云台跟随解算结果，不代表驱动已经执行。
  struct AimSolution {
    DataHeader header;                ///< 生成时刻，相对车体的云台角度。
    std::uint64_t track_id{0};        ///< 对应目标。
    double yaw_rad{0}, pitch_rad{0};  ///< 标定零位下的目标参考角，rad。
    Timestamp valid_until_ns{0};      ///< 解算有效期限。
    DataStatus status{DataStatus::kUnavailable};             ///< 有效性。
    AimControlMode control_mode{AimControlMode::kPosition};  ///< 执行模式。
    double yaw_rate_rps{0}, pitch_rate_rps{0};  ///< 速度模式的指令，rad/s。
    double flight_time_s{0};      ///< 弹丸预计飞行时间，s；0 表示未做弹道解算。
    bool fire_authorized{false};  ///< 当前云台对准与预测均满足发射条件。
  };
}  // namespace pure::core
```

### src/core/factory/abstract.hpp

[查看源文件](../../../src/core/factory/abstract.hpp)

```cpp
#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace pure::core {

/// @brief 产品生命周期；初始化由装配线程串行调用。
class IProduct {
public:
  /// @brief 释放产品资源。
  virtual ~IProduct() = default;

  /// @brief 初始化或重置产品；失败抛异常，不启动业务线程。
  virtual void init() = 0;

  /// @brief 频率，单位 Hz；算法返回建议调度频率，驱动返回实测输出频率。
  /// @note 算法返回 0 表示事件触发，驱动返回 0 表示尚无频率数据。
  virtual double getFreq() const noexcept = 0;
};

/// @brief 创建独立算法实例，所有权交给装配层。
class IFactory {
public:
  /// @brief 释放工厂配置。
  virtual ~IFactory() = default;

  /// @brief 创建非空产品；失败抛异常，调用方随后调用 init。
  virtual std::unique_ptr<IProduct> createProduct() const = 0;
};

/// @brief 保留产品类别的工厂接口。
/// @tparam Product 导航、自瞄或驱动产品基类。
template <typename Product>
class ITypedFactory : public IFactory {
public:
  using ProductType = Product;  ///< 允许创建的产品类别。
  /// @brief 创建类型明确的非空实例；失败抛异常。
  virtual std::unique_ptr<Product> createTypedProduct() const = 0;
  /// @brief 向通用装配层返回产品，拒绝空结果。
  std::unique_ptr<IProduct> createProduct() const final {
    auto product = createTypedProduct();
    if (!product) {
      throw std::runtime_error("factory returned an empty product");
    }
    return product;
  }
};

/// @brief 使用默认构造或注入的回调创建具体算法。
/// @tparam Product 非抽象的具体算法类。
/// @tparam Factory 导航或自瞄工厂接口。
template <typename Product, typename Factory>
class ConcreteFactory final : public Factory {
  static_assert(std::is_base_of_v<typename Factory::ProductType, Product>,
                "product does not belong to this factory family");
  static_assert(!std::is_abstract_v<Product>, "product must be concrete");

public:
  using Creator = std::function<std::unique_ptr<Product>()>;  ///< 构造回调。
  /// @brief 使用产品的默认构造函数。
  ConcreteFactory()
      : ConcreteFactory([] { return std::make_unique<Product>(); }) {
  }
  /// @brief 注入配置或依赖，捕获的数据须保持有效。
  /// @param creator 每次创建新实例的回调；空回调抛 invalid_argument。
  explicit ConcreteFactory(Creator creator) : creator_(std::move(creator)) {
    if (!creator_) {
      throw std::invalid_argument("factory creator is empty");
    }
  }
  /// @brief 创建具体类型实例，直接调用其算法接口；空结果抛 runtime_error。
  std::unique_ptr<Product> create() const {
    auto product = creator_();
    if (!product) {
      throw std::runtime_error("factory creator returned an empty product");
    }
    return product;
  }
  /// @brief 向类型化装配层返回未初始化的独立实例。
  std::unique_ptr<typename Factory::ProductType> createTypedProduct()
      const final {
    return create();
  }

private:
  Creator creator_;
};

}  // namespace pure::core
```

### src/core/factory/autoaim_factory.hpp

[查看源文件](../../../src/core/factory/autoaim_factory.hpp)

```cpp
#pragma once

#include "data/autoaim_ds.hpp"
#include "factory/abstract.hpp"

namespace pure::core {
  /// @brief 自瞄算法模块类别。
  enum class AutoAimModule : std::uint8_t { kDetector, kTracker, kSolver };
  /// @brief 自瞄产品公共接口，不负责相机采集或串口收发。
  class IAutoAimProduct : public IProduct {
  public:
    /// @brief 返回模块类别。
    virtual AutoAimModule module() const noexcept = 0;
  };
  /// @brief 自瞄工厂接口，只接受自瞄产品。
  class IAutoAimFactory : public ITypedFactory<IAutoAimProduct> {};
  /// @brief 使用具体算法或构造回调创建自瞄产品。
  /// @tparam Product 具体自瞄产品类。
  template <typename Product>
  using AutoAimFactory = ConcreteFactory<Product, IAutoAimFactory>;
  /// @brief 从图像中检测比赛目标，推理结果保留原图身份。
  class IDetector : public IAutoAimProduct {
  public:
    /// @brief 返回检测模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kDetector;
    }
    /// @brief 处理单帧图像；有效的空检测与推理失败必须区分。
    /// @param image 拥有数据且像素布局明确的输入。
    virtual DetectionFrame detect(const Image& image) = 0;
  };
  /// @brief 结合标定和同步姿态估计三维目标并保持跟踪身份。
  class ITracker : public IAutoAimProduct {
  public:
    /// @brief 返回跟踪模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kTracker;
    }
    /// @brief 更新三维估计；无观测时只能在有效期限内预测。
    /// @param input 原图、标定及曝光时刻的观察者状态。
    /// @param detections 与原图时间、会话、序号一致的检测。
    virtual TargetState track(const AutoAimInput& input,
                              const DetectionFrame& detections) = 0;
    /**
     * @brief 从最近 track 快照生成控制预测序列，不改变滤波/关联历史。
     * @param request 含控制时刻和后续采样网格的请求。
     * @return 依据该算法运动模型产生的序列；失效或过期时为空。
     * @note 与 track 不可并发；非法网格抛 invalid_argument。
     */
    virtual TargetPrediction predict(
        const TargetPredictionRequest& request) const = 0;
  };
  /// @brief 使用三维目标和观察者反馈解算云台角度或闭环角速度。
  class IAimSolver : public IAutoAimProduct {
  public:
    /// @brief 返回解算模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kSolver;
    }
    /// @brief 解算云台输出，过期目标或无效姿态返回无效结果。
    /// @param target 预测器提供的序列，首点必须为 now_ns；PID 读取首点。
    /// @param observer 当前观察者状态，包含坡面姿态。
    /// @param now_ns 当前单调时钟时间。
    /// @return 由 control_mode 指明执行语义的角度或角速度指令。
    virtual AimSolution solve(const TargetPrediction& target,
                              const ObserverState& observer,
                              Timestamp now_ns) = 0;
    /** @brief 返回本控制器需要的预测网格；默认只请求当前时刻。 */
    virtual TargetPredictionRequest predictionRequest(Timestamp now_ns) const {
      return {now_ns, 10000000, 1};
    }
  };
}  // namespace pure::core
```

### src/auto_aim/autoaim_common/detector.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/detector.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回检测模块内部参数路径，不依赖启动目录。
  /// @param algorithm
  /// 检测名称：color_detector、cuda（TensorRT）、onnxruntime、openvino。
  std::filesystem::path defaultDetectorConfigPath(
      const std::string& algorithm = "color_detector");

  /// @brief 按名称选择检测算法，由模块定位自己的内部参数。
  /// @param algorithm
  /// 检测名称：color_detector、cuda（TensorRT）、onnxruntime、openvino。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的检测工厂。
  /// @param config_path 检测算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactory(
      const std::filesystem::path& config_path = defaultDetectorConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/tracker.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回跟踪模块内部参数路径，不依赖启动目录。
  /// @param algorithm constant_velocity 或 vehicle_ekf。
  std::filesystem::path defaultTrackerConfigPath(
      const std::string& algorithm = "constant_velocity");

  /// @brief 按名称选择跟踪算法，由模块定位自己的内部参数。
  /// @param algorithm constant_velocity 或 vehicle_ekf。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的跟踪工厂。
  /// @param config_path 跟踪算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactory(
      const std::filesystem::path& config_path = defaultTrackerConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/solver.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/solver.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回解算模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的解算算法名称。
  std::filesystem::path defaultSolverConfigPath(
      const std::string& algorithm = "gimbal");

  /// @brief 按名称选择解算算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的解算算法名称。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的解算工厂。
  /// @param config_path 解算算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactory(
      const std::filesystem::path& config_path = defaultSolverConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp)

```cpp
#pragma once

#include <filesystem>
#include <functional>
#include <memory>

#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "factory/autoaim_factory.hpp"

namespace pure::app {

  /// @brief 后端取帧结果；暂时无数据与输入结束必须明确区分。
  enum class AutoAimInputStatus { kWaiting, kReady, kFinished };

  /// @brief 自瞄设备适配表，不要求后端继承应用层基类。
  /// @note next 有界返回；publish 按 control_mode 执行角度或角速度输出。
  /// 使用同一单调时钟；设备端须检查 status/valid_until_ns，失效时停止速度输出。
  struct AutoAimBackend {
    std::function<AutoAimInputStatus(core::AutoAimInput&)>
        next;  ///< 同步输入，包含图像、标定与同步观察者状态。
    std::function<void(const core::AimSolution&)> publish;  ///< 云台控制输出。
    std::function<void(const autoaim::ParallelTargets&)> publish_targets;
    ///< 可选四路诊断快照回调，在进程线程调用；调用结束后引用失效。
    /// 结构与 AutoAimInput 已扩展，设备动态库必须与本工程一同重新编译。
  };

  using CreateAutoAimBackend = AutoAimBackend* (*)(const char*);
  using DestroyAutoAimBackend = void (*)(AutoAimBackend*);
  using AutoAimBackendHandle =
      std::unique_ptr<AutoAimBackend, std::function<void(AutoAimBackend*)>>;

  /// @brief 载入后端并绑定销毁逻辑，后端释放后才卸载动态库。
  /// @param library_path 导出 pure_nav_create_autoaim_backend 与
  ///        pure_nav_destroy_autoaim_backend 的动态库。
  /// @param config_path 交给后端读取的自瞄配置。
  /// @return 持有设备适配表和动态库生命周期的句柄。
  /// @note 后端需使用相同编译器/C++ ABI 重编译；销毁函数不得抛异常。
  AutoAimBackendHandle loadAutoAimBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path);

}  // namespace pure::app
```

### src/auto_aim/autoaim_common/runtime/autoaim_config.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/runtime/autoaim_config.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

namespace pure::app {

  /** @brief 自瞄进程的算法选择与设备后端配置。 */
  struct AutoAimConfig {
    std::string detector_algorithm;        ///< 检测算法名。
    std::string predictor_algorithm;       ///< 跟踪算法名。
    std::string gimbal_algorithm;          ///< 解算算法名。
    bool parallel_special_targets{false};  ///< 旧配置缺省为单路，实战配置启用。
    std::string rune_detector_algorithm{
        "rune_onnxruntime"};        ///< 独立符检测后端。
    std::filesystem::path debug_snapshot;  ///< 空路径关闭诊断输出。
    std::filesystem::path backend;  ///< 相对配置文件解析的绝对路径，可为空。
  };

  /**
   * @brief 读取自瞄进程配置，供进程入口与 UI 校验器共用。
   * @param[in] path 进程 YAML 文件路径。
   * @return 算法名称与已解析的设备后端路径。
   * @throws std::invalid_argument 配置结构、版本或字段不合法。
   * @note 算法名与内部参数由对应工厂校验；此函数不加载设备动态库。
   */
  AutoAimConfig loadAutoAimConfig(const std::filesystem::path& path);

}  // namespace pure::app
```

### src/auto_aim/detector/color_detector.hpp

[查看源文件](../../../src/auto_aim/detector/color_detector.hpp)

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pure::autoaim::detector {

  /// @brief 颜色连通域检测参数。
  struct Options {
    std::array<double, 3> target_rgb{
        {0, 0, 255}
    };               ///< 目标 RGB，0-255。
    double tolerance{80};           ///< 颜色欧氏距离阈值，0-255*sqrt(3)。
    std::size_t min_area{16};       ///< 连通域最小像素数，用于滤除噪点。
    std::size_t max_detections{8};  ///< 最多输出检测数。
  };

  /// @brief 一个连通域的检测结果，坐标单位为像素。
  struct Detection {
    double x{0}, y{0};                ///< 外接框左上角。
    double width{0}, height{0};       ///< 外接框尺寸。
    double center_x{0}, center_y{0};  ///< 面积质心。
    double confidence{0};             ///< 框内前景占比，即紧凑度。
  };

  /// @brief 从 RGB 三通道像素分割颜色连通域。
  /// @param[in] rgb 连续 RGB 像素，每像素 3 字节，行跨度 stride_bytes。
  /// @param[in] width 图像宽，像素；height 图像高，像素。
  /// @param[in] stride_bytes 每行字节数，必须不小于 width*3。
  /// @param[in] options 已校验的检测参数。
  /// @return 按面积降序、面积不低于 min_area 的检测，最多 max_detections 个。
  std::vector<Detection> detect(const std::uint8_t* rgb, std::size_t width,
                                std::size_t height, std::size_t stride_bytes,
                                const Options& options);

}  // namespace pure::autoaim::detector
```

### src/auto_aim/predictor/constant_velocity.hpp

[查看源文件](../../../src/auto_aim/predictor/constant_velocity.hpp)

```cpp
#pragma once

#include <Eigen/Core>

namespace pure::autoaim::predictor {

  /// @brief 用针孔模型与目标已知尺寸恢复相机系三维位置。
  /// @param[in] fx,fy,cx,cy 相机内参，fx/fy 为正。
  /// @param[in] width_px,height_px 检测框宽高，像素。
  /// @param[in] u,v 检测框中心，像素。
  /// @param[in] target_width,target_height 目标实际宽高，m，为正。
  /// @param[out] point 相机系三维位置（光轴 +z、向右 +x、向下 +y）。
  /// @return 能否恢复有限正深度。
  bool triangulate(double fx, double fy, double cx, double cy, double width_px,
                   double height_px, double u, double v, double target_width,
                   double target_height, Eigen::Vector3d& point);

  /// @brief 六维恒速卡尔曼滤波器，状态为位置与速度。
  /// @note 位置与速度处于同一参考系；单目标单测线程使用，不承诺线程安全。
  class Filter {
  public:
    /// @brief 持有噪声参数，初始为未初始化状态。
    /// @param[in] process_noise 加速度过程噪声，m/s²。
    /// @param[in] measurement_noise 位置测量噪声，m。
    Filter(double process_noise, double measurement_noise);

    /// @brief 以观测位置重置滤波，速度置零，协方差取先验。
    void reset(const Eigen::Vector3d& position);

    /// @brief 按恒速模型外推 dt 秒；未初始化时不产生状态。
    void predict(double dt);

    /// @brief 用位置观测执行卡尔曼量测更新。
    void update(const Eigen::Vector3d& position);

    /**
     * @brief 用速度观测执行卡尔曼量测更新。
     * @param[in] velocity 同一参考系中的目标速度，m/s。
     * @param[in] variance 速度量测噪声方差，m²/s²，必须为有限正数。
     * @note 只用于视觉丢失时的雷达动态航迹辅助保持；视觉量测仍是主观测。
     */
    void updateVelocity(const Eigen::Vector3d& velocity, double variance);

    /// @brief 当前位置估计。
    Eigen::Vector3d position() const;

    /// @brief 当前速度估计。
    Eigen::Vector3d velocity() const;

    /// @brief 是否已初始化（完成过 reset 或首次观测）。
    bool initialized() const noexcept;

  private:
    double process_noise_;
    double measurement_noise_;
    bool initialized_{false};
    Eigen::Matrix<double, 6, 1> state_;
    Eigen::Matrix<double, 6, 6> covariance_;
  };

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/predictor/vehicle_ekf.hpp

[查看源文件](../../../src/auto_aim/predictor/vehicle_ekf.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <vector>

namespace pure::autoaim::predictor {

  using VehicleVector = Eigen::Matrix<double, 11, 1>;       ///< 11 维整车状态。
  using VehicleCovariance = Eigen::Matrix<double, 11, 11>;  ///< 状态协方差。

  /** @brief 已变换至固定参考系的单块装甲板量测，不包含虚构遮挡面。 */
  struct ArmorObservation {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 板中心位置，m。
    double yaw_rad{0};     ///< 板指向车心的水平法向，rad，允许跨越 +-pi。
    double confidence{1};  ///< [0,1]，仅用于首次选车和输出面选择。
    int class_id{-1}, color_id{-1};  ///< 车辆类别及颜色，-1 代表未知。
  };

  /** @brief 整车 EKF 的噪声、几何先验、关联与就绪门限。 */
  struct VehicleEkfOptions {
    double initial_radius_m{0.25};        ///< 两组半径初值，m。
    double initial_radius_std_m{0.08};    ///< 半径先验标准差，m。
    double initial_height_std_m{0.08};    ///< 高度差先验标准差，m。
    double acceleration_std{3};           ///< 平移白噪声加速度谱幅，m/s^(3/2)。
    double angular_acceleration_std{10};  ///< 角加速度谱幅，rad/s^(3/2)。
    double geometry_process_std{0.0005};  ///< 几何随机游走谱幅，m/sqrt(s)。
    double position_std_m{0.03};          ///< 各轴位置量测标准差，m。
    double yaw_std_rad{0.08};             ///< 法向 yaw 量测标准差，rad。
    double gate_distance_m{0.7};          ///< 位置残差硬门限，m。
    double gate_yaw_rad{0.9};             ///< yaw 残差硬门限，rad，小于 pi/2。
    double gate_mahalanobis_sq{18.47};    ///< 四维创新马氏距离平方门限。
    double min_radius_m{0.08}, max_radius_m{0.5};  ///< 两组半径允许范围，m。
    double max_height_difference_m{0.25};          ///< 高度差绝对值上限，m。
    double radius_ready_std_m{0.025};              ///< 半径就绪标准差上限，m。
    double height_ready_std_m{0.025};            ///< 高度差就绪标准差上限，m。
    std::uint64_t min_geometry_observations{5};  ///< 每组最少有效量测数。
  };

  /**
   * @brief 11 维整车 EKF：运动预测、四面一对一关联及几何协方差。
   * @note 状态为 [cx,vx,cy,vy,z_A,vz,theta,omega,r_A,r_B,delta_h]。
   * 面 i 的内向法向为 theta+i*pi/2；偶数面用 r_A/z_A，奇数面用
   * r_B/z_A+delta_h。参考系必须连续、重力对齐；仅支持直立四板刚体。
   * 调用线程独占；无输入缓存和时钟，时间与来源校验由接入层负责。
   */
  class VehicleEkf {
  public:
    /** @brief 校验配置并构造未初始化滤波器；非法配置抛 invalid_argument。 */
    explicit VehicleEkf(VehicleEkfOptions options = {});

    /** @brief 清空状态、关联身份及观测计数；配置保持不变。 */
    void clear();

    /**
     * @brief 以真实观测建立面 0，保留半径与车心的先验相关性。
     * @note 本次量测已被使用，不得在同一帧再次 update 同一观测。
     * @throws std::invalid_argument 量测非有限或置信度不在 [0,1]。
     */
    void initialize(const ArmorObservation& observation);

    /**
     * @brief 按恒速/恒角速度预测一次，清空本帧观测位图。
     * @param dt 非负有限秒数；接入层应在丢失超期后重新初始化。
     * @throws std::logic_error 未初始化。
     */
    void predict(double dt);

    /**
     * @brief 基于同一先验全局关联，再逐量测更新；每面最多接受一个观测。
     * @param observations 同一时刻真实观测，最多 16 个；坏值或其他类别被忽略。
     * @return 各观测匹配的面索引，未匹配或更新被拒为 -1。
     * @note 不推进时间，角度残差归一化到 [-pi,pi)。Joseph 形式更新协方差；
     * 导致非物理半径/高度的量测不提交，不靠裁剪伪造低不确定度。
     */
    std::vector<int> update(const std::vector<ArmorObservation>& observations);

    /** @brief 是否已用真实量测完成初始化。 */
    bool initialized() const noexcept;
    /** @brief 当前状态只读引用；直到下一次修改有效。 */
    const VehicleVector& state() const noexcept;
    /** @brief 完整状态协方差只读引用，与 state 同序。 */
    const VehicleCovariance& covariance() const noexcept;
    /** @brief 由状态生成某个面的 [x,y,z,内向 yaw]；索引必须为 0..3。 */
    Eigen::Vector4d armor(int face) const;
    /** @brief 由状态生成某个面的线速度，包含旋转分量，m/s。 */
    Eigen::Vector3d armorVelocity(int face) const;
    /** @brief 某个面 [x,y,z,yaw] 的协方差 H*P*H^T。 */
    Eigen::Matrix4d armorCovariance(int face) const;
    /** @brief 累计 A/B 两组有效观测数，不因短时遮挡清零。 */
    const std::array<std::uint64_t, 2>& observationCounts() const noexcept;
    /** @brief [r_A,r_B,delta_h] 是否满足标准差与真实观测次数门限。 */
    std::array<bool, 3> geometryReady() const;
    /** @brief 本帧真实接受观测的面位图。 */
    std::uint8_t observedFaceMask() const noexcept;
    /** @brief 最近更新中置信度最高的已匹配面；预测时保留上一面。 */
    int selectedFace() const noexcept;

  private:
    using MeasurementJacobian = Eigen::Matrix<double, 4, 11>;
    MeasurementJacobian jacobian(int face) const;
    bool correct(const ArmorObservation& observation, int face);
    bool physical(const VehicleVector& state) const;
    Eigen::Matrix4d measurementCovariance() const;

    VehicleEkfOptions options_;
    VehicleVector state_{VehicleVector::Zero()};
    VehicleCovariance covariance_{VehicleCovariance::Zero()};
    bool initialized_{false};
    int class_id_{-1}, color_id_{-1}, selected_face_{0};
    std::uint8_t observed_mask_{0};
    std::array<std::uint64_t, 2> observation_counts_{};
  };

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/predictor/armor_pose.hpp

[查看源文件](../../../src/auto_aim/predictor/armor_pose.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <optional>
#include <vector>

namespace pure::autoaim::predictor {

  /** @brief 四点平面 PnP 的相机系结果，不含滤波和参考系变换。 */
  struct ArmorPose {
    Eigen::Vector3d position{
        Eigen::Vector3d::Zero()};  ///< 光轴 +z 的相机系，m。
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
    ///< 板坐标到相机坐标的旋转；板 +x 向右、+y 向下、+z 指向车内。
    double reprojection_rmse_px{0};  ///< 四角点欧氏重投影误差的 RMS，px。
  };

  /**
   * @brief 用四角点及真实板宽高估计位姿，选择正深度的最小误差 IPPE 解。
   * @param corners 原图 [左上,左下,右下,右上]，单位 px；必须为有限凸四边形。
   * @param intrinsics 针孔内参，fx/fy 为正，末行为 [0,0,1]。
   * @param distortion OpenCV 畸变系数，空或长度 4/5/8/12/14。
   * @param size_m 装甲板宽高，单位 m，均为正。
   * @param max_reprojection_error_px 最大允许 RMS，正有限数。
   * @return 最佳位姿；标定、点序、深度或误差不合法时返回 nullopt。
   * @note 不使用外接框替代角点。平面姿态存在二义性，最小重投影误差不保证
   * 真实朝向；下游还须结合连续帧与朝向创新门限拒绝跳解。
   */
  std::optional<ArmorPose> estimateArmorPose(
      const std::array<Eigen::Vector2d, 4>& corners,
      const Eigen::Matrix3d& intrinsics, const std::vector<double>& distortion,
      const std::array<double, 2>& size_m, double max_reprojection_error_px);

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/gimbal/gimbal_solver.hpp

[查看源文件](../../../src/auto_aim/gimbal/gimbal_solver.hpp)

```cpp
#pragma once

#include <Eigen/Core>

namespace pure::autoaim::gimbal {

  /// @brief 由云台原点到目标的向量解算跟随角度。
  /// @param[in] delta 目标相对云台原点的位置，m。
  /// @param[out] yaw_rad 绕 +z 的偏航角，rad。
  /// @param[out] pitch_rad 绕 +y 的俯仰角，向上为正，rad。
  /// @return 水平距离为零或角度非有限时返回 false。
  bool solve(const Eigen::Vector3d& delta, double& yaw_rad, double& pitch_rad);

}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/gimbal/ballistics.hpp

[查看源文件](../../../src/auto_aim/gimbal/ballistics.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <vector>

namespace pure::autoaim::gimbal {
  /// @brief 某时刻在发射参考系中的目标位置样本。
  struct BallisticSample {
    double time_s{0};  ///< 相对解算起点的时刻，s。
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 目标位置，m。
  };

  /// @brief 无空气阻力弹道模型参数。
  struct BallisticOptions {
    double initial_speed_mps{25.0};  ///< 弹丸离开枪口时的速度，m/s。
    double gravity_mps2{9.80665};    ///< 重力加速度，m/s²。
    double launch_latency_s{0.0};    ///< 解算时刻到实际发射的延迟，s。
    double max_flight_time_s{1.0};   ///< 最大允许飞行时间，s。
    double search_step_s{0.002};     ///< 飞行时间扫描步长，s。
  };

  /// @brief 弹道拦截结果；角度约定与 gimbal::solve 一致。
  struct BallisticSolution {
    bool valid{false};                ///< 是否求到有效低弹道解。
    double yaw_rad{0}, pitch_rad{0};  ///< 发射方向，rad。
    double flight_time_s{0};          ///< 发射到命中的飞行时间，s。
    Eigen::Vector3d aim_position{Eigen::Vector3d::Zero()};
    ///< 命中时刻目标相对枪口的位置，m。
  };

  /**
   * @brief 求无阻力弹道的低弧拦截解。
   * @param[in] samples 按时间递增的目标位置样本；位置在包含重力的同一参考系。
   * @param[in] gravity 该参考系中的重力加速度向量，m/s²。
   * @param[in] options 初速、延迟、扫描范围。
   * @return 求到首个满足 p_target(t_launch+T) = 0.5 g T² + v₀ T d 的 T。
   * @note 目标样本必须覆盖 t_launch 到 t_launch+T；不外推缺失样本。无解、
   *       目标样本不足、枪口与目标重合或方向退化时 valid=false。
   */
  BallisticSolution solve(const std::vector<BallisticSample>& samples,
                          const Eigen::Vector3d& gravity,
                          const BallisticOptions& options);
}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/gimbal/pid_controller.hpp

[查看源文件](../../../src/auto_aim/gimbal/pid_controller.hpp)

```cpp
#pragma once

namespace pure::autoaim::gimbal {
  /** @brief 单轴角度 PID 的参数，输出为设备速度环的角速度指令。 */
  struct PidOptions {
    double kp{8};                  ///< 角度比例增益，1/s。
    double ki{1};                  ///< 角度积分增益，1/s²。
    double kd{0.1};                ///< 角速度误差增益，无量纲。
    double integral_limit_rps{1};  ///< 积分项幅值限制，rad/s。
  };

  /** @brief 单轴 PID，含参考速度前馈及条件积分抗饱和，实例非线程安全。 */
  class PidController {
  public:
    /** @brief 构造控制器；参数由接入层校验。 */
    explicit PidController(PidOptions options);
    /** @brief 清除积分，换目标或输入失效后调用。 */
    void reset();
    /**
     * @brief 计算有界角速度；微分项使用反馈速度，避免目标角阶跃微分冲击。
     * @param[in] error 最短路径角度误差，rad，由调用者处理 yaw 环绕。
     * @param[in] reference_rate 目标角速度，rad/s。
     * @param[in] measured_rate 当前角速度，rad/s。
     * @param[in] dt_s 实际采样间隔，s，须为正且有限。
     * @param[in] max_rate_rps 指令幅值上限，rad/s，须为正且有限。
     * @return 角速度指令，rad/s；参数或计算非有限时重置并返回 NaN。
     */
    double step(double error, double reference_rate, double measured_rate,
                double dt_s, double max_rate_rps);

  private:
    PidOptions options_;
    double integral_rps_{0};
  };
}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/gimbal/mpc_controller.hpp

[查看源文件](../../../src/auto_aim/gimbal/mpc_controller.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <vector>

namespace pure::autoaim::gimbal {
  /** @brief 单轴云台速度环一阶响应模型的有限时域 MPC 参数。 */
  struct MpcOptions {
    int horizon{20};               ///< 预测步数，[2,80]。
    int iterations{300};           ///< 盒约束坐标下降迭代上限，[1,2000]。
    double step_s{0.01};           ///< 模型步长，s。
    double response_time_s{0.04};  ///< 设备速度环时间常数，s，需实测标定。
    double angle_weight{100};      ///< 角度跟踪误差权重。
    double rate_weight{1};         ///< 角速度跟踪误差权重。
    double effort_weight{0.05};    ///< 指令幅值权重，须大于零以保证严格凸。
    double slew_weight{0.2};       ///< 相邻指令差的软惩罚，非加速度硬约束。
    double terminal_weight{3};     ///< 终端跟踪权重倍数。
    double tolerance{1e-5};        ///< 对角缩放投影梯度残差阈值，rad/s。
  };

  /** @brief 预测时刻的参考，角度须相对当前角连续展开。 */
  struct AxisReference {
    double angle_rad{0};  ///< 相对当前反馈角的角度，rad。
    double rate_rps{0};   ///< 目标角速度，rad/s。
  };

  /** @brief 优化结果；不收敛或数值异常时 valid=false、rate_rps=0。 */
  struct MpcResult {
    bool valid{false};
    double rate_rps{0};
    double residual{0};  ///< 对角缩放投影梯度的无穷范数。
  };

  /**
   * @brief 以有界角速度为输入，预测角度与实际速度的单轴 MPC。
   * @note 无 core/设备依赖，实例独占状态且非线程安全。
   */
  class MpcController {
  public:
    /** @brief 构造并预计算凸 QP；非法参数抛出 std::invalid_argument。 */
    explicit MpcController(MpcOptions options);
    /** @brief 清除热启动和前次指令。 */
    void reset();
    /**
     * @brief 求解固定时域 QP，输入限幅在优化中施加。
     * @param[in] measured_rate 当前速度反馈，rad/s。
     * @param[in] reference 后续 horizon 个预测时刻（不含当前）的参考。
     * @param[in] max_rate_rps 速度指令绝对值上限，rad/s。
     * @return 首步速度指令及收敛状态；失败时重置热启动。
     */
    MpcResult step(double measured_rate,
                   const std::vector<AxisReference>& reference,
                   double max_rate_rps);

  private:
    MpcOptions options_;
    Eigen::Matrix2d transition_;
    Eigen::MatrixXd angles_, rates_, hessian_;
    Eigen::VectorXd free_angles_, free_rates_, warm_;
    double previous_rate_{0};
  };
}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/autoaim_common/solver/controller_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/solver/controller_product.hpp)

```cpp
#pragma once

#include <array>
#include <memory>

#include "autoaim_common/solver/product.hpp"
#include "gimbal/mpc_controller.hpp"
#include "gimbal/pid_controller.hpp"

namespace pure::autoaim::detail {
  /**
   * @brief 双轴云台闭环产品，复用几何瞄准并输出显式速度模式指令。
   * @note 单线程调用；init、输入失效、目标/会话切换及长间隔会清除历史。
   */
  class GimbalController final : public core::IAimSolver {
  public:
    /** @brief 由工厂校验的参数，轴数组顺序为 yaw、pitch。 */
    struct Options {
      GimbalSolver::Options geometry;
      bool use_mpc{false};
      std::array<double, 2> max_rate_rps{6, 4};  ///< 速度指令幅值，rad/s。
      double max_feedback_age_s{0.1};            ///< 输入及反馈最大年龄，s。
      double reset_interval_s{0.1};              ///< 控制长间隔重置阈值，s。
      std::array<gimbal::PidOptions, 2> pid;
      gimbal::MpcOptions mpc;
    };

    /** @brief 构造独立控制实例；参数由工厂校验。 */
    explicit GimbalController(Options options);
    /** @brief 清除 PID 积分、MPC 热启动及消息身份。 */
    void init() override;
    /** @brief 返回建议调用频率，Hz；进程仍按输入帧调度。 */
    double getFreq() const noexcept override;
    /** @brief PID 请求一个当前点，MPC 请求 horizon+1 个等间隔状态点。 */
    core::TargetPredictionRequest predictionRequest(
        core::Timestamp now_ns) const override;
    /**
     * @brief 使用同步云台反馈进行闭环控制，无效输入返回无效零速。
     * @note yaw 取最短旋转方向；pitch 使用非周期误差。使用当前 base 位姿
     * 变换预测序列，不包含底盘未来运动、弹道或电机电流环。
     * @param[in] target 同一参考系中有限且未过期的目标。
     * @param[in] observer 含 base 位姿和曝光时刻同步的 kBase 云台反馈。
     * @param[in] now_ns 当前单调时钟，ns，重复或倒退时间使输出失效。
     * @return yaw/pitch 为当前瞄准角参考，速度字段为实际控制指令。
     */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
    std::array<gimbal::PidController, 2> pid_;
    std::array<std::unique_ptr<gimbal::MpcController>, 2> mpc_;
    bool active_{false};
    core::Timestamp previous_ns_{0};
    std::uint64_t track_id_{0}, target_session_{0}, observer_session_{0},
        gimbal_session_{0};
    core::Frame frame_{core::Frame::kUnknown};
  };
}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/detector/neural_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/detector/neural_product.hpp)

```cpp
#pragma once

#include <memory>
#include <string>

#include "detector/armor_network.hpp"
#include "factory/autoaim_factory.hpp"

namespace pure::autoaim::detail {

  /** @brief 神经网络检测产品公共生命周期与 core 数据转换。
   * @note 实例由调度线程串行调用；init 失败抛异常，detect 失败返回 kInvalid。
   */
  class NeuralDetector : public core::IDetector {
  public:
    /** @brief 工厂持有的只读配置快照。 */
    struct Options {
      detector::NetworkOptions network;  ///< 模型、设备和后处理参数。
      double frequency_hz{60};           ///< 建议调度频率，Hz。
    };
    /** @brief SDK 工厂，调用时才初始化设备与模型。 */
    using EngineCreator = std::unique_ptr<detector::InferenceEngine> (*)(
        const detector::NetworkOptions&);

    /** @brief 加载或重新加载模型；失败清除旧会话并抛异常。 */
    void init() final;
    /** @brief 返回配置的建议频率，Hz。 */
    double getFreq() const noexcept final;
    /** @brief 同步检测当前帧，保留图像头；未初始化或失败返回 kInvalid。 */
    core::DetectionFrame detect(const core::Image& image) final;
    /** @brief 最近一次初始化/检测失败原因；成功检测后清空。 */
    const std::string& lastError() const noexcept;

  protected:
    /** @brief 保存参数及引擎工厂，不加载模型；非法参数抛 invalid_argument。 */
    NeuralDetector(Options options, EngineCreator creator);

  private:
    Options options_;
    EngineCreator creator_;
    std::unique_ptr<detector::InferenceEngine> engine_;
    std::string last_error_;
  };

  /** @brief NVIDIA 机载设备的 TensorRT/CUDA IDetector 实例。 */
  class CudaDetector final : public NeuralDetector {
  public:
    /** @brief 保存 TensorRT engine 配置；调用 init 时分配 CUDA 资源。 */
    explicit CudaDetector(Options options);
  };

  /** @brief 通用 CPU 机载设备的 ONNX Runtime IDetector 实例。 */
  class OnnxRuntimeDetector final : public NeuralDetector {
  public:
    /** @brief 保存 ONNX 配置；调用 init 时建立优化推理会话。 */
    explicit OnnxRuntimeDetector(Options options);
  };

  /** @brief Intel CPU/GPU 等 OpenVINO 支持设备的 IDetector 实例。 */
  class OpenVinoDetector final : public NeuralDetector {
  public:
    /** @brief 保存 ONNX/IR 配置；调用 init 时在指定设备编译模型。 */
    explicit OpenVinoDetector(Options options);
  };

}  // namespace pure::autoaim::detail
```

### src/auto_aim/detector/armor_network.hpp

[查看源文件](../../../src/auto_aim/detector/armor_network.hpp)

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace pure::autoaim::detector {

  /** @brief RobotPilots 装甲板网络输出契约，不适用于普通 YOLO 检测模型。 */
  enum class ArmorModel {
    kRobotPilotsV5,
    kRobotPilotsV8,
    kRobotPilotsRuneV8  ///< 独立五关键点符模型 [1,18,N]。
  };

  /** @brief 三个推理后端共用的模型与后处理配置。 */
  struct NetworkOptions {
    std::filesystem::path
        model_path;  ///< ONNX、OpenVINO IR 或 TensorRT engine。
    ArmorModel model{ArmorModel::kRobotPilotsV8};  ///< V8 为 [1,21,N]。
    int input_width{640}, input_height{480};  ///< 固定 NCHW 输入，batch=1。
    double input_scale{1.0 / 255.0};   ///< RGB 像素乘数，须与导出模型一致。
    double confidence_threshold{0.5};  ///< (0,1)。
    double keypoint_threshold{0.5};    ///< 符模型五点均须达到此置信度。
    double rune_nms_distance_px{30};   ///< 原图符叶中心距离抑制门限。
    double nms_threshold{0.2};         ///< IoU 阈值，(0,1]。
    std::size_t max_detections{32};    ///< NMS 后输出上限。
    int target_color{-1};  ///< -1 保留蓝红白；0 蓝、1 红、2 白；紫色始终丢弃。
    std::string device{"CPU"};  ///< OpenVINO 设备；TensorRT 使用 device_id。
    int device_id{0};           ///< CUDA 设备编号。
    int num_threads{1};         ///< ONNX Runtime CPU intra-op 线程数。
  };

  /** @brief 连续的单精度张量；引擎负责转换 FP16 输入输出。 */
  struct Tensor {
    std::vector<std::int64_t> shape;  ///< 按模型端口定义的维度。
    std::vector<float> values;        ///< 拥有数据，不借用 SDK 请求缓冲。
  };

  /** @brief 非拥有图像视图，调用期间像素必须有效。 */
  struct ImageView {
    const std::uint8_t* data{nullptr};  ///< 图像首地址。
    int width{0}, height{0};            ///< 像素尺寸。
    std::size_t stride{0};              ///< 行跨度，字节。
    int channels{3};                    ///< 1 为灰度，3 为 RGB 或 BGR。
    bool bgr{false};                    ///< 三通道时是否需要 BGR → RGB。
  };

  /** @brief 同一帧预处理结果及坐标还原参数。 */
  struct NetworkInput {
    Tensor tensor;           ///< RGB、NCHW、float、乘 input_scale。
    double scale{1};         ///< 等比例缩放系数。
    int pad_x{0}, pad_y{0};  ///< 居中填充偏移，像素。
    int origin_width{0}, origin_height{0};  ///< 原图尺寸，像素。
  };

  /** @brief 解码后的目标；装甲板 LT/LB/RB/RT，符 top/left/R/right/bottom。 */
  struct ArmorDetection {
    std::array<std::array<double, 2>, 5> points{};  ///< 原图像素坐标。
    std::size_t point_count{4};                     ///< 装甲板 4 点；符 5 点。
    double confidence{0};                           ///< [0,1]。
    int class_id{-1}, color_id{-1};                 ///< 上游类别与颜色编号。
  };

  /** @brief 校验数值配置；不读取模型、不初始化设备，失败抛 invalid_argument。
   */
  void validate(const NetworkOptions& options);

  /** @brief 计算张量元素数，拒绝非正维度及乘法溢出。 */
  std::size_t elementCount(const std::vector<std::int64_t>& shape);

  /** @brief 检查输入是否匹配配置；负维度作为动态维度，失败抛异常。 */
  void validateInputShape(const std::vector<std::int64_t>& shape,
                          const NetworkOptions& options);

  /** @brief 校验 batch=1 的 V5 [1,N,22] / V8 [1,21,N] 输出。 */
  void validateOutputShape(const std::vector<std::int64_t>& shape,
                           ArmorModel model);

  /** @brief RGB 转换、双线性缩放、居中填充 124 与 NCHW 像素缩放。
   * @pre options 已经 validate 校验；ImageView 数据长度由调用者检查。
   */
  NetworkInput preprocess(const ImageView& image,
                          const NetworkOptions& options);

  /** @brief 按 RobotPilots 契约解码、还原四角点并执行跨类别 NMS。
   * @pre options 已经 validate 校验。
   * @throws std::invalid_argument 输出张量形状或缓冲长度错误。
   * @note 不包含上游的白色装甲板历史关联策略；按 target_color 静态筛选。
   */
  std::vector<ArmorDetection> postprocess(const Tensor& output,
                                          const NetworkInput& input,
                                          const NetworkOptions& options);

  /** @brief IEEE 754 binary16 转 float，保留无穷与 NaN。 */
  float halfToFloat(std::uint16_t value) noexcept;

  /** @brief float 转 binary16，按最近值、偶数舍入。 */
  std::uint16_t floatToHalf(float value) noexcept;

  /** @brief 独占同步推理会话；实例不得并发调用，输入输出均为自有缓冲。 */
  class InferenceEngine {
  public:
    virtual ~InferenceEngine() = default;
    /** @brief 执行 batch=1 推理；失败抛异常，不返回伪造空检测。 */
    virtual Tensor infer(const Tensor& input) = 0;
  };

  /** @brief 创建 TensorRT 10+ 会话与 CUDA 缓冲；不可用或初始化失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeTensorRtEngine(
      const NetworkOptions& options);
  /** @brief 创建 ONNX Runtime CPU 会话并启用图优化；失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeOnnxRuntimeEngine(
      const NetworkOptions& options);
  /** @brief 在配置设备上编译 OpenVINO 模型并创建同步请求；失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeOpenVinoEngine(
      const NetworkOptions& options);

}  // namespace pure::autoaim::detector
```

### src/auto_aim/autoaim_common/tracker/product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/product.hpp)

```cpp
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "factory/autoaim_factory.hpp"
#include "predictor/constant_velocity.hpp"

namespace pure::autoaim::detail {

  /** @brief 恒速卡尔曼跟踪产品，包装 predictor 目录的滤波与三角化内核。 */
  class ConstantVelocityTracker final : public core::ITracker {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 2> target_size_m{0.135, 0.055};  ///< 目标宽高 m。
      double frequency_hz{30};                            ///< 建议调度频率。
      double max_prediction_s{0.3};    ///< 无观测最长预测时长。
      double process_noise{5.0};       ///< 加速度过程噪声，m/s²。
      double measurement_noise{0.05};  ///< 位置测量噪声，m。
      double gate_distance_m{1.0};     ///< 关联门限，m。
      double min_confidence{0.3};      ///< 采用检测的最低置信度。
      bool lidar_assist{false};        ///< 视觉丢失时启用雷达动态航迹辅助。
      double lidar_max_age_s{0.3};     ///< 雷达快照最大年龄，s。
      double lidar_association_gate_m{1.0};  ///< 与视觉航迹的关联门限，m。
      double lidar_velocity_noise_mps{0.3};  ///< 雷达速度伪量测标准差，m/s。
      double lidar_max_hold_s{1.2};  ///< 视觉丢失后最长辅助保持时间，s。
    };

    /** @brief 使用已校验的参数构造滤波器。 */
    explicit ConstantVelocityTracker(Options options);

    /** @brief 重置滤波器、跟踪身份与观测时间。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 更新目标估计；必须先初始化，输入时间使用单调时钟。 */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    /** @brief 将相机系点变换到观察者消息头参考系，单位 m。 */
    std::optional<core::Vec3d> toReference(const core::AutoAimInput& input,
                                           const core::Vec3d& point) const;

    Options options_;
    bool initialized_{false};
    std::uint64_t track_id_{0};
    std::optional<core::Timestamp> last_now_ns_;
    std::optional<core::Timestamp> last_obs_ns_;
    predictor::Filter filter_;
  };

}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/tracker/prediction.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/prediction.hpp)

```cpp
#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "data/autoaim_ds.hpp"

namespace pure::autoaim::detail {
  /**
   * @brief 以预测器专属采样函数构造公共序列，统一网格、期限和数值检查。
   * @param state 最近一次 track 快照，包括无效快照。
   * @param request 有界的绝对时间采样网格，不能早于估计快照。
   * @param sample 接受距估计时刻的秒数，返回该算法的真实模型预测点。
   * @return 保留估计来源的序列；到期限截断，模型数值异常使全序列失效。
   */
  template <typename Sample>
  core::TargetPrediction buildPrediction(
      const core::TargetState& state,
      const core::TargetPredictionRequest& request, Sample sample) {
    if (request.start_ns < 0 || request.step_ns <= 0 || request.count == 0
        || request.count > 201 || request.step_ns > 2000000000LL
        || static_cast<core::Timestamp>(request.count - 1)
               > 2000000000LL / request.step_ns) {
      throw std::invalid_argument("invalid target prediction grid");
    }
    const auto span = static_cast<core::Timestamp>(request.count - 1)
                    * request.step_ns;
    if (request.start_ns > std::numeric_limits<core::Timestamp>::max() - span) {
      throw std::invalid_argument("target prediction time overflows");
    }
    core::TargetPrediction result;
    result.header = state.header;
    result.track_id = state.track_id;
    result.tracking = state.tracking;
    result.confidence = state.confidence;
    result.valid_until_ns = state.valid_until_ns;
    result.lidar_assisted = state.lidar_assisted;
    if (state.header.stamp_ns < 0 || state.header.frame == core::Frame::kUnknown
        || request.start_ns < state.header.stamp_ns
        || request.start_ns >= state.valid_until_ns
        || (state.tracking != core::TrackingState::kTracking
            && state.tracking != core::TrackingState::kPredicting)) {
      return result;
    }
    result.points.reserve(request.count);
    for (std::size_t i = 0; i < request.count; ++i) {
      const core::Timestamp stamp =
          request.start_ns + static_cast<core::Timestamp>(i) * request.step_ns;
      if (stamp > state.valid_until_ns) {
        break;
      }
      auto point = sample(static_cast<double>(stamp - state.header.stamp_ns)
                          * 1e-9);
      point.stamp_ns = stamp;
      if (!point.pose.position.allFinite() || !point.velocity.allFinite()
          || !point.pose.orientation.coeffs().allFinite()
          || std::abs(point.pose.orientation.norm() - 1) > 1e-6) {
        result.points.clear();
        result.tracking = core::TrackingState::kLost;
        return result;
      }
      result.points.push_back(std::move(point));
    }
    return result;
  }
}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/tracker/special_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/special_product.hpp)

```cpp
#pragma once

#include <optional>

#include "factory/autoaim_factory.hpp"
#include "predictor/outpost.hpp"
#include "predictor/rune_motion.hpp"

namespace pure::autoaim::detail {
  /** @brief 专用固定目标预测器；不与四板整车共享轨迹或滤波状态。 */
  class SpecialTracker final : public core::ITracker {
  public:
    /** @brief 独立产品模式，由工厂固定，不根据检测类别猜测大小符。 */
    enum class Kind { kOutpost, kSmallRune, kLargeRune };
    /** @brief 相机几何、生命周期与算法参数，长度单位 m、时间单位 s。 */
    struct Options {
      Kind kind{Kind::kOutpost};
      double frequency_hz{100}, max_prediction_s{0.25};
      double min_confidence{0.5}, max_reprojection_error_px{5};
      double prediction_horizon_s{0.1};
      std::uint64_t min_tracking_frames{5};
      std::array<double, 2> armor_size_m{0.135, 0.055};  ///< 前哨板尺寸。
      double rune_radius_m{0.7}, rune_half_width_m{0.15},
          rune_half_height_m{0.15};
      double center_gate_m{0.5},
          radius_gate_m{0.2};  ///< 符心和半径量测门限，m。
      predictor::OutpostOptions outpost;
      predictor::RuneMotionOptions motion;
    };
    /** @brief 保存并校验快照；不访问模型或设备。 */
    explicit SpecialTracker(Options options);
    /** @brief 清空本实例状态。 */
    void init() override;
    /** @brief 返回建议处理频率，Hz，不创建线程。 */
    double getFreq() const noexcept override;
    /**
     * @brief 同帧检测、标定和同步观察者更新专用目标。
     * @note 须使用 kMap/kOdom 连续参考系。重复、乱序或无效快照返回 lost
     * 且不污染历史；来源变化/超期重新建轨。颜色白板不用于首次建前哨轨。
     * 符只接受 DetectionKind::kRune 的未击打类 0，激活类 1/2 不参与瞄准。
     * TargetState.pose 为当前靶位，扩展字段提供非线性未来位置。
     */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    void clear();
    bool updateOutpost(const core::AutoAimInput& input,
                       const core::DetectionFrame& detections);
    bool updateRune(const core::AutoAimInput& input,
                    const core::DetectionFrame& detections);
    core::TargetState output(const core::AutoAimInput& input,
                             bool accepted) const;
    Options options_;
    predictor::OutpostFilter outpost_;
    predictor::RuneMotion motion_;
    bool initialized_{false};
    std::uint64_t id_{0}, accepted_frames_{0};
    std::optional<core::Timestamp> last_stamp_, last_observation_;
    core::DataHeader image_source_, observer_source_;
    core::Vec3d center_{core::Vec3d::Zero()}, normal_{core::Vec3d::UnitX()};
    double confidence_{0};
  };
}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/runtime/parallel_predictors.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/runtime/parallel_predictors.hpp)

```cpp
#pragma once

#include <array>
#include <memory>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {
  /** @brief 同一输入快照的整车、前哨站、小符、大符四路结果。 */
  struct ParallelTargets {
    std::array<core::TargetState, 4>
        targets;  ///< 下标对应 AutoAimMode；非零轨迹号高两位编码模式。
    core::DetectionFrame
        rune_detections;  ///< 独立符模型输出，可用于日志和调试。
    /** @brief 返回显式模式对应结果；非法模式抛 invalid_argument。 */
    const core::TargetState& selected(core::AutoAimMode mode) const;
  };
  /**
   * @brief 四路专用预测器运行器；装甲板检测复用，符检测为独立实例。
   * @note process 不可重入。每个产品由一个任务独占，异步任务全部 join
   * 后返回；输入快照只读且不跨帧积压。init 才访问符模型/推理设备。
   */
  class ParallelPredictors {
  public:
    /** @brief 构造并校验工厂，算法名称错误抛 invalid_argument。 */
    ParallelPredictors(const std::string& vehicle_algorithm,
                       const std::string& rune_detector_algorithm);
    /** @brief 注入独立产品，供设备适配与无 SDK 合同测试；类型不符抛异常。 */
    ParallelPredictors(
        std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers,
        std::unique_ptr<core::IAutoAimProduct> rune_detector);
    /** @brief 初始化四路预测器和专用符检测；失败显式抛异常。 */
    void init();
    /** @brief 同帧更新所有目标，无论当前输出模式为何。 */
    ParallelTargets process(const core::AutoAimInput& input,
                            const core::DetectionFrame& armor_detections);
    /** @brief 对选定模式只读生成预测序列，保留与 process 一致的模式轨迹号。 */
    core::TargetPrediction predict(
        core::AutoAimMode mode,
        const core::TargetPredictionRequest& request) const;

  private:
    std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers_;
    std::unique_ptr<core::IAutoAimProduct> rune_detector_;
    bool initialized_{false};
  };
}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/tracker/vehicle_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/vehicle_product.hpp)

```cpp
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "factory/autoaim_factory.hpp"
#include "predictor/vehicle_ekf.hpp"

namespace pure::autoaim::detail {

  /** @brief 四角点 PnP、输入时序校验与整车 EKF 的 core 接入产品。 */
  class VehicleEkfTracker final : public core::ITracker {
  public:
    /** @brief 工厂校验后持有的配置快照，所有尺寸均为实物角点间距。 */
    struct Options {
      predictor::VehicleEkfOptions filter;  ///< 内核配置。
      double frequency_hz{100};  ///< 建议事件处理频率，不创建后台线程。
      std::array<double, 2> small_armor_size_m{0.135, 0.055};  ///< 小板宽高 m。
      std::array<double, 2> large_armor_size_m{0.23, 0.055};   ///< 大板宽高 m。
      std::vector<int> large_class_ids{1};  ///< 大板模型类别，不猜测物理尺寸。
      double max_reprojection_error_px{3};  ///< PnP RMS 门限，px。
      double min_confidence{0.3};           ///< 检测置信度下限。
      double max_prediction_s{0.3};  ///< 距最后有效量测的最长预测时间，s。
      std::uint64_t min_tracking_frames{3};  ///< 获取到跟踪的最少有效帧数。
    };

    /** @brief 保存配置并校验；不访问相机、设备或模型文件。 */
    explicit VehicleEkfTracker(Options options);
    /** @brief 清空跟踪器，下一观测开始新会话内轨迹。 */
    void init() override;
    /** @brief 返回建议处理频率，Hz。 */
    double getFreq() const noexcept override;
    /**
     * @brief 用同帧四角点更新整车状态，并输出四面估计和几何不确定度。
     * @note 图像与检测的时间/序号/session 必须完全相同，观察者和云台须
     * 插值到图像时刻。参考系须为连续的、重力对齐的 kMap/kOdom；坏快照
     * 返回 kLost 且不污染滤波。源 session/参考系变化或超期后重新建轨。
     * 缺角点不以外接框补造朝向；检测失败只在期限内预测。首次只接受颜色
     * 0/1 的四板类别 0..5，白板仅可延续同类别已知轨迹。
     * TargetState.pose/velocity 是选定面的状态，整车中心见 vehicle。
     */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    std::vector<predictor::ArmorObservation> observations(
        const core::AutoAimInput& input,
        const core::DetectionFrame& detections) const;
    core::TargetState output(const core::DataHeader& header,
                             core::TrackingState tracking,
                             double confidence) const;
    Options options_;
    predictor::VehicleEkf filter_;
    bool initialized_{false};
    std::uint64_t track_id_{0}, accepted_frames_{0};
    std::optional<core::Timestamp> last_stamp_, last_observation_;
    core::DataHeader image_source_, observer_source_;
  };

}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/solver/product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/solver/product.hpp)

```cpp
#pragma once

#include <array>

#include "factory/autoaim_factory.hpp"
#include "gimbal/ballistics.hpp"

namespace pure::autoaim::detail {

  /** @brief 几何云台解算产品，包装 gimbal 目录的角度解算内核。 */
  class GimbalSolver final : public core::IAimSolver {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 3> gimbal_offset_m{0, 0, 0};  ///< 云台在 base 位置。
      double frequency_hz{100};                        ///< 建议调度频率。
      double validity_s{0.1};                          ///< 解算结果有效时长。
      bool ballistic{false};                           ///< 是否启用弹道拦截。
      gimbal::BallisticOptions projectile;             ///< 弹丸模型。
      std::array<double, 3> muzzle_offset_m{0, 0, 0};
      ///< 枪口相对云台转轴的 base 系附加偏移，m。
      double fire_tolerance_rad{0};  ///< 发射对准容差，rad。
      double max_target_age_s{0};    ///< 目标观测最大年龄，s。
      double max_feedback_age_s{0};  ///< 云台反馈最大年龄，s。
    };

    /** @brief 使用已校验的参数构造产品。 */
    explicit GimbalSolver(Options options);

    /** @brief 初始化解算产品；本产品无跨帧状态。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 弹道模式请求覆盖发射延迟与最大飞行时间的预测网格。 */
    core::TargetPredictionRequest predictionRequest(
        core::Timestamp now_ns) const override;

    /**
     * @brief 解算 base 系云台角度和可选的弹道拦截与发射许可。
     * @param[in] target 预测序列，首点必须为 now_ns。
     * @param[in] observer 当前观察者与云台反馈。
     * @param[in] now_ns 当前单调时钟，ns。
     * @return 无效输入返回无效解；弹道样本不足时回退到几何角度并撤销发射许可。
     */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
  };

}  // namespace pure::autoaim::detail
```
