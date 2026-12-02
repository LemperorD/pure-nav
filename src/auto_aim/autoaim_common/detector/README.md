# 装甲板检测接入与当前代码分析

进程 `src/app/auto_aim.cpp` 通过工厂创建检测、跟踪和解算产品；原单路顺序执行
`next → detect → track → predict → solve → publish`，默认实战配置增加四路并行预测，
模式选择和调度见 [公共接入层](../README.md)。core 的 `IDetector` 输入拥有像素
数据的 `Image`，返回 `DetectionFrame`，检测实现负责保留输入消息头，并区分
有效空检测和执行失败。原 `ColorDetector` 只按颜色分割连通域，输出外接框
和一个质心，适合验证数据流，不能输出装甲板四个角点及数字、颜色分类。

新增产品遵循同一工厂和生命周期，业务进程无需按设备增加条件分支：

| `algorithms.detector` | `IDetector` 产品 | 推理与模型 | 设备配置 |
|---|---|---|---|
| `color_detector` | `ColorDetector` | CPU 颜色连通域 | 原配置保持兼容 |
| `cuda` | `CudaDetector` | TensorRT 10+ / CUDA，`.engine` | `device_id` |
| `onnxruntime` | `OnnxRuntimeDetector` | ONNX Runtime CPU EP，`.onnx`，图优化 | `num_threads` |
| `openvino` | `OpenVinoDetector` | OpenVINO Runtime，ONNX 或 IR | `device`，如 CPU、GPU |

三种推理 SDK 可以同时编译到同一库；按机载设备在 `config/autoaim.yaml`
选择一个产品。当前仍默认 `color_detector`，安装模型并启用对应 SDK 后可改为：

```yaml
algorithms:
  detector: cuda
  predictor: constant_velocity
  gimbal: gimbal
```

模块参数位于 `backends/<名称>/config.yaml`，模型路径相对该配置文件解析。
工厂校验并持有配置快照，每次创建独立实例；仅 `init()` 读取模型并分配设备
资源。`--check-config` 只校验配置，不验证 SDK、模型文件、设备或真实推理。
未编入的 SDK、缺失模型、输入输出形状不符、设备不可用均使初始化抛异常，
不会静默换用另一个后端。`detect()` 未初始化或执行失败返回 `kInvalid`；
`NeuralDetector::lastError()` 提供原因，成功空检测仍为 `kValid`。
单个实例只能串行调用，多路输入应创建独立产品。

## 模型契约

参考 [RobotPilots 2026 开源发布](https://bbs.robomaster.com/article/1942761)
及其 [固定版本源码](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models/tree/ccb5dfe09696edeea445ffb8f99adaa7c383ec3a)。
这里支持两种装甲板契约，不能直接换成普通 YOLO 检测/姿态模型。

| `model_format` | 典型输入 | 输出 | 解码 |
|---|---|---|---|
| `robotpilots_v5` | `[1,3,640,640]` | `[1,N,22]` | 0–7 四角点；8 总体 logit；9–12 颜色；13–21 类别 |
| `robotpilots_v8` | `[1,3,480,640]` | `[1,21,N]` | 0–3 颜色；4–12 类别；13–20 四角点 |

V5 对总体分数做稳定 Sigmoid；V8 使用最高类别分数。输入输出端口支持
FP32/FP16。SDK 类型保留在算法目录内部，core 无需包含任何推理 SDK 头文件。

共享预处理处理 RGB/BGR/Mono 和带行跨度的图像，执行双线性缩放、居中填充
124、RGB NCHW 转换并乘以 `input_scale`。固定版本配置使用
`0.00392156862745098`，与上游 RGB `/255` 一致。此前的 `1.0` 为接入错误，
会产生高置信度背景误检；不能以“是否有输出”验证输入范围。
后处理按缩放与填充的逆变换还原角点；非有限值、越界角点及退化框被剔除，
对四角点外接矩形执行跨类别 IoU NMS，再按分数输出至 `max_detections`。

输出 `DetectResult.class_id` 保留上游 0–8 类别编号；`color_id` 为 -1 未知、
0 蓝、1 红、2 白、3 紫，紫色始终不输出。`target_color: -1` 保留蓝红白，
0/1/2 只保留对应颜色。四角点顺序为**左上、左下、右下、右上**，单位为
原图像素，外接框从角点计算。本层不实现上游的白色装甲板历史颜色关联。

`DetectResult` 新增了 `color_id` 字段，依赖 core 数据结构的已有 C++ 模块和
设备适配库需要一起重新编译。`constant_velocity` 仍按检测框估计深度；`vehicle_ekf` 已使用四角点 PnP 和
按类别配置的尺寸，`outpost` 另用独立三板模型。不代表实车标定验证通过。

## 依赖、模型与构建

共享图像处理依赖 OpenCV 4 的 `core`、`imgproc`。SDK 接入规则统一放在
`src/thirdparty/detector_runtimes.cmake`，复用 `build/thirdparty/install` 安装
前缀，也支持已有系统 SDK。工程不在构建时联网下载推理 SDK。

三个 CMake 缓存项 `PURE_NAV_DETECTOR_TENSORRT`、
`PURE_NAV_DETECTOR_ONNXRUNTIME`、`PURE_NAV_DETECTOR_OPENVINO` 均支持
`AUTO`（默认，找到即启用）、`ON`（缺失则配置失败）、`OFF`（禁用）。
TensorRT 要求 10+ 和匹配的 CUDA Toolkit；ONNX Runtime 使用 1.16+ C++ SDK；
OpenVINO 使用现代 Runtime C++ SDK。

```bash
python3 scripts/fetchArmorModel.py
bash scripts/autoBuild.sh project \
  -D PURE_NAV_DETECTOR_TENSORRT=ON -D TENSORRT_ROOT=/path/to/TensorRT
bash scripts/autoBuild.sh project \
  -D PURE_NAV_DETECTOR_ONNXRUNTIME=ON -D ONNXRUNTIME_ROOT=/path/to/onnxruntime
bash scripts/autoBuild.sh project \
  -D PURE_NAV_DETECTOR_OPENVINO=ON -D OpenVINO_DIR=/path/to/openvino/cmake
```

只需启用机载设备所用的 SDK，也可同时启用三个。模型下载与 engine 构建见
[模型说明](../../../../assets/models/robotpilots/README.md)。

```cpp
#include "autoaim_common/detector.hpp"

auto factory = pure::autoaim::makeDetectorFactoryFor("onnxruntime");
auto product = factory->createTypedProduct();
auto* detector = dynamic_cast<pure::core::IDetector*>(product.get());
detector->init();
auto result = detector->detect(image);
```

## 验证

```bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R autoaim --output-on-failure
# SDK + 真实模型检查：先检查空图和坏输入；还可提供连续 RGB 文件以验证检出。
bin/test/test_armor_inference onnxruntime assets/models/robotpilots/armor_v8.onnx v8 0.00392156862745098
bin/test/test_armor_inference openvino assets/models/robotpilots/armor_v8.xml v8 0.00392156862745098
bin/test/test_armor_inference cuda assets/models/robotpilots/armor_v8.engine v8 0.00392156862745098
# RGB 原始图像文件：不带头，RGB 顺序，每行紧密排列，需包含可检出的装甲板。
bin/test/test_armor_inference onnxruntime assets/models/robotpilots/armor_v8.onnx \
  v8 0.00392156862745098 /path/to/image.rgb 1440 1080
```

`autoaim_armor_detector` 覆盖预处理、V5/V8 解码、坐标还原、颜色过滤、跨类别
NMS、无效张量、binary16 全有限域往返、生命周期及工厂类型；不需要推理 SDK
或机器人硬件。真实模型检查单独运行，不会把 SDK 缺失算作推理成功。


## 前哨站与五点能量机关

装甲板 class 6 是前哨站，7/8 是基地。前哨复用原网络结果，进入独立
`outpost` 预测器，不把 class 6 塞入四板整车模型。

能量机关是独立模型与任务域：`rune_cuda`、`rune_onnxruntime`、
`rune_openvino` 仍使用上述引擎，`model_format: robotpilots_rune_v8`，
输出 `[1,18,N]`。前 3 通道是未击打/小符已击打/大符已击打，后 15 通道是
`top,left,R,right,bottom` 每点 x/y/置信度。输出 `DetectionKind::kRune`，
`color_id=-1`；不得将符激活类别混同装甲板数字类别。要求五点均通过
`keypoint_threshold`，NMS 按四个靶点中心距离执行，避开共用 R 点。
`target_color` 必须为 -1，因为该网络没有颜色分支。

`python3 scripts/fetchArmorModel.py --task rune` 下载固定模型并检查 SHA256。
本仓库曾错误使用 RGB 0–255 输入，造成背景误检；现已恢复上游 RGB `/255`。
旧视频评测不再作为模型质量结论。原因与同帧对照见
[输入归一化纠错](../../../../assets/docs/research/DETECTOR_NORMALIZATION_AUDIT.md)。
