# 神经网络关键点检测：模型契约与 NMS

> **一句话看懂：** 相比颜色阈值怕反光和杂色，神经网络检测一次前向推理就能同时认出装甲板/能量机关的类别、位置框和精确角点；核心工程细节在于**输入归一化、letterbox 缩放逆变换、关键点顺序契约以及按 IoU 去重的 NMS**。

## 先读来源：论文与实现关系

- [J. Redmon et al., You Only Look Once: Unified, Real-Time Object Detection (CVPR 2016)](https://arxiv.org/abs/1506.02640)：单阶段检测的原始背景；不是当前关键点模型的完整来源。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：装甲板与符网络检测产品已接入。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/detector/backends/onnxruntime/config.yaml` ](../../../src/auto_aim/autoaim_common/detector/backends/onnxruntime/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `onnxruntime` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `60` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `model_path` | `../../../../../../assets/models/robotpilots/armor_v8.onnx` | 模型文件路径，相对配置文件解析。 |
| `model_format` | `robotpilots_v8` | 输出张量/标签/点序契约标识，不能仅凭文件后缀选择。 |
| `input_width` | `640` | 网络输入宽度 px，必须匹配导出模型。 |
| `input_height` | `480` | 网络输入高度 px，必须匹配导出模型。 |
| `input_scale` | `0.00392156862745098` | 像素缩放系数；当前模型采用 RGB/255，不应套用其他模型的均值方差。 |
| `confidence_threshold` | `0.5` | 检测分数阈值，降低通常提高召回并增加误检。 |
| `nms_threshold` | `0.2` | NMS 的 IoU 阈值，降低使重叠候选抑制更强。 |
| `max_detections` | `32` | 单帧输出数量上限；截断不保证保留所有真实目标。 |
| `target_color` | `-1` | 颜色筛选编号：-1 保留允许颜色；类别映射依模型合同。 |
| `num_threads` | `2` | CPU 推理线程数，影响资源竞争与延迟，不改变几何单位。 |

### 运行时与符模型的附加参数

上面的表覆盖装甲板 ONNX Runtime 配置；其余产品在相同通用键之外还有以下原样键。
各自完整配置位于 [detector/backends](../../../src/auto_aim/autoaim_common/detector/backends)。

| 参数 | 使用产品 | 示例值与具体作用 |
| --- | --- | --- |
| `device_id` | `cuda` / `rune_cuda` | `0`，选择 TensorRT/CUDA 设备序号，不是线程数 |
| `device` | `openvino` / `rune_openvino` | `CPU`，OpenVINO 设备名称；按实际插件支持选择 |
| `keypoint_threshold` | 三种 `rune_*` | `0.5`，符关键点分数门限，低于门限拒绝不完整几何 |
| `rune_nms_distance_px` | 三种 `rune_*` | `30`，符候选靶心距离去重尺度 px，不能当 IoU 阈值 |
| `model_format` | 三种 `rune_*` | `robotpilots_rune_v8`，五点/激活类别合同，与装甲板数字类别不同 |
| `model_path` | 所有神经网络产品 | `.onnx/.xml/.engine` 分别对应运行时模型；TensorRT engine 与设备/版本相关 |

这些键是本项目适配器接口，不声称与模型训练工程的命令行参数同名。
论文 YOLO 仅提供单阶段检测背景；当前导出模型的来源、预处理与点序必须以
[RobotPilots 模型说明](../../../assets/models/robotpilots/README.md)和[归一化审计](../research/DETECTOR_NORMALIZATION_AUDIT.md)为准。

### 概括性的调参顺序

先验证同一图片在上游与本地预处理、张量和点序一致，再调 confidence_threshold 与 nms_threshold；最后调整线程/设备以优化延迟。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 原始图像、模型张量合同、推理运行时；输入维度与通道顺序由导出模型规定。 |
| 输出 | 原图像素框、类别/颜色、置信分数及四角点/符五点；不同任务域不能混用标签。 |

<div class="equation">X∈R^(1×3×input_height×input_width)，当前装甲板模型 X=RGB·input_scale；框/点经 letterbox 逆映射。</div>
<div class="equation">IoU=|A∩B|/|A∪B|，NMS 按模型契约分组与抑制。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`input_scale=1/255` 对应当前模型训练预处理，不能调它来弥补曝光。`model_format` 指定解码合同，`target_color` 是颜色类别筛选。下表是 onnxruntime 装甲板示例；其他运行时和符模型应读取各自原配置，不能复制输入尺寸。

关键点网络把图像映射成候选几何、类别和分数。网络负责学习外观，预处理、输出张量解释与坐标还原则决定它是否能给下游正确的测量。

## 1. 输入变换是模型的一部分

原图 W×H 缩放至网络尺寸时，常保持比例并补边。设缩放 s、补边 (px,py)，网络点 (u_n,v_n) 应还原为：

<div class="equation">u=(u_n−px)/s，v=(v_n−py)/s</div>

RGB/BGR、归一化、通道布局与精度必须与模型训练/导出一致。一个推理引擎运行成功，只能证明张量能计算，不证明颜色、点序和分数解释正确。

## 2. 输出不是统一的 YOLO 格式

本工程支持 RobotPilots V5/V8 装甲板四关键点等合同；对应解码不同。V5 总体分数有稳定 Sigmoid 处理，V8 使用最高类别分数，不能不看模型输出就套同一个后处理。

装甲板任务与能量机关任务分开：符模型使用独立五点和类别约定。第五点等几何信息的物理含义应与后续圆平面初始化一致，不能共享编号猜模式。

## 3. 候选过滤与重复抑制

<div class="equation">IoU(A,B)=area(A∩B)/area(A∪B)</div>

装甲板检测以四角点外接矩形做跨类别 IoU NMS，按分数保留至数量上限。阈值低容易压掉相邻真目标，高则留下重复。符检测的 NMS 使用靶点中心距离策略，避免共用 R 点导致不合适的重叠判断。

## 4. 推理后端不是三种几何算法

`onnxruntime`、`openvino`、`cuda` 分别对应不同推理运行后端；共享模型任务契约与解码逻辑。换后端主要改变部署、精度支持和性能，不会自动提高物理几何质量。

完整过程为校验图像 → 预处理 → 推理 → 校验张量 → 解码 → 坐标还原 → 颜色/分数过滤与 NMS → 输出原图时刻 DetectionFrame。有效空结果与推理失败必须分开。

## 5. 参数与验证

关键点误差应按像素与距离分别统计，检测 mAP 不能替代 PnP 三维误差。测试补边图像、极端宽高比、FP16、空输出、张量形状错误及重复候选；在相同模型和输入上比较不同引擎的还原关键点。

原始 YOLO 论文介绍单阶段检测思想，不是本项目 RobotPilots V5/V8 四点/五点模型的精确架构说明，也不提供此处类别映射的依据。具体合同以本地模型资源和检测接入文档为准。

## 公式与代码逐项对应

下表将神经网络关键点检测的预处理、推理后端、张量解码、坐标还原与 NMS 逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 配置与张量契约校验 | NCHW 输入与三类输出形状约束 | `src/auto_aim/detector/armor_network.cpp` | `validate`, `validateInputShape`, `validateOutputShape`, `elementCount` | V5 要求 `[1,N,22]`、V8 要求 `[1,21,N]`、RuneV8 要求 `[1,18,N]`；`input_scale` 限 `(0,1]`，防止维度溢出 |
| Letterbox 缩放与补边：<br>\(s=\min(W_n/W, H_n/H)\)，\(p_x=\lfloor(W_n-\text{round}(W s))/2\rfloor\) | \(W,H\) 原图尺寸；\(W_n,H_n\) 网络输入尺寸；\(s\) 缩放；\(p_x,p_y\) 补边偏移 | `src/auto_aim/detector/armor_network.cpp` | `preprocess`, `NetworkInput::scale`, `pad_x`, `pad_y`, `origin_width`, `origin_height` | Mono/BGR 先转 RGB 后 `cv::resize(..., INTER_LINEAR)`；输出缓冲预填 `124 * input_scale`，写入 NCHW 时逐通道乘 `input_scale` |
| 同步前向推理与 FP16 桥接 | 三类推理后端共用的张量推理接口 | `onnxruntime_engine.cpp`, `openvino_engine.cpp`, `tensorrt_engine.cpp`, `armor_network.cpp` | `OnnxRuntimeEngine::infer`, `OpenVinoEngine::infer`, `TensorRtEngine::infer`, `floatToHalf`, `halfToFloat` | 输入输出均为自有缓冲；ONNX Runtime 与 TensorRT 支持模型端口 FP16/FP32 自动转换，OpenVINO 通过 `PrePostProcessor` 桥接 `f32` |
| 装甲板 V5/V8 解码与过滤：<br>\(\sigma(z)=\frac{1}{1+e^{-z}}\)（V5）或 \(\max_c s_c\)（V8） | \(z\) 为 V5 总体 logit（索引 8）；\(s_c\) 为 V8 类别分支分数 | `src/auto_aim/detector/armor_network.cpp` | `postprocess`, `ArmorModel::kRobotPilotsV5`, `kRobotPilotsV8`, `ArmorDetection` | V5 颜色/类别偏移为 `9`/`13`；V8 为 `0`/`4`；丢弃非有限值、置信度越界、`color_id == 3`（紫色）及不匹配 `target_color` 的候选 |
| 符五点解码与关键点门限 | 3 类分数与 5 个 \((x,y,\text{score})\) 关键点 | `src/auto_aim/detector/armor_network.cpp` | `postprocess`, `ArmorModel::kRobotPilotsRuneV8`, `NetworkOptions::keypoint_threshold` | 偏移 `3 + 3*p` 读取 5 点；要求 5 点得分均在 `[keypoint_threshold, 1]` 且还原坐标严格位于原图内 |
| Letterbox 逆映射：<br>\(u=(u_n-p_x)/s\)，\(v=(v_n-p_y)/s\) | \((u_n,v_n)\) 网络坐标；\((u,v)\) 原图像素坐标 | `src/auto_aim/detector/armor_network.cpp` | `postprocess` 内角点循环与 `bounds` | 装甲板 4 点偏移 `(v5 ? 0 : 13) + p*2`，要求落在原图闭区间且外接框宽高严格为正 |
| 装甲板 IoU NMS：<br>\(\text{IoU}=\frac{\lvert A\cap B\rvert}{\lvert A\cup B\rvert} \le \text{nms\_threshold}\) | \(A,B\) 为关键点最小外接轴对齐矩形 | `src/auto_aim/detector/armor_network.cpp` | `bounds`, `iou`, `postprocess` | 按 `confidence` 降序稳定排序后执行跨类别抑制，避免同板类别/颜色抖动重检，最多保留 `max_detections` 个 |
| 符中心距离去重：<br>\(\lVert c_A - c_B \rVert_2 \ge \text{rune\_nms\_distance\_px}\) | \(c_A,c_B\) 为点 `{0,1,3,4}` 的均值坐标 | `src/auto_aim/detector/armor_network.cpp` | `postprocess` 内 `center` 闭包与 `rune_nms_distance_px` | 故意排除共用的点 2（R 标），防止不同扇叶因共用 R 点被外接框 IoU 错误合并 |
| 产品封装与失败隔离 | 将解码结果转换为 `DetectionFrame` | `src/auto_aim/autoaim_common/detector/neural_product.cpp` | `NeuralDetector::detect`, `CudaDetector`, `OnnxRuntimeDetector`, `OpenVinoDetector` | 校验 `core::Image` 格式与步长；由关键点极值计算 `bounding_box`；任一异常清空 `detections` 并保持 `kInvalid` |

## 仓库实现与配置

- [src/auto_aim/detector/armor_network.cpp](../../../src/auto_aim/detector/armor_network.cpp)
- [src/auto_aim/autoaim_common/detector/README.md](../../../src/auto_aim/autoaim_common/detector/README.md)
- [assets/models/robotpilots/README.md](../../../assets/models/robotpilots/README.md)

装甲板选择 `onnxruntime` / `openvino` / `cuda`；符使用对应 `rune_` 名称，模型资源与 SDK 按接入说明配置。

返回[算法目录](../learning/ALGORITHMS.md)。
