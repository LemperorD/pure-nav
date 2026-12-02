# 神经网络关键点检测：模型契约与 NMS

> **实现状态：装甲板与符网络检测产品已接入。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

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

## 仓库实现与配置

- [src/auto_aim/detector/armor_network.cpp](../../../src/auto_aim/detector/armor_network.cpp)
- [src/auto_aim/autoaim_common/detector/README.md](../../../src/auto_aim/autoaim_common/detector/README.md)
- [assets/models/robotpilots/README.md](../../../assets/models/robotpilots/README.md)

装甲板选择 `onnxruntime` / `openvino` / `cuda`；符使用对应 `rune_` 名称，模型资源与 SDK 按接入说明配置。

## 论文与进一步阅读

- [J. Redmon et al., You Only Look Once: Unified, Real-Time Object Detection (CVPR 2016)](https://arxiv.org/abs/1506.02640)：单阶段检测的原始背景；不是当前关键点模型的完整来源。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
