# 2026-12-01 检测输入归一化纠错

权重确实来自深圳大学 RobotPilots。严重背景误检的主要原因是本工程接入错误：
把浮点输入设成 RGB 0–255，而上游部署要求 RGB 除以 255。此前根据单张
带标记样例“是否有输出”决定使用 1.0 的判断已撤回；有输出不代表输出正确。

## 来源核对

固定仓库提交：
[SZURPVision/26_NNDeployment_Lib_and_Detection_Models](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models/tree/ccb5dfe09696edeea445ffb8f99adaa7c383ec3a)。
本机重新计算的 ONNX SHA256 与下载脚本固定摘要一致：

| 模型 | SHA256 |
| --- | --- |
| Infantry-v8n-fp16-20260726-D1.8w-B16 | `8b735d0e68faf330e351e353be9f792954512cfaf64f054123c466f755a6fe1e` |
| Rune-v8n-fp16-20260624 | `e6e6bddf1f793ece1b9b351b8db061dbb026d32b8a6d71cb39a8fd21ce9cb917` |

[上游 OpenVINO 部署源码](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models/blob/ccb5dfe09696edeea445ffb8f99adaa7c383ec3a/src/core/algorithm/NNdeployment/src/inference/network_deployment_openvino.cpp)
明确执行 BGR→RGB、浮点转换与 `.scale(255.f)`（除以 255）。本工程的四角点
V8 类别/颜色通道位置与上游后处理一致，当前确认的主要偏差是输入数值范围。
修复没有替换权重，也没有提高 0.5 检测阈值。

已修正装甲板与符的 ONNX Runtime/OpenVINO/TensorRT 六个默认配置及
`NetworkOptions` 默认值为 `1/255`。TensorRT engine 仍须按目标设备自行构建，
本次真实推理只验证 CPU ONNX Runtime 和 OpenVINO。

## 同片段对照

每段使用前 300 个实际解码帧，相同权重、0.5 阈值、NMS 和几何配置，仅修正
归一化。旧值读取原有错误配置 CSV，新值由修复后的回放生成。

| 视频 | 平均框数：错误→修正 | 单帧最多框数：错误→修正 |
| --- | ---: | ---: |
| 蓝色英雄 | 4.00 → 1.49 | 9 → 2 |
| 蓝色步兵 | 7.41 → 2.97 | 16 → 4 |
| 近距前哨 | 6.21 → 1.02 | 11 → 2 |
| 真实大符 | 10.57 → 1.98 | 21 → 2 |

下面是英雄视频第 150 帧，左侧为旧输入，右侧为修复后的输入。背景框明显
减少，右侧框落在可见装甲板上。框数下降不是准确率指标；尚未进行人工逐帧标注。

![同帧输入归一化对照](../evaluation/20261201_detector_comparison.jpg)

真实大符前 300 帧从 0 帧 Tracking 改为 239 帧 Tracking，视频第 150 帧已
进入运动模型就绪状态。该结果也说明旧报告把“大符不稳定”直接归于几何、
观测数据的分析不充分：必须先保证检测输入正确。没有标定的三维预测仍不能
作为物理精度结论。前哨站的整车基线不适用三板，应使用独立 outpost 跟踪器。

数值快照见 [JSON](../evaluation/20261201_normalization_comparison.json)。
新视频和逐帧 CSV 在 `run/detector_audit/corrected_armor/`、`corrected_rune/`、
`corrected_outpost/`。已删除 `run/20261130/` 的旧 debug 视频，以及
`corrected_armor/` 中使用整车模型、未进入 Tracking 的前哨站 debug 视频；
原始输入视频、CSV 和日志保留。前哨站保留的是专用 outpost 回放，300 帧中
87 帧 Tracking、127 帧 Predicting，尚不能视为稳定跟踪验证通过。

## 验证

- `bash scripts/autoBuild.sh project`：完整构建通过。
- `bash scripts/autoBuild.sh project --tests`：测试构建通过。
- `ctest --test-dir build -R autoaim --output-on-failure`：6/6 通过。
- 回归测试从六个实际部署 YAML 读取缩放，检查 BGR 白/中灰像素经过 RGB
  转换后的归一化值，避免算法单测使用正确参数而部署配置再次错误。
- ONNX Runtime 装甲板、OpenVINO 符模型均在实际视频帧上连续两次推理通过。
- API 文档已重新生成并检查。原 20261130 报告和模型说明已标记更正，旧视频
  数字不能用于评价深大模型的准确性。

复现示例：

```bash
bin/test/test_autoaim_video --input assets/test_videos/hero_blue.mp4 \
  --output run/detector_audit/hero --max-frames 300
bin/test/test_autoaim_video --input run/20261130/big_rune_demo.mp4 \
  --output run/detector_audit/rune --detector rune_onnxruntime \
  --tracker rune_large --max-frames 300
```
