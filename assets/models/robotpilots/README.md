# RobotPilots 装甲板模型

模型来自深圳大学 RobotPilots 战队的
[论坛发布](https://bbs.robomaster.com/article/1942761) 与
[官方仓库](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models)。
本工程的下载脚本固定到提交 `ccb5dfe09696edeea445ffb8f99adaa7c383ec3a`，
使用 SHA256 校验，不把模型二进制纳入本工程源码。

在仓库根目录执行：

```bash
python3 scripts/fetchArmorModel.py
```

生成 `armor_v8.onnx`、`armor_v8.xml`、`armor_v8.bin`。后两者必须保存在同一目录。
模型为 `Infantry-v8n-fp16-20260726-D1.8w-B16`，输入 `[1,3,480,640]`，
输出 `[1,21,6300]`；权重含 FP16，公开输入输出端口为 FP32。

本次对固定版本 ONNX 和 IR 的实际推理检查使用 RGB `0–255`、
`input_scale: 1.0`。上游部署代码中的 `/255` 与本次下载模型的实测行为存在
差异，因此本工程显式配置输入缩放，替换或重新导出模型时应核对该值。

CUDA 产品加载本机生成的 `armor_v8.engine`。在目标 NVIDIA 设备上用
TensorRT 10+ 的工具构建，示例：

```bash
trtexec --onnx=assets/models/robotpilots/armor_v8.onnx \
  --saveEngine=assets/models/robotpilots/armor_v8.engine --fp16
```

FP16 是内部计算选项；本工程支持 FP32/FP16 外部端口。engine 使用固定输入
或 profile 0，输出维度必须可由输入形状确定，不支持数据相关动态输出、
打包张量格式、额外输入输出及需要外部注册的自定义插件。

上游部署库的 [LICENSE](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models/blob/ccb5dfe09696edeea445ffb8f99adaa7c383ec3a/LICENSE)
为 MIT；ONNX 文件内嵌元数据另标记 Ultralytics AGPL-3.0。模型权重的使用与
再分发需保留其原有许可信息。本工程按公开张量契约独立实现接入，没有复制
上游完整部署库。完整接入方式见
[检测接入说明](../../../src/auto_aim/autoaim_common/detector/README.md)。
