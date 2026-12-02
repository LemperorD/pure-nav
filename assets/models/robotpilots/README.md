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

输入须按上游部署代码执行 RGB `/255`，即 `input_scale: 0.00392156862745098`。
此前本仓库根据“是否有检出”错误选择了 0–255 输入，导致严重背景误检；
该判断已撤回。权重来源没有变更，修复的是部署配置。对照见
[输入归一化纠错](../../docs/research/DETECTOR_NORMALIZATION_AUDIT.md)。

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

## 能量机关五关键点模型

装甲板模型含前哨站 class 6，但不含符检测。五点符使用同一固定版本仓库中的
`Rune-v8n-fp16-20260624` ONNX 与对应 `D14367-B16` IR：

```bash
python3 scripts/fetchArmorModel.py --task rune
# 同时校验/下载装甲板与符模型：
python3 scripts/fetchArmorModel.py --task all
```

生成 `rune_v8.onnx/.xml/.bin`，逐文件校验 SHA256。输入 `[1,3,480,640]`，
输出 `[1,18,6300]`；3 类激活状态加 5×3 关键点。点序为
`top,left,R,right,bottom`。class 0 是未击打目标，1/2 是已击打状态，不用来
推断当前应该启用大小符哪种运动模型。

符模型同样使用 RGB `/255`。真实大符视频帧经归一化可正确产生未击打类别，
不能根据带检测标记的单张示例图有无输出来选择输入范围。
符 ONNX 同样包含 Ultralytics AGPL-3.0 元数据，适用上面的许可保留说明。

`rune_cuda` 需要在目标 GPU 上自行构建 `rune_v8.engine`，方法与装甲板相同，
不能把装甲板 engine 改名为符 engine。本次未验证 TensorRT 符推理。
