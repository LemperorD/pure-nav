# 颜色连通域检测：从 RGB 到目标候选框

> **一句话看懂：** 不需要训练神经网络、也不依赖 GPU——直接按红蓝通道差值把画面里的灯条色块抠出来，再用广度优先搜索（BFS）连成候选框，适合零门槛快速跑通仿真与调试闭环。

## 先读来源：论文与实现关系

- [A. Rosenfeld & J. L. Pfaltz, Sequential Operations in Digital Picture Processing (1966)](https://www.cs.virginia.edu/~jlp/66.sequential.op.pdf)：作者机构托管论文；连通区域处理的历史背景，当前实现为简单 BFS。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入原型 color_detector。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml` ](../../../src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `color_detector` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `30` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `target_rgb` | `[0, 0, 255]` | 目标 RGB 三分量，范围 0..255；不能按 BGR 顺序填写。 |
| `tolerance` | `80` | RGB 欧氏距离门限，单位为像素通道数值；范围不超过 255√3。 |
| `min_area` | `16` | 连通域像素数下限；过大漏掉远距离目标。 |
| `max_detections` | `8` | 单帧输出数量上限；截断不保证保留所有真实目标。 |

### 概括性的调参顺序

先锁定曝光/白平衡和 RGB 顺序，再采样目标颜色，调 tolerance，最后按最远目标像素面积调 min_area。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | RGB/BGR/灰度图像及目标 RGB、容差、面积门限。 |
| 输出 | 原图像素坐标检测框和分数集合；无可靠四角点合同，不能直接当成 IPPE 观测。 |

<div class="equation">对像素 c∈[0,255]³，M(u,v)=1[‖c−target_rgb‖₂≤tolerance]；连通分量大小 A≥min_area 后输出外接框。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`tolerance` 增大会连上背景颜色；`min_area` 过大漏远处目标；`max_detections` 限制输出量但不解决误检。该距离是 RGB 数值距离，不是感知均匀色差或概率。

这是最直接的视觉检测基线：颜色接近指定值的像素形成前景，空间相连的前景组成候选物体。它便于理解检测合同，却不等同真实装甲板关键点检测。

## 1. 像素分类模型

每个 RGB 像素 I=(R,G,B)，配置目标颜色 c，使用欧氏颜色距离阈值 ε：

<div class="equation">M(u,v)=1，当 ‖I(u,v)−c‖₂≤ε；否则为 0</div>

这是 RGB 空间球形判定，隐含亮度与颜色变化有限。光照、曝光、白平衡和反光会改变距离；颜色近不代表语义上是装甲板。

## 2. 连通域与几何统计

当前使用四邻域，上下左右相连即同一个区域；对角接触不直接相连。BFS 遍历每个前景分量，统计面积 A、外接矩形以及质心。

<div class="equation">center=(Σu/A, Σv/A)<br>width=u_max−u_min+1，height=v_max−v_min+1<br>score=A/(width·height)</div>

当前 score 是区域填充率，不是训练得到的类别概率或可直接用于滤波的三维观测方差。细长目标、孔洞和粘连都会改变分数。

## 3. 计算流程

读取拥有有效行跨度的 RGB 数据 → 建前景 mask → 四邻域连通域 → 按面积排序 → 应用最小面积与候选数限制 → 输出框和分数。处理代价主要随像素数增长，额外 mask/visited 也占内存。

## 4. 为什么不能直接喂整车 EKF

整车几何估计需要四个有物理对应关系的装甲板角点、类别及颜色合同。颜色块框角不等于板真实四角；把框角冒充关键点会让 PnP 拟合出错误的朝向和距离。

它可与恒速尺寸反投影原型组成演示链路，但该链路依赖近似正视、已知尺寸和颜色环境。对真实旋转目标应使用可靠关键点模型。

## 5. 参数与验证

ε 大提高召回也增加误检/粘连；最小面积需要随分辨率和最远距离校准；max_detections 限制负载但可能截掉目标。用暗光、曝光变化、同色背景、两块接触区域和行填充图像检查边界。

例如两个仅在角上接触的红块，在四邻域下是两个目标；若测试按八邻域预期，它并不是算法随机出错，而是定义不同。

## 公式与代码逐项对应

下表将颜色阈值分割与四邻域连通域统计的数学步骤逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 图像格式统一与步长校验 | RGB 连续字节指针与行跨度检查 | `src/auto_aim/autoaim_common/detector/product.cpp` | `ColorDetector::detect` | `kRgb8` 直接借用输入指针；`kBgr8` 交换通道、`kMono8` 复制三通道写入 `rgb_buffer`；检查 `stride_bytes >= width * channels` |
| RGB 欧氏距离前景分类：<br>\(M(u,v)=\mathbf{1}[\sqrt{dr^2+dg^2+db^2} \le \varepsilon]\) | \(dr,dg,db\) 为像素与 `target_rgb` 的通道差；\(\varepsilon\) 为 `tolerance` | `src/auto_aim/detector/color_detector.cpp` | `detect` 内 `foreground`, `target`, `tolerance` | 直接对 0–255 整型通道做欧氏距离开方比较，非感知均匀色差；输入为空或 `stride_bytes < width * 3` 时返回空结果 |
| 四邻域 BFS 连通域标记 | 仅上下左右四邻域连通，对角线不连通 | `src/auto_aim/detector/color_detector.cpp` | `detect` 内 `Blob`, `visited`, `queue` | 按行优先扫描未访问前景像素并入队，逐个弹出扩展 `index±1` 与 `index±width` 邻域 |
| 几何统计与填充率分数：<br>\(\text{center}=(\frac{\sum x}{A},\frac{\sum y}{A})\)，\(\text{score}=\frac{A}{w\cdot h}\) | \(A\) 为 `area`；\(w,h\) 为外接框宽高 | `src/auto_aim/detector/color_detector.cpp` | `Blob::min_x/max_x/min_y/max_y`, `sum_x`, `sum_y`, `Detection` | 宽高计算含端像素加 1（`max - min + 1`）；`confidence` 实为外接框内前景紧凑度而非类别概率 |
| 面积排序、门限过滤与输出映射 | 过滤小噪点并截断最多 `max_detections` 个 | `color_detector.cpp`, `product.cpp` | `std::sort`, `options.min_area`, `ColorDetector::detect` | 按 `area` 降序后过滤 `area < min_area`；产品层将每块区域转为 `DetectResult`（单质心关键点、`class_id = 0`），置 `status = kValid` |

## 仓库实现与配置

- [src/auto_aim/detector/color_detector.cpp](../../../src/auto_aim/detector/color_detector.cpp)
- [src/auto_aim/autoaim_common/detector/product.cpp](../../../src/auto_aim/autoaim_common/detector/product.cpp)

选择 `algorithms.detector: color_detector`，参数见 [color_detector/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
