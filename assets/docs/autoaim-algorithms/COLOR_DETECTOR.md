# 颜色连通域检测：从 RGB 到目标候选框

> **实现状态：已接入原型 color_detector。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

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

## 仓库实现与配置

- [src/auto_aim/detector/color_detector.cpp](../../../src/auto_aim/detector/color_detector.cpp)
- [src/auto_aim/autoaim_common/detector/product.cpp](../../../src/auto_aim/autoaim_common/detector/product.cpp)

选择 `algorithms.detector: color_detector`，参数见 [color_detector/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml)。

## 论文与进一步阅读

- [A. Rosenfeld & J. L. Pfaltz, Sequential Operations in Digital Picture Processing (1966)](https://www.cs.virginia.edu/~jlp/66.sequential.op.pdf)：作者机构托管论文；连通区域处理的历史背景，当前实现为简单 BFS。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
