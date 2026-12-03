# ROG-Map：概率占据与滑动局部地图

> **实现状态：已原生接入概率占据内核。** 先读[感知算法总览](../navigation/PERCEPTION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

ROG-Map 维护机器人附近的三维占据证据。它把射线观测变成 unknown/free/occupied，适合高频空间查询，但不能单独回答地面能否承载车轮。

## 在完整导航链路中的位置

本算法读取配准扫描 \(\mathcal P_k^W\) 及所需的时空信息，提供局部证据或地形建模的一部分。结果还须形成完整 \(\mathcal T_k\)，再与本车能力 \(\boldsymbol\rho\) 共同生成通行查询 \(\chi_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 地图状态与概率更新

给每个体素 v 定义是否占据的二值随机变量。实际不必存完整观测历史，可用截断 log-odds 累积证据：


$$
\begin{aligned}
\ell_k(v)&=\log\frac{p_k(v)}{1-p_k(v)},\\
\ell_k(v)&=\operatorname{clip}(\ell_{k-1}(v)+\ell_{\mathrm{obs},k}(v)-\ell_0,\ell_{\min},\ell_{\max}),\\
p_k(v)&=\frac{1}{1+\exp[-\ell_k(v)]}.
\end{aligned}
$$


命中端点倾向增加占据证据；沿有效射线经过的体素倾向增加空闲证据。重复观测通常相关，概率阈值不是实车安全概率的直接保证。

## 2. 为什么需要真实射线原点

一条扫描点的端点 p 与传感器原点 s 定义观测线段 s→p。只有按传感器量程、遮挡及输入规则接受的射线，才支持沿途清除；端点背后和未覆盖区域仍未知。

例如墙面在 5 m 处命中，不能因此把墙后 6 m 位置标为空闲。累计 LIO 地图中的点来自不同历史原点，不能从当前雷达位置统一射线更新。

## 3. 滑窗与膨胀怎样工作

固定体积的局部窗口跟随机器人，移出区域释放、移入区域重新作为未知；不会无限保存全局自由空间。增量膨胀减少反复处理全部障碍的代价，但膨胀层与原始占据层语义不同。

地面车若直接把机器人附近 free 体素当二维通路，会忽略坑洞支撑；将所有高度 occupied 投影到二维又会把横梁下方封死。应结合单层或多层地表模型查询。

## 4. 本工程输入与输出

遥控建图用 SLAM 当前帧 `registeredScan()` 和扫描末雷达位姿；自主链路将同帧扫描用于占据和地形。导出 `GridMap3D` 是原始概率分类快照，不是膨胀层或 ESDF。

只有 Tracking 融合观测，会话、坐标变化与失定位触发清理。适配去掉盲目清空雷达附近未知区的行为；滑图和观测融合顺序经过项目处理。

## 5. 参数与验收

分辨率降低一半，在相同三维窗口下格数约增至八倍；窗口大小、射线范围与更新频率要一起预算。阈值影响清除速度与噪声残留；高低边界应与场地和安装匹配。

测一面静止墙的重复命中、移走障碍后的清除、遮挡后未知保留、跨窗大位移以及失定位清图。当前适配不开放 ESDF，不能通过打开配置假定可用。

## 仓库实现与配置

- [src/navigation/nav_common/perception/rog_map.cpp](../../../src/navigation/nav_common/perception/rog_map.cpp)
- [src/navigation/nav_common/perception/README.md](../../../src/navigation/nav_common/perception/README.md)

`occupancy_mapping: true` 启用，集中参数见 [rog_map.yaml](../../../config/perception/rog_map.yaml)。

## 论文与进一步阅读

- [Y. Ren et al., ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning](https://arxiv.org/abs/2302.14819)：原始算法；重点阅读局部地图管理与增量膨胀。
- [ROG-Map 本地 PDF](../research/papers/rog-map.pdf)：离线阅读。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
