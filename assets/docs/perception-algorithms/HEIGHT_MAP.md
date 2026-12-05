# 局部高程与障碍高度：PerFrameHeightMap

> **实现状态：已有地形算法内核。** 先读[感知算法总览](../navigation/PERCEPTION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

把每个点的绝对高度与本地地面高度相减，才能区分坡面和地面上的障碍。算法输出相对高度障碍点，不自动给出全部可通行语义。

## 在完整导航链路中的位置

本算法读取配准扫描 \(\mathcal P_k^W\) 及所需的时空信息，提供局部证据或地形建模的一部分。结果还须形成完整 \(\mathcal T_k\)，再与本车能力 \(\boldsymbol\rho\) 共同生成通行查询 \(\chi_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 地面是需要估计的量

对网格 j 收集候选高度 Zⱼ={z₁,…,zₙ}，用低分位数或最小值估计地面 hⱼ，再计算点相对地面的高度 dᵢ=zᵢ−hⱼ。


$$
\begin{aligned}
h_j&=\operatorname{quantile}_{q}(Z_j),\\
h_j&\leftarrow\min(h_j,\min(Z_j)+h_{\mathrm{lift},\max}),\\
h_{\mathrm{obs},\min}&\le d_i<h_{\mathrm{ceiling}}.
\end{aligned}
$$


当前实现把点加入邻域 3×3 格，改善稀疏采样；代价是边界可能跨格混合。高度带是地面相对量，地面候选的 `ground_floor_z` 却是 odom 绝对高度，两者不能互换。

## 2. 低分位数为何比最高点更合理

一个格里 80% 回波来自地面，20% 来自障碍，低分位数往往更接近地面；但若地面被遮住，低分位数也可能是障碍顶面。最小值更容易受穿透点或噪声拖低。分位数不是“真地面”的证明。

例如真实地面 z=0.10 m，被估计为 0.06 m，真实地面点会有 d=0.04 m；障碍死区可以容纳小误差，但也可能忽略同高度的真实矮物体，这是阈值取舍。

## 3. 当前计算顺序

1. 按绝对地板筛选地面候选，归格并收集邻域高度。
2. 根据 `use_sorting` 选择分位数或最小值，得到每格地面高度。
3. 遍历累积点，计算相对高度并应用穿透地板、障碍高度带和最少点数。
4. 输出障碍云，将相对高度写入 intensity；另有当前帧回波云供不同用途使用。

`consider_drop` 可让负高度差以绝对值进入障碍表达，但这不等于完整的坑洞支撑判断。代码中没有候选的格会保持内部默认值，适配层不能把它直接包装成“已观测地面为零”。

## 4. 这张图还缺什么

单层高程无法表达桥面与桥下；障碍点云没有提供完整单位法向、坡度、净高证据及置信度。规划要求的 `GroundSupport` 与 `Traversability` 需要额外计算和验证。

点数门限主要是数据充分性筛选，不等于量测独立或分类置信概率。横梁遮挡、悬空物与场地下沉都可能违反高度候选假设。

## 5. 参数与实验

先确定 `planar_voxel_size` 和最小障碍尺度，再检查 q、最少点数、地板和净空带。用坡面、台阶边、遮挡以及空格分别验收，统计地面高度偏差和矮障碍漏检，而非只看障碍点数量。

## 仓库实现与配置

- [src/navigation/perception/terrain/src/per_frame_height_map.cpp](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp)
- [src/navigation/perception/terrain/include/terrain_analysis/config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp)

参数见 `PerFrameHeightConfig`，由调用方注入；本内核不是一个能直接替换完整自主地形后端的工厂产品。

## 论文与进一步阅读

- [P. Fankhauser et al., Robot-Centric Elevation Mapping with Uncertainty Estimates (2014)](https://doi.org/10.3929/ethz-a-010173654)：高程地图与不确定度建模背景；当前分位数内核不是论文融合方法的复现。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
