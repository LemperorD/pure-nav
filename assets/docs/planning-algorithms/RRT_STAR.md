# RRT*：用重连逐步改善采样路径

> **实现状态：原理对比，未接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

RRT* 在 RRT 扩树基础上加入邻域选父与重连。它改善的是树上路径代价，不会自动补上错误或缺失的碰撞模型。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 新节点怎样选择父节点

先用采样与局部连接得到 q_new，再查询邻域 N。对可合法连接的候选父节点 q，比较到达代价 g(q)+c(q,q_new)，选择最优者。


$$
\begin{aligned}
\operatorname{parent}(\mathbf q_{\mathrm{new}})&=
\underset{\mathbf q\in\mathcal N_{\mathrm{valid}}}{\arg\min}\left[g(\mathbf q)+c(\mathbf q,\mathbf q_{\mathrm{new}})\right],\\
g(\mathbf q_{\mathrm{new}})+c(\mathbf q_{\mathrm{new}},\mathbf q)&<g(\mathbf q)
\quad\Longrightarrow\quad\text{尝试重连}.
\end{aligned}
$$


重连后需要维护后代代价与树结构，防止循环。每次候选连接都可能需要昂贵的足迹碰撞检查。

## 2. 邻域大小为何重要

过小邻域改善机会少，过大则连接开销高。经典渐近最优性结论依赖采样、空间、连接半径或近邻数量随节点数变化等条件，不是固定开销下每次都返回最优。

一个局部绕障树可能先给出很长路径；新节点提供更短合法连接后，重连改善若干后续节点。第一次找到解的时刻和达到某代价阈值的时刻是不同指标。

## 3. 与地形和运动学的关系

需要明确代价可加性、局部连接可行性及完整状态约束。坡度、风险或动态障碍进入代价/约束后，必须检查原有证明假设是否仍成立；动态 O(t) 往往需要时间作为状态。

当前项目没有可供 RRT* 直接调用的完整连续地形状态空间。应先确定本车接地面、方向与扫掠查询，再实现采样器。

## 4. 参数与验证

记录样本数、邻域策略、碰撞查询次数、首解时间和随预算变化的最好代价。跨种子统计，不能只挑一条漂亮曲线。超时、内存限制与未找到解应与不可达分开表示。

## 仓库实现与配置

当前没有可选择的产品；本页用于理解算法取舍与后续设计。

没有 `rrt_star` 工厂产品；本页与 RRT 分开，避免混用两者保证。

## 论文与进一步阅读

- [S. Karaman & E. Frazzoli, Incremental Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/abs/1005.0416)：RRT* 的原始理论工作。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
