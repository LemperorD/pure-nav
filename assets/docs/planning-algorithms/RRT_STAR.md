# RRT*：用重连逐步改善采样路径

> **一句话看懂：** 普通 RRT 只管“尽快连通”，长出来的树常常弯弯绕绕；**RRT*** 在每次长出新节点后，都会顺手检查周围一圈老邻居——先给新节点挑个累计路程最短的父节点，再看邻居改走新节点会不会更近（**重连 Rewire**），样本越多越逼近全局最优。

## 先读来源：论文与实现关系

- [S. Karaman & E. Frazzoli, Incremental Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/abs/1005.0416)：RRT* 的原始理论工作。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：原理对比，未接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


本仓库尚无对应产品和经核验的作者代码参数映射，以下仅为数学设计量；不把教学符号伪装成上游 YAML 名称。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `γ,η` | `理论/工程选择` | 邻域半径系数和最大扩展长度。 |
| `d` | `状态维数` | 进入 (log n/n)^(1/d) 的维数。 |
| `n` | `树节点数` | 随扩树增长，改变邻域大小。 |
| `c(u,v)` | `可加代价` | 选父、重连和最终评价必须一致。 |

### 概括性的调参顺序

先复用已验证的 RRT 碰撞模型，再设置邻域策略、重连预算；同时报告首解时间和达到指定代价的时间。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 与 RRT 相同，另有可加路径代价、邻域策略和重连操作。 |
| 输出 | 随预算改善的可行路径与代价曲线；当前无工厂，不能填写 rrt_star 期待启动。 |

<div class="equation">r_n=min(γ(log n/n)^(1/d),η) 是经典半径型邻域形式；在可连通邻域中选使 g(parent)+c 最小的父节点，再尝试重连。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

d 为状态空间维数，n 为节点数，γ 与自由空间体积/理论条件相关；固定半径实现不能不加说明继承所有渐近最优性结论。这里保留论文数学符号，不虚构上游配置文件。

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

## 公式与代码逐项对应

> **实现定位说明：** 本页算法在仓库中仅作**理论与渐近最优采样对比**，`src/navigation/nav_common/planner/factory.cpp` 的 `supported()` 列表与 `src/` 中均不存在 `rrt_star` 工厂后端。仓库在离散图搜索上直接保证网格最短路松弛，在连续空间上通过迭代轨迹优化（MPPI、B 样条、MINCO）而非树重连逐步改善路径代价。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件（最接近等价实现） | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 邻域半径缩减 \(r_n = \min\bigl(\gamma(\frac{\log n}{n})^{1/d},\ \eta\bigr)\) | \(n\) 为当前树节点数，\(d\) 为状态维数 | `src/navigation/planner/jps/src/jps_algorithm.cpp`、`src/navigation/planner/mppi/src/mppi.cpp` | `identifySuccessors`、`sampleMppi` (`mppi_noise_std_mps`) | 仓库无随节点数动态缩放的连续球形邻域搜索；JPS 每次展开最多 8 个方向上的跳点后继，MPPI 每次在固定高斯标准差 `noise_std_mps` 下对当前 `nominal` 速度序列重采样 |
| 最优父节点选择与树重连 \(g(\mathbf{q}_{\mathrm{new}}) + c(\mathbf{q}_{\mathrm{new}}, \mathbf{q}) < g(\mathbf{q})\) | \(g(\mathbf{q})\) 为起点至节点累计代价，\(c\) 为边代价 | `src/navigation/planner/jps/src/jps_algorithm.cpp`、`src/navigation/planner/mppi/src/mppi.cpp` | `JPSAlgorithm::generatePath` (`tentative_g < succ->g`)、`weightedMean` | 图搜索中由 `tentative_g < succ->g` 直接更新 `succ->parent` 实现类似松弛；连续层由 `weightedMean` 按 `exp((minimum - cost) / temperature)` 多轮迭代更新参考轨迹，或由 `BSplineOptimizer::optimize` / `MincoOptimizer::optimize` 连续降低目标泛函 |
| 可加路径代价 \(c(\mathbf{u}, \mathbf{v})\) 与动力学/避障评价 | 选父与重连共享一致的可加代价度量 | `src/navigation/planner/jps/src/detail/jps_obstacle.cpp`、`src/navigation/planner/minco/thirdparty/pb_minco_smoother/minco_optimizer.hpp` | `traversalCost` + `euclideanCost`、`MincoOptimizer::computeCostAndGradient` | JPS 阶段累计欧氏距离与地形加权代价；连续轨迹阶段则用平滑能量、ESDF 避障软惩罚（`positiveSmoothedL1`）及速度/加速度惩罚评价整条轨迹，最终统一经 `grid_local.cpp` 的 `safe()` 做 3D 与动态碰撞复核 |

## 仓库实现与配置

当前没有可选择的产品；本页用于理解算法取舍与后续设计。

没有 `rrt_star` 工厂产品；本页与 RRT 分开，避免混用两者保证。

返回[算法目录](../learning/ALGORITHMS.md)。
