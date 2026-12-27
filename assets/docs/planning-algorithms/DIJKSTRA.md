# Dijkstra：非负代价图上的最短路

> **核心原理概要：** Dijkstra 算法在边权非负的加权图上按最小累计代价 \(g(v)\) 贪心扩展节点，保证目标节点首次出队时获得全局最短路径。因其不使用目标启发信息（等价于 \(h\equiv 0\) 的 A*），常作为图搜索最优性与扩展效率的理论基线。

## 先读来源：论文与实现关系

- [E. W. Dijkstra, A Note on Two Problems in Connexion with Graphs (1959)](https://doi.org/10.1007/BF01386390)：原始最短路论文。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：原理对比，未提供独立产品。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


本仓库尚无对应产品和经核验的作者代码参数映射，以下仅为数学设计量；不把教学符号伪装成上游 YAML 名称。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `c(u,v)` | `≥0` | 边代价，单位由长度/时间等目标定义。 |
| `G,s,g` | `任务给定` | 图及起终点；连通性与碰撞模型决定可达性。 |
| `搜索预算` | `工程选择` | 终止预算耗尽与严格不可达要分开。 |

### 概括性的调参顺序

先固定网格、足迹和代价单位，以 Dijkstra 为最短路基线；再验证 A* 启发式下界，比较展开节点而非只比较一条路径外观。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 有限图 G=(V,E)、c:E→R≥0、起终点；A* 另外接收启发式 h:V→R≥0。 |
| 输出 | 最短路径、代价或搜索失败；当前无独立工厂，因此没有可直接填写的 YAML 参数。 |

<div class="equation">松弛：g(v)←min(g(v),g(u)+c(u,v))；Dijkstra 优先键 g，A* 优先键 g+h。</div>
<div class="equation">h(v)≤h*(v) 是可采纳性；一致性为 h(u)≤c(u,v)+h(v)。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

本页 h、c、分辨率与预算是数学/设计量，没有已核实的上游代码配置键。加权 f=g+w·h 中 w>1 会改变最优性条件，不能将更快搜索直接称为原版 A* 同等保证。

Dijkstra 是理解 A* 与 JPS 的基础：反复扩展当前已知到达代价最小的节点。它求解的是所定义图上的最短路，图的构造决定机器人运动是否可行。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 把地图变成图

令 G=(V,E)，V 是可行栅格或拓扑状态，边 (u,v) 的代价 c(u,v) 非负。求从起点 s 到目标 g 的路径，使 Σc 最小。车体足迹、未知区和地形限制应先进入节点与边的可行性。


$$
\begin{aligned}
D(s)&=0,\qquad D(v)=+\infty\quad(v\ne s),\\
D(v)&\leftarrow\min\{D(v),D(u)+c(u,v)\}.
\end{aligned}
$$


边代价可包括距离及非负地形代价，但单位与尺度要一致。存在负边时，已确定节点的最优性可能被后来路径推翻，本算法条件不成立。

## 2. 计算流程

1. 起点加入按 dist 排序的优先队列。
2. 弹出当前最小有效项；若重复旧项则跳过。
3. 松弛相邻可行边，把改善后的候选加入队列。
4. 当目标以最小有效项被确定时结束，沿 parent 回溯；队列耗尽则不可达。

仅第一次“发现目标”还不能结束，因为当前发现路径未必最短。动态地图改变边代价后，旧搜索结果需要重算或专门的增量算法。

## 3. 一个非均匀代价例子

s→a 代价 2，a→g 代价 8；s→b 代价 5，b→g 代价 1。先找到经 a 的 10 不表示最优；继续扩展 b 后得到 6。最少格数、几何距离最短和代价最小是三个不同目标。

## 4. 感知要求与规模

算法只需图与边代价，不要求点云或 ESDF。地图分辨率变细会增加节点；八邻接对角线还需要明确能否切角、是否复核连续车体运动。简单网格最短路不包含转弯半径、加速度或动态避障时间。

二叉堆实现常见复杂度为 O((V+E)logV)。无启发式时可能探索许多与目标方向无关的区域；优点是行为直接，可作为小地图上的最优代价对照。

## 5. 验证方法

手工构造可达、断路、不同代价和重复队列案例；把结果与穷举小图比较。先保证图模型正确，再讨论搜索速度。

## 公式与代码逐项对应

> **实现定位说明：** 本页算法在仓库中仅作**理论对比与最短路基线参考**，`src/navigation/nav_common/planner/factory.cpp` 的 `supported()` 列表与 `src/` 中均不存在独立的 `dijkstra` 工厂后端。下表给出各理论公式与仓库中最接近的图搜索机制（`astar_planner::generatePath` 令 \(h \equiv 0\) 时的等价结构）的对应关系。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件（最接近等价实现） | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 图与非负代价初始化 \(D(s)=0,\ D(v)=+\infty\ (v\ne s)\) | \(s\) 为起点，\(D(v)\) 为最短路距离估计 | `src/navigation/planner/astar/src/astar_algorithm.cpp`、`src/navigation/nav_common/planner/factory.cpp` | `astar_planner::generatePath`、`distance`、`Planner::plan` | `factory.cpp` 经 `TerrainGuard::point` 过滤后构造栅格 `costs`；`generatePath` 用 `std::vector<double> distance(costs.size(), infinity())` 与 `distance[start] = 0` 完成等价初始化 |
| 无启发优先队列排序 \(f(v) = g(v)\ (h \equiv 0)\) | 按当前已知最小累计代价 \(g(v)\) 弹出节点 | `src/navigation/planner/astar/src/astar_algorithm.cpp` | `Entry{f, g, id}`、`std::priority_queue<Entry> open`、`heuristic` | 仓库实际实现采用 Octile 启发 `f = g + heuristic(x, y)`；若将 `heuristic(x, y)` 设为 `0`，则 `Entry` 严格按 `g` 排序，并通过 `current.g != distance[current.id]` 跳过堆中过时项，行为即退化为 Dijkstra |
| 邻边松弛 \(D(v) \leftarrow \min\bigl(D(v),\ D(u) + c(u,v)\bigr)\) | \(c(u,v) \ge 0\) 为非负边权 | `src/navigation/planner/astar/src/astar_algorithm.cpp` | `generatePath` 主循环、`parent` | 8 邻接扩展，正交步长 `1.0`、对角步长 `std::sqrt(2.0)`，禁止对角切角 `(!free(x + dx, y) \|\| !free(x, y + dy))`；注意 `generatePath` 仅用 `costs < 253` 判自由，未将多级地形代价加入 `c(u,v)`（多级地形代价目前在 `jps_obstacle.cpp` 的 `traversalCost` 中累加） |
| 目标确定与路径回溯 | 首次以最小有效代价出队时回溯 `parent` | `src/navigation/planner/astar/src/astar_algorithm.cpp` | `generatePath`（`current.id == goal` 分支） | 非负边权下首次出队即保证最优，沿 `parent[id]` 逆向输出格心 `(x + 0.5, y + 0.5)` 后反转 |

## 仓库实现与配置

当前没有可选择的产品；本页用于理解算法取舍与后续设计。

当前用于解释搜索模型；不要在导航 YAML 中填写 `dijkstra`。

返回[算法目录](../learning/ALGORITHMS.md)。
