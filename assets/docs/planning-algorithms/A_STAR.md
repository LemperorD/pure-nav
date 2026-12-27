# A*：用启发式引导图搜索

> **核心原理概要：** A* 在非负代价图上以评价函数 \(f(v)=g(v)+h(v)\) 引导最佳优先搜索，其中 \(g(v)\) 为起点至节点 \(v\) 的已知最优代价，\(h(v)\) 为至终点的启发式估计。当 \(h(v)\) 满足可采纳性（不高于真实剩余代价）与一致性条件时，A* 在显著减少扩展节点数的同时保证求得全局最优路径。

## 先读来源：论文与实现关系

- [P. E. Hart, N. J. Nilsson & B. Raphael, A Formal Basis for the Heuristic Determination of Minimum Cost Paths (1968)](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf)：作者机构托管的原始论文。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 `astar` 和 `astar_bspline` 产品。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；本仓库配置键与经典算法设计量分开说明，不为追求统一而改名。

当前配置：[`src/navigation/nav_common/planner/backends/astar/config.yaml`](../../../src/navigation/nav_common/planner/backends/astar/config.yaml)（带样条平滑版见 [`astar_bspline/config.yaml`](../../../src/navigation/nav_common/planner/backends/astar_bspline/config.yaml)）。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `frequency_hz` | `10` | 规划期望频率 Hz；实际触发由调度线程决定。 |
| `validity_s` | `0.5` | 输出路径/轨迹的有效时长 s。 |
| `max_cell_age_s` | `1.0` | 地表单格允许的最大观测年龄 s。 |
| `cruise_speed_mps` | `0.5` | 生成参考时间轴所用的巡航速度 m/s。 |
| `smoothing_samples` | `100` | `astar_bspline` 后端样条重采样点数（纯 `astar` 不做平滑）。 |
| `h(v)`（数学量） | 可采纳下界 | 到终点的剩余代价估计，需与边代价 \(c(u,v)\ge 0\) 同单位。 |
| `w`（数学量） | 原版取 `1` | 若采用 \(f=g+w\cdot h\) 且 \(w>1\)，属于加权变体，不再保证严格最短。 |

### 概括性的调参顺序

先固定网格分辨率、车体足迹和地形代价单位，再按底盘能力设置 `cruise_speed_mps` 与 `max_cell_age_s`；评估搜索效率时比较展开节点数与路径代价，不要只看外观。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | `PlanningInput`：由 `TerrainMap.surface` 经 `TerrainGuard` 生成的二维非负代价图 \(G=(V,E)\)、起终点、车体能力与启发式 \(h\)。 |
| 输出 | 带任务身份、地形版本和有效期的 `Trajectory`（`astar_bspline` 额外做 B 样条平滑并在复核失败时回退至安全折线）。 |

$$
g(v) \leftarrow \min\bigl(g(v),\ g(u)+c(u,v)\bigr),\qquad
f(v)=g(v)+h(v),
$$

$$
h(v)\le h^*(v)\ \text{（可采纳性）},\qquad
h(u)\le c(u,v)+h(v)\ \text{（一致性）}.
$$

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`max_cell_age_s` 参与 `TerrainGuard` 过滤陈旧格子，`cruise_speed_mps` 决定沿搜索折线分配相对时间的步长；在图搜索内部，边代价 \(c\) 与启发函数 \(h\) 决定优先队列排序 \(f=g+h\)。若对启发项乘以 \(w>1\)，搜索会更快扑向目标，但不再保留原版 A* 的严格最优保证。

A* 在已走代价之外估计离目标还有多远。启发式减少搜索，但不能任意放大，否则“更快找到”与“找到最优”之间的关系会变化。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 核心模型


$$
\begin{aligned}
f(n)&=g(n)+h(n),\\
g(n)&=\text{从起点到节点 n 的当前最好已知代价},\\
h(n)&=\text{从节点 n 到目标的剩余代价估计}.
\end{aligned}
$$


h 可采纳表示不高估真实最优剩余代价；一致性要求 h(u)≤c(u,v)+h(v)。在非负边、正确停止与必要重开等条件下可以获得相应最优性保证；不能只看到 f=g+h 就声称任何实现都最优。

## 2. 启发式必须与移动规则匹配

四邻接等代价网格可用 Manhattan 距离；允许对角移动且代价为 √2 时，可用 octile 距离；欧氏距离也常可作为较弱下界。若边代价还包含非负地形惩罚，可先忽略惩罚构造距离下界。


$$
h_{\mathrm{octile}}=\max(d_x,d_y)+(\sqrt 2-1)\min(d_x,d_y).
$$


距离以格为单位时，边代价与 h 都要使用同一尺度；以米为单位时乘分辨率。对任意移动规则盲用 Manhattan 可能高估。

## 3. 计算流程与例子

初始化 g(start)=0 → 按 f 弹出节点 → 对合法邻边松弛 → 更新 parent 与队列 → 目标被正确确定后回溯。h=0 时退化为 Dijkstra；h 准确时更集中搜索目标方向。

例如 dx=3、dy=2，在八邻接空图中的最短距离为 1+2√2≈3.83 格；Manhattan 给 5，欧氏给 √13≈3.61。前者对于该移动模型高估，后者是下界。

## 4. 与 JPS 的关系

A* 定义启发式搜索框架；JPS 利用规则网格的对称结构减少需要显式展开的节点。A* 也可以直接使用非均匀地形边代价，而经典 JPS 剪枝的保证不能自动推广到任意代价图。

## 5. 感知与失败边界

A* 不要求三维地图，要求的是可靠的节点、边与代价查询。车体几何和方向不在状态里时，求得的点路径可能无法执行。未知策略、角点规则与有效期限是输入合同的一部分。

用相同图比较 h=0 与 h≠0 的代价及展开数；构造墙、窄门和非均匀代价，检查重开及终止条件。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 图构建与可通行判定 \(\mathcal{V}_{\mathrm{free}} = \{v \mid c_{\mathrm{map}}(v) < 253\}\) | \(c_{\mathrm{map}}(v)\) 为栅格内部代价值，253 为膨胀障碍阈值（`kBlockedCost`） | `src/navigation/nav_common/planner/factory.cpp`、`src/navigation/planner/astar/src/astar_algorithm.cpp` | `Planner::plan`、`astar_planner::generatePath`、`free(x, y)` | `factory.cpp` 先经 `TerrainGuard::point` 检查足迹，将不可行格设为 `254`、可行格写入 `min(252, traversal_cost)`；`generatePath` 仅以 `< 253` 判自由，未将 `traversal_cost` 计入边权 |
| 评价函数 \(f(v) = g(v) + h(v)\) | \(g(v)\) 为起点到 \(v\) 的已走代价，\(h(v)\) 为启发下界 | `src/navigation/planner/astar/src/astar_algorithm.cpp` | `Entry{f, g, id}`、`std::priority_queue<Entry> open` | `Entry::operator<` 按小顶堆排序（优先较小 `f`，`f` 相同时优先较大 `g` 倾向靠近终点，最后按 `id` 破平）；弹出时以 `current.g != distance[current.id]` 跳过过时队列项 |
| Octile 启发式 \(h(x,y) = \max(d_x, d_y) + (\sqrt{2} - 1)\min(d_x, d_y)\) | \(d_x = \lvert x - g_x\rvert,\ d_y = \lvert y - g_y\rvert\)（格数） | `src/navigation/planner/astar/src/astar_algorithm.cpp` | `heuristic(x, y)`、`diagonal` | `diagonal = std::sqrt(2.0)`，与 8 邻接单位正交步长 `1.0`、对角步长 \(\sqrt{2}\) 尺度严格匹配，满足一致性（可采纳且单调） |
| 邻边松弛与禁切角 \(g(v) \leftarrow \min\bigl(g(v),\ g(u) + c(u,v)\bigr)\) | \(c(u,v) \in \{1.0, \sqrt{2}\}\) 为相邻移动代价 | `src/navigation/planner/astar/src/astar_algorithm.cpp` | `generatePath` 主循环、`distance`、`parent` | 对角移动前强制检查 `(!free(x + dx, y) \|\| !free(x, y + dy))`，禁止单侧贴角斜穿；仅当 `candidate < distance[next]` 时更新 `distance`、`parent` 并入队 |
| 路径回溯与平滑/时间化 \(\tau_i = \tau_{i-1} + \lVert \mathbf{p}_i - \mathbf{p}_{i-1}\rVert / v_{\mathrm{cruise}}\) | \(\mathbf{p}_i\) 为世界系航点，\(v_{\mathrm{cruise}}\) 为限幅巡航速度 | `src/navigation/planner/astar/src/astar_algorithm.cpp`、`src/navigation/nav_common/planner/factory.cpp` | `Planner::plan`、`convert`、`BSplineOptimizer` | `generatePath` 输出格心 `(x + 0.5, y + 0.5)`；`convert` 将首尾替换为精确起终点并用 `TerrainGuard::segment` 复核；`astar_bspline` 在 `path.size() >= 8` 时平滑，失败则保留折线 |

## 仓库实现与配置

- [src/navigation/nav_common/planner/factory.cpp](../../../src/navigation/nav_common/planner/factory.cpp)
- [src/navigation/nav_common/planner/README.md](../../../src/navigation/nav_common/planner/README.md)

在 `config/navigation.yaml` 中选择 `algorithms.planner: astar` 或 `astar_bspline`，参数分别见 [`astar/config.yaml`](../../../src/navigation/nav_common/planner/backends/astar/config.yaml) 与 [`astar_bspline/config.yaml`](../../../src/navigation/nav_common/planner/backends/astar_bspline/config.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
