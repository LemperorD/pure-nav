# JPS：跳点剪枝与地形代价

> **一句话看懂：** 在大片空旷栅格上，A* 要一格一格把大量等价的直路斜路都塞进队列；**JPS（跳点搜索）会沿直线和对角线一口气“跳”到真正的障碍拐角（强迫邻居）才停下入队**，在规则空旷地图上比 A* 快出一个量级。

## 先读来源：论文与实现关系

- [D. Harabor & A. Grastien, Online Graph Pruning for Pathfinding on Grid Maps (2011)](https://users.cecs.anu.edu.au/~dharabor/data/papers/harabor-grastien-aaai11.pdf)：原始 JPS 论文，先确认剪枝假设。
- [JPS 本地 PDF](../research/papers/jps.pdf)：离线阅读。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入自有二维实现。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/navigation/nav_common/planner/backends/jps/config.yaml` ](../../../src/navigation/nav_common/planner/backends/jps/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `jps` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `10` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `validity_s` | `0.5` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |
| `max_cell_age_s` | `1.0` | 地形单格证据最大年龄 s；调大可减少拒绝，但会允许更旧的障碍信息。 |
| `cruise_speed_mps` | `0.5` | 路径时间参数化使用的巡航速度 m/s；增大意味着更短的段时间。 |
| `smoothing_samples` | `100` | 样条输出采样数；增加能细化离散检查但增加计算，不是连续无碰撞证明。 |

### 概括性的调参顺序

先验证足迹、角点穿越和未知区，再调巡航速度与新鲜度；性能问题用节点数与时间分布分析，不先放宽安全判据。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | `PlanningInput`：起始状态、目标、二维地形证据和车辆能力；内核可抽象为 G=(V,E)、非负边代价 c 和起终点 s,g。 |
| 输出 | 有序路径 π=[v₀,…,vₙ]；已接入产品还输出 `Trajectory` 的位姿、参考速度、相对时间和任务/地形版本。 |

<div class="equation">f(v)=g(v)+h(v)；均匀八邻域可用 h=D(dx+dy)+(D₂−2D)min(dx,dy)，D₂=√2D。</div>
<div class="equation">跳点剪枝压缩对称路径；当前非均匀地形代价处理不得直接继承经典均匀网格最优性。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`cruise_speed_mps` 影响输出 τ_k，不改变 JPS 的栅格最短路定义。`max_cell_age_s` 决定哪些边允许存在，`validity_s` 控制已输出路径能用多久。`smoothing_samples` 属于共用配置，纯 jps 路径不进行 B 样条平滑。

JPS 不通过加粗地图来加速，而是在规则网格上跳过许多具有对称替代路径的中间节点。它仍需要检查跳跃经过的区域，不是可以跨过障碍。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 对称路径为何可以剪枝

在均匀代价网格里，若两种移动顺序到达同一位置、总代价相同，就没必要逐一展开所有顺序。JPS 根据进入节点的方向保留自然邻居，并在障碍破坏对称性时保留强制邻居。


$$
f(n)=g(n)+h(n),\qquad
\operatorname{Jump}(n,\mathbf d)\longrightarrow\text{目标、跳点或停止条件}.
$$


经典剪枝依赖规则网格及代价假设。加入地形风险后，原本对称的两条路可能不等价，不能把经典证明直接用于任意扩展实现。

## 2. 跳点搜索过程

1. 起点作为候选，用 A* 类优先级选择扩展节点。
2. 根据父节点方向确定自然/强制邻居。
3. 沿每个合法方向跳跃查询，累加距离和实现定义的代价。
4. 对跳点后继松弛，记录父节点；找到目标后恢复几何路径。
5. 做角点与车体足迹的独立复核，再生成输出轨迹。

例如一条空走廊，中间许多节点不改变下一步选择，可少展开；遇到障碍开口，强制邻居保留绕行决策。加速收益随场景结构变化，不能给出脱离数据的固定倍数。

## 3. 本工程怎样把感知变成输入

`TerrainGuard` 先检查支撑、地形类型、法向、坡度、台阶、落差、净高、年龄与保守车体足迹。只有通过者进入代价图，地形 `traversal_cost` 截断映射到内部数值。

当前内核有非均匀代价处理及测试，但没有因此获得任意加权网格上的经典 JPS 最优性证明。注释中提到 Theta* 也不表示它实际执行 Theta* 搜索。

## 4. 角点与轨迹输出

内核允许某些单侧阻塞的对角连接，适配插入可用正交格绕开贴角，再复核连续线段。精确起终点与格中心不是同一个目标；适配保留实际起终点，避免频繁重规划把机器人拉回本格中心。

输出时间主要由路径段长度与巡航速度生成，不是硬加速度约束下的最优时间规划。二维后端支持 GoTo/ReturnToSupply/Hold，拒绝多层、Passage/Overhang 等未支持任务。

## 5. 参数与验收

`cruise_speed_mps` 影响时间参考；`max_cell_age_s` 控制证据新鲜度；分辨率和车体余量决定可行空间。分别测试角点、窄门、加权带、离格中心起点以及失效证据，比较可达性、代价和耗时。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 优先队列排序键 \(f(n) = g(n) + h(n)\) | \(g(n)\) 为起点到跳点 \(n\) 的累计代价，\(h(n)\) 为启发估计 | `src/navigation/planner/jps/src/jps_algorithm.cpp`、`include/jps_planner/jps_node.hpp` | `JPSAlgorithm::generatePath`、`SearchNode`、`JPSState::open_list_` | `Comp` 按 `a->f > b->f` 构造小顶堆；节点通过 `unique_ptr` 存在 `nodes_` 中保证 `parent` 指针稳定，弹出后标记 `closed = true` |
| 欧氏启发与段长代价 \(h = w_h\sqrt{\Delta x^2 + \Delta y^2}\)、\(d = w_e\sqrt{\Delta x^2 + \Delta y^2}\) | \(w_h\) 为启发权重，\(w_e\) 为几何距离权重 | `src/navigation/planner/jps/src/detail/jps_obstacle.cpp`、`include/jps_planner/jps_node.hpp` | `JPSAlgorithm::heuristic`、`JPSAlgorithm::euclideanCost`、`JPSConfig` | 默认 `w_heuristic_cost = 1.0`、`w_euc_cost = 1.0`；使用 `std::hypot` 保证 8 连通网格下欧氏下界可采纳 |
| 地形加权代价 \(s(c) = \frac{(26 + 0.9c)^2}{252^2},\ t(c) = w_t\, s(c)\) | \(c \in [0, 252]\) 为原始 costmap 值，\(w_t\) 为地形权重 | `src/navigation/planner/jps/src/detail/jps_obstacle.cpp`、`src/navigation/planner/jps/src/detail/jps_jump.cpp` | `scaledCost`、`traversalCost`、`jump(..., acc)` | 默认 `w_traversal_cost = 10.0`；`jump` 沿方向推进时逐格累加 `acc += traversalCost(c, getCost(s, nx, ny))`，非均匀代价下不再保留经典 JPS 严格最优性证明 |
| 步进许可与单侧贴角规则 \((x+dx, y) \lor (x, y+dy)\) 可通行 | \((dx, dy) \in \{-1,0,1\}^2\) 为单位步方向 | `src/navigation/planner/jps/src/detail/jps_obstacle.cpp`、`src/navigation/planner/jps/src/jps_algorithm.cpp` | `isTraversable`、`isObstacle`、`canStep`、`detourCornerHuggingDiagonals` | `INSCRIBED_COST = 253`、`UNKNOWN_COST = 255`（由 `allow_unknown` 控制）；`canStep` 允许单侧贴障碍斜穿以配合 JPS 裁剪，随后由 `detourCornerHuggingDiagonals` 在路径层改写为正交绕角 |
| 自然邻居裁剪与强制邻居检测 | 水平 \(\mathrm{obs}(x,y\pm 1)\land\neg\mathrm{obs}(x+dx,y\pm 1)\)；垂直/对角同理 | `src/navigation/planner/jps/src/detail/jps_neighbor.cpp` | `pruneNeighbors`、`hasForcedNeighbor`、`hasForcedNeighborHoriz` / `Vert` / `Diag` | 有父节点时先按归一化方向 `(pdx, pdy)` 保留自然方向，再附加强制邻居方向；对角跳跃内部通过水平/垂直递归 `jump` 判定分量跳点 |
| 跳点松弛 \(g_{\mathrm{new}} = g(u) + \mathrm{acc} + d(u, v)\) | `acc` 为跳跃段累计地形代价，\(d(u,v)\) 为欧氏段长 | `src/navigation/planner/jps/src/jps_algorithm.cpp`、`src/navigation/planner/jps/src/detail/jps_jump.cpp` | `identifySuccessors`、`generatePath`、`backtracePath` | 对非闭节点若 `tentative_g < succ->g`，更新 `g/h/f/parent` 并入队；注意 `jump` 对角分量探测分支使用 `dummy_h` / `dummy_v`，对角点处 `acc` 仍为实际直线/对角累计值 |

## 仓库实现与配置

- [src/navigation/planner/jps/src/jps_algorithm.cpp](../../../src/navigation/planner/jps/src/jps_algorithm.cpp)
- [src/navigation/nav_common/planner/factory.cpp](../../../src/navigation/nav_common/planner/factory.cpp)
- [src/navigation/nav_common/terrain_guard.hpp](../../../src/navigation/nav_common/terrain_guard.hpp)

选择 `algorithms.planner: jps`，配置见 [jps/config.yaml](../../../src/navigation/nav_common/planner/backends/jps/config.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
