# JPS：跳点剪枝与地形代价

> **实现状态：已接入自有二维实现。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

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

## 仓库实现与配置

- [src/navigation/planner/jps/src/jps_algorithm.cpp](../../../src/navigation/planner/jps/src/jps_algorithm.cpp)
- [src/navigation/nav_common/planner/factory.cpp](../../../src/navigation/nav_common/planner/factory.cpp)
- [src/navigation/nav_common/terrain_guard.hpp](../../../src/navigation/nav_common/terrain_guard.hpp)

选择 `algorithms.planner: jps`，配置见 [jps/config.yaml](../../../src/navigation/nav_common/planner/backends/jps/config.yaml)。

## 论文与进一步阅读

- [D. Harabor & A. Grastien, Online Graph Pruning for Pathfinding on Grid Maps (2011)](https://users.cecs.anu.edu.au/~dharabor/data/papers/harabor-grastien-aaai11.pdf)：原始 JPS 论文，先确认剪枝假设。
- [JPS 本地 PDF](../research/papers/jps.pdf)：离线阅读。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
