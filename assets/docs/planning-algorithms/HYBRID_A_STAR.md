# Hybrid A*：把朝向和运动学放进搜索

> **一句话看懂：** 普通 A* 把车当成能原地任意转向的质点，对带最小转弯半径的车（如阿克曼/差速车）可能搜出根本拐不过去的死弯；Hybrid A* 把**车头朝向 \(\psi\) 也放进搜索状态**，用符合运动学的圆弧基元向外扩展。

## 先读来源：论文与实现关系

- [D. Dolgov et al., Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments (2010)](https://doi.org/10.1177/0278364909359210)：相关原始工作，注意车辆模型与本车差异。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：扩展方向，未接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


本仓库尚无对应产品和经核验的作者代码参数映射，以下仅为数学设计量；不把教学符号伪装成上游 YAML 名称。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `L` | `实车标定` | 自行车模型轴距 m；全向底盘需换模型。 |
| `δ_max` | `实车能力` | 转角上限 rad，决定最小转弯半径 L/tanδ_max。 |
| `Δx,Δy,Δψ` | `离散策略` | 位置桶 m 与朝向桶 rad。 |
| `原语时长/积分步长` | `设计给定` | 影响连接距离、误差和碰撞检查密度。 |
| `倒车/换向/转向代价` | `设计给定` | 可行路径间的偏好，不改变物理可行性。 |

### 概括性的调参顺序

先选择适合底盘的运动模型，再调转弯半径和积分步长，之后调朝向分桶与搜索预算，最后调倒车/换向偏好。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 连续位姿 q=(x,y,ψ)、车辆模型、离散状态桶、控制原语及方向相关足迹查询。 |
| 输出 | 连续可连接位姿序列及方向；当前未接入工厂，也没有对应配置文件。 |

<div class="equation">q̇=[v cosψ,v sinψ,v tanδ/L]ᵀ；状态键为 floor(x/Δx),floor(y/Δy),floor(ψ/Δψ)。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

L、δ、Δψ 是本文建模符号，不冒充某个开源实现的参数键。对全向底盘使用自行车原语会错误禁止侧移；转角/步长改变可达边，代价权重只改变偏好。

对于不能侧移的车辆，二维点路径不一定能跟踪。Hybrid A* 在连续位姿上用运动学推进，同时用离散状态桶组织搜索。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 状态与运动原语

典型车辆状态 q=[x,y,ψ]，控制为速度 v 与转角 δ，轴距 L。自行车模型为：


$$
\dot x=v\cos\psi,\qquad\dot y=v\sin\psi,\qquad
\dot\psi=\frac{v\tan\delta}{L_{\mathrm{wheelbase}}}.
$$


给定一小段前/后向运动与有限转角选择，积分得到连续后继；再按 x/y/yaw 分桶判断搜索状态。它与在二维 A* 路径上事后补航向不同，转向能力在搜索时就影响可达性。

## 2. 路径代价与启发式

代价可包含长度、倒车、换挡、转向与障碍偏好；这些偏好不是运动学可行性的替代。启发式可能组合忽略障碍的运动学下界与忽略运动学的地图距离；组合是否仍是下界需逐一论证。

目标附近可尝试满足车辆模型的解析连接，但整个连接仍需碰撞检查。有限状态桶合并不同连续状态后，理论与分辨率折中不同于普通有限图 A*。

## 3. 感知合同如何变化

需要 B(x,y,ψ) 的方向相关碰撞查询，矩形车体长宽、余量及扫掠检查；在坡面还需按车头方向区分纵坡/横坡与接地姿态。单个二维“可走格”不够表达这些差异。

例如长 1 m、宽 0.5 m 的车在 0.7 m 窄道可能沿纵向进入，旋转 90° 却不可行。当前外接圆包围方形的检查会保守拒绝一些这种情况。

## 4. 计算流程与局限

弹出最低代价候选 → 积分运动原语 → 检查连续扫掠 → 更新离散桶代价 → 尝试目标连接。yaw 桶太粗会丢路径，太细增加搜索；原语太长容易跨过窄结构，太短增加节点。

它仍不是包含轮胎滑移与完整动力学的最优控制。对于全向底盘，必须重新选择适合本车的运动原语，不应无必要地强加汽车不能侧移的约束。

## 5. 扩展验收

先做平地停车与窄道转向，再加入坡向能力。比较不同分桶和原语长度的可达性、计算预算与执行误差；实现前先补足方向相关地形查询。

## 公式与代码逐项对应

> **实现定位说明：** 本页算法在仓库中仅作**理论与运动学扩展方向对比**，`src/navigation/nav_common/planner/factory.cpp` 的 `supported()` 列表与 `src/` 中均不存在 `hybrid_astar` 工厂后端。当前项目面向全向底盘，采用“2D 位置格搜索 + 连续平滑/轨迹优化 + 任意航向包络复核”替代 \((x, y, \psi)\) 三维状态搜索。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件（最接近等价实现） | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 连续位姿状态与运动学积分 \(\dot{x}=v\cos\psi,\ \dot{y}=v\sin\psi,\ \dot{\psi}=\frac{v\tan\delta}{L_{\mathrm{wheelbase}}}\) | \(\mathbf{q}=(x,y,\psi)\) 为带朝向位姿，\(\delta\) 为前轮转角 | `src/navigation/planner/jps/src/jps_algorithm.cpp`、`src/navigation/planner/grid_local/src/grid_local.cpp` | `JPSAlgorithm::generatePath`、`localPlanImpl` | 仓库未建模阿克曼/非完整运动原语积分，搜索状态仅含平面格坐标 `(x, y)`；全向航向与到点朝向对齐在 `localPlanImpl` 末端与控制器（`omni_pid` / `mpc`）中解耦执行 |
| 离散状态桶去重 \(\bigl(\lfloor x/\Delta x\rfloor,\ \lfloor y/\Delta y\rfloor,\ \lfloor \psi/\Delta\psi\rfloor\bigr)\) | 将连续状态映射到离散搜索节点以剪枝重复扩展 | `src/navigation/planner/jps/include/jps_planner/jps_node.hpp` | `JPSState::node_position_` | 仅按二维栅格线性索引 `sy * size_x + sx` 去重，不包含航向角 \(\psi\) 分桶，因此无转角分辨率与多朝向重入问题 |
| 方向相关足迹查询 \(B(x, y, \psi)\) 与连续扫掠 | 矩形车体随航向旋转时的地形/体素碰撞检查 | `src/navigation/nav_common/terrain_guard.hpp`、`src/navigation/planner/grid_local/src/grid_local.cpp` | `TerrainGuard::point`、`VolumeGuard::terrainPoint`、`VolumeGuard::point`、`segment` | 以任意航向保守外接圆盘半径 \(R = \frac{1}{2}\sqrt{L^2+W^2} + m_{\mathrm{safe}}\)（或旧版外接方形）代替按 \(\psi\) 旋转矩形查询，并用 `segment`（`0.25 * resolution` 步长）完成连续扫掠 |
| 解析连接与曲线后平滑 | Hybrid A* 在目标附近用 Reeds-Shepp/Dubins 连接并配合梯度平滑 | `src/navigation/planner/ego_planner/src/ego_planner.cpp`、`src/navigation/planner/minco/src/minco.cpp`、`src/navigation/planner/minco/src/minco_opt.cpp` | `egoSmoothPath`、`sampleMinco`、`sampleMincoOptimized` | 在 JPS 2D 引导折线上由 EGO 反弹三次 B 样条或 MINCO 五次最小 Jerk 求解器（含两阶段 L-BFGS）生成连续平滑平面轨迹，不要求受限转弯半径解析曲线 |

## 仓库实现与配置

当前没有可选择的产品；本页用于理解算法取舍与后续设计。

当前不能填 `hybrid_astar`；现有二维 `TerrainGuard` 与产品接口需扩展后才能支持上述查询。

返回[算法目录](../learning/ALGORITHMS.md)。
