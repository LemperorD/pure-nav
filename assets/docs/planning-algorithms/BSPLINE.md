# B 样条优化：从 JPS 路径到平滑曲线

> **核心原理概要：** 离散图搜索（A*/JPS）生成的分段折线在拐点处存在一阶导数不连续。均匀 B 样条通过分段多项式基函数构造 \(C^{k-1}\) 连续轨迹，并具备**局部支撑性**与**凸包性质**：调整单个控制点仅影响相邻 \(k+1\) 个节点区间，使局部避障优化与曲率平滑能够高效解耦。

## 先读来源：论文与实现关系

- [M. G. Cox, The Numerical Evaluation of B-Splines (1972)](https://doi.org/10.1093/imamat/10.2.134)：基函数递推的数学基础，不是当前规划产品的完整来源声明。
- [C. de Boor, On Calculating with B-Splines (1972)](https://doi.org/10.1016/0021-9045(72)90080-9)：样条计算基础；当前优化目标以本地源码为准。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：公共库与 jps_bspline 产品已接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/navigation/nav_common/planner/backends/jps_bspline/config.yaml` ](../../../src/navigation/nav_common/planner/backends/jps_bspline/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `jps_bspline` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `10` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `validity_s` | `0.5` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |
| `max_cell_age_s` | `1.0` | 地形单格证据最大年龄 s；调大可减少拒绝，但会允许更旧的障碍信息。 |
| `cruise_speed_mps` | `0.5` | 路径时间参数化使用的巡航速度 m/s；增大意味着更短的段时间。 |
| `smoothing_samples` | `100` | 样条输出采样数；增加能细化离散检查但增加计算，不是连续无碰撞证明。 |

公共库额外参数（来自 [BSplineConfig](../../../src/common/bspline/include/bspline_optimizer/bspline_optimizer.hpp)，不是当前产品 YAML 的新增键）：

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `degree` | `7` | 曲线次数 p，与 Eigen 类型匹配；短路径可降低有效次数，不是自由改成任意值。 |
| `smoothness_weight` | `0.1` | 参数域二阶导平方积分权重。 |
| `distance_weight` | `1.0` | 相对原始航点的距离误差权重。 |
| `esdf_weight` | `100.0` | ESDF 软避障权重，仅在数据和开关都有效时作用。 |
| `max_iterations` | `200` | 梯度下降预算。 |
| `enable_gradient_descent` | `true` | 是否做几何优化。 |
| `enable_esdf` | `true` | 公共库请求使用 ESDF；当前产品不提供 ESDF 数据。 |
| `esdf_safe_distance` | `0.3` | 希望保留的障碍距离 m。 |
| `corridor_halfwidth` | `2.5` | 控制点可偏移走廊半宽，单位格元。 |
| `max_control_points` | `200` | 控制点数量配置，不能误当输出采样数量。 |

### 概括性的调参顺序

先确认 JPS 原路径可行，再以距离保持为主逐步增加平滑；最后加入可用的避障项，逐段复核，失败回退原路径。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | `PlanningInput`：起始状态、目标、二维地形证据和车辆能力；内核可抽象为 G=(V,E)、非负边代价 c 和起终点 s,g。，以及 JPS 初始路径和可选二维代价图。 |
| 输出 | 有序路径 π=[v₀,…,vₙ]；已接入产品还输出 `Trajectory` 的位姿、参考速度、相对时间和任务/地形版本。；优化统计包括初末代价、迭代数、曲率等。 |

<div class="equation">C(u)=Σ N_i,p(u)P_i，u∈[0,1]；控制点 P∈R^(2×M)。</div>
<div class="equation">J=w_s∫‖C″(u)‖²du+w_dΣ‖C(u_i)−q_i‖²+w_eΣmax(0,d_safe−d(C(u)))²。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`smoothness_weight` 惩罚参数曲线二阶导，不直接代表真实时间加速度；`distance_weight` 防止曲线偏离原路径。`corridor_halfwidth` 是格元，必须乘地图分辨率才是米。`max_iterations` 与 `max_control_points` 控制开销；`smoothing_samples` 决定产品输出采样密度。

折线路径可行却可能包含尖角。B 样条用少量控制点表达连续曲线，优化其形状；曲线变平滑后仍必须重新检查碰撞和执行可行性。

## 在完整导航链路中的位置

本算法使用 \(\mathcal S_k\)、\(\mathbf g_k\) 和来自 \(\mathcal T_k,\boldsymbol\rho\) 的通行查询，生成几何路径 \(\boldsymbol\Gamma_k\) 或其候选。路径仍需复核和时间分配，才能形成给控制器的 \(\mathcal R_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 曲线由什么决定


$$
\begin{aligned}
\boldsymbol\gamma_{xy}(s)&=\sum_iN_{i,p}(s)\mathbf P_i^{xy},\\
N_{i,0}(s)&=\begin{cases}1,&t_i\le s<t_{i+1},\\0,&\text{其他},\end{cases}\\
N_{i,p}(s)&=\frac{s-t_i}{t_{i+p}-t_i}N_{i,p-1}(s)
+\frac{t_{i+p+1}-s}{t_{i+p+1}-t_{i+1}}N_{i+1,p-1}(s).
\end{aligned}
$$


\(\mathbf P_i^{xy}\) 是平面控制点，p 为次数，tᵢ 是结点；\(\boldsymbol\gamma_{xy}\) 是路径的 x/y 曲线，完整航向与时间参考需在轨迹生成时补齐。零分母项按基函数约定处理。控制点一般不是曲线必经过的路径点；结点重复会影响连续性。s 在此是曲线参数，不能未经时间标定就把对 s 的二阶导叫实际加速度。

## 2. 当前优化目标怎样组成

公共库计算曲线二阶导平方的采样均值 J_s、曲线到参考点的偏离平方和 J_d，以及可选距离场安全距离惩罚 J_e。有效项按各自初始基准归一化后加权。


$$
\begin{aligned}
J&=w_s\frac{J_s}{J_{s0}}+w_d\frac{J_d}{J_{d0}}+w_e\frac{J_e}{J_{e0}},\\
J_e&=\sum_j\max\{0,d_{\mathrm{safe}}-d(\boldsymbol\gamma_{xy}(s_j))\}^2.
\end{aligned}
$$


基准接近零的项有实现中的跳过条件。优化变量是中间控制点，端点固定。代价降低表示当前加权目标改善，不保证曲线在所有时间和所有足迹位置安全。

## 3. JPS+B 样条的工程流程

先用最新地形生成并检查 JPS 路径；路径足够长时拟合样条；在 `fit()` 后注入代价图；优化和采样；转换回世界坐标并复核足迹与线段。候选失败时回退到已检查 JPS 路径。

当前适配只对足够多节点的路径尝试平滑，源码条件为 `path.size() >= 8`。并非选了 `jps_bspline` 后每条短路径都执行优化。规划仍然是二维地形模型。

## 4. 数值与单位例子

若优化变量使用格坐标，1 个单位等于 resolution 米。把地图分辨率从 0.2 m 改到 0.1 m 时，不能沿用所有以格定义的安全距离而认为物理意义不变。若 \(\boldsymbol\gamma_{xy}(s)\) 切过拐角内侧，即使原折线每段安全也可能碰墙。

公共库有 ESDF 接口，当前导航适配并未从 ROG 注入三维 ESDF；不要把可选项写成运行中已启用的能力。

## 5. 参数与验证

`smoothing_samples` 控制输出采样密度，不是连续安全证明。用尖角、U 形障碍、窄道与短路径，比较偏离、曲率、优化失败和回退；再检查速度/加速度参考是否适合控制模型。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 弦长参数化与控制点重采样 \(u_i = \frac{s_i}{s_{\mathrm{total}}} \in [0,1]\) | \(s_i\) 为累积折线弧长，\(M\) 为控制点数，\(p=7\) 为样条次数 | `src/common/bspline/src/bspline_optimizer.cpp` | `BSplineOptimizer::fit`、`BSplineState::parameters`、`knots` | `path.size() < 8` 时退化为 2 控制点线性段；`>= 8` 时用 `Eigen::SplineFitting::Interpolate` 插值全部航点，再按弧长均匀选取 \(M = \min(\mathrm{max\_control\_points}, n_{\mathrm{pts}})\)（至少 8）个控制点并 `Eigen::KnotAveraging` |
| B 样条基函数与一/二阶导 \(\boldsymbol{\gamma}(u)=\sum_i N_{i,p}(u)\mathbf{P}_i\) | \(N_{i,p}(u), N'_{i,p}(u), N''_{i,p}(u)\) 为 \(p\) 次基及其导数 | `src/common/bspline/src/detail/basis.cpp`、`src/common/bspline/src/detail/cost_cache.cpp` | `BasisCache::findSpan`、`BasisCache::basisDerivsAt`、`BasisCache::buildCostCache` | 按 NURBS Book A2.3 `ndu` 表算法计算钳位节点区间上的基函数及 1/2 阶导；`buildCostCache` 预先离散化为带状稀疏行 `BandRow`（`smooth_sample=50`、`esdf_sample=200`、距离项降采样至至多 256 点） |
| 归一化多目标代价 \(J = w_s \frac{J_s}{J_{s0}} + w_d \frac{J_d}{J_{d0}} + w_e \frac{J_e}{J_{e0}}\) | \(J_s\) 为二阶导均值，\(J_d\) 为航点偏离平方和，\(J_e\) 为 ESDF 违反平方和 | `src/common/bspline/src/detail/cost_function.cpp`、`src/common/bspline/src/bspline_optimizer.cpp` | `evalTerms`、`evalCost`、`CostNormal`、`Weight` | 首尾控制点 `EndPoints` 固定，仅优化内部 \(M-2\) 个控制点；`J_s0, J_d0, J_e0 < 1e-12` 时跳过对应项归一化或置 `1.0`；仅 `grid_esdf_*` 全局路径会注入 `esdf_distance`，纯 `jps_bspline` / `astar_bspline` 不传 ESDF |
| 解析梯度与 ESDF 双线性插值 \(\nabla_{\mathbf{P}} J_e = -2\frac{w_e}{J_{e0}}\sum (d_{\mathrm{safe}}-d)\nabla d \cdot N\) | \(d(\mathbf{w})\) 为世界坐标有符号距离，\(\nabla d\) 为空间梯度 | `src/common/bspline/src/detail/cost_function.cpp`、`src/common/bspline/src/detail/esdf_utils.cpp` | `computeGradient`、`esdfDistanceAt`、`esdfGradientAt` | 格坐标 \(\mathbf{p}\) 经 `wx = px * esdf_res + esdf_ox` 转世界坐标后做双线性插值；若未传入 `esdf_gradient_x/y`，回退到步长 `esdf_res` 的中心差分 |
| 走廊盒约束共轭梯度下降 \(\beta_{\mathrm{PR}} = \max\bigl(0,\ \frac{\mathbf{g}_{\mathrm{new}}\cdot(\mathbf{g}_{\mathrm{new}}-\mathbf{g})}{\lVert\mathbf{g}\rVert}\bigr)\) | \(\mathbf{g}\) 为内部控制点梯度，\(\mathrm{corr}\) 为走廊半宽（格元） | `src/common/bspline/src/detail/gradient_descent.cpp` | `gradientDescent`、`evalclamped` | 采用回溯线搜索（初始步长 `iter_step = 2.0` 格，最多折半 30 次）、`gtol = 1e-7`、`patience = 30`；`evalclamped` 将每个内点钳位在初始值 \(\pm\mathrm{corridor\_halfwidth}\) 内（首末邻近内点上限 `0.5` 格） |
| 螺旋脱障投射与曲率输出 \(\kappa(u) = \frac{\lvert x'y'' - y'x''\rvert}{(x'^2 + y'^2)^{3/2}}\) | \(\kappa(u)\) 为参数曲线几何曲率 | `src/common/bspline/src/bspline_optimizer.cpp`、`src/common/bspline/src/detail/grid_utils.cpp` | `BSplineOptimizer::optimize`、`projectPointToFree`、`curvatureAt` | 优化后若注入 `costmap_data`，用半径 `1..8` 螺旋搜索把落入障碍（`cost >= 253`）的控制点与采样点投射到自由格，并对间距 `> 0.5` 格的线段做最多 8 轮加密投射；`factory.cpp` 再用 `TerrainGuard::segment` 复核，失败回退安全折线 |

## 仓库实现与配置

- [src/common/bspline/src/detail/basis.cpp](../../../src/common/bspline/src/detail/basis.cpp)
- [src/common/bspline/src/detail/cost_function.cpp](../../../src/common/bspline/src/detail/cost_function.cpp)
- [src/common/bspline/README.md](../../../src/common/bspline/README.md)
- [src/navigation/nav_common/planner/factory.cpp](../../../src/navigation/nav_common/planner/factory.cpp)

选择 `algorithms.planner: jps_bspline`，配置见 [jps_bspline/config.yaml](../../../src/navigation/nav_common/planner/backends/jps_bspline/config.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
