# B 样条优化：从 JPS 路径到平滑曲线

> **实现状态：公共库与 jps_bspline 产品已接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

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

## 仓库实现与配置

- [src/common/bspline/src/detail/basis.cpp](../../../src/common/bspline/src/detail/basis.cpp)
- [src/common/bspline/src/detail/cost_function.cpp](../../../src/common/bspline/src/detail/cost_function.cpp)
- [src/common/bspline/README.md](../../../src/common/bspline/README.md)
- [src/navigation/nav_common/planner/factory.cpp](../../../src/navigation/nav_common/planner/factory.cpp)

选择 `algorithms.planner: jps_bspline`，配置见 [jps_bspline/config.yaml](../../../src/navigation/nav_common/planner/backends/jps_bspline/config.yaml)。

## 论文与进一步阅读

- [M. G. Cox, The Numerical Evaluation of B-Splines (1972)](https://doi.org/10.1093/imamat/10.2.134)：基函数递推的数学基础，不是当前规划产品的完整来源声明。
- [C. de Boor, On Calculating with B-Splines (1972)](https://doi.org/10.1016/0021-9045(72)90080-9)：样条计算基础；当前优化目标以本地源码为准。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
