# B 样条优化：从 JPS 路径到平滑曲线

> **实现状态：公共库与 jps_bspline 产品已接入。** 先读[规划算法总览](../navigation/PLANNING.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

折线路径可行却可能包含尖角。B 样条用少量控制点表达连续曲线，优化其形状；曲线变平滑后仍必须重新检查碰撞和执行可行性。

## 1. 曲线由什么决定

<div class="equation">q(s)=ΣᵢNᵢ,ₚ(s)Pᵢ<br>Nᵢ,₀(s)=1（tᵢ≤s&lt;tᵢ₊₁），其他为 0<br>Nᵢ,ₚ = (s−tᵢ)/(tᵢ₊ₚ−tᵢ)Nᵢ,ₚ₋₁<br>　　+ (tᵢ₊ₚ₊₁−s)/(tᵢ₊ₚ₊₁−tᵢ₊₁)Nᵢ₊₁,ₚ₋₁</div>

Pᵢ 是控制点，p 为次数，tᵢ 是结点，零分母项按基函数约定处理。控制点一般不是曲线必经过的路径点；结点重复会影响连续性。s 在此是曲线参数，不能未经时间标定就把对 s 的二阶导叫实际加速度。

## 2. 当前优化目标怎样组成

公共库计算曲线二阶导平方的采样均值 J_s、曲线到参考点的偏离平方和 J_d，以及可选距离场安全距离惩罚 J_e。有效项按各自初始基准归一化后加权。

<div class="equation">J=ws·J_s/J_s0 + wd·J_d/J_d0 + we·J_e/J_e0<br>J_e=Σ max(0,d_safe−d(q(s)))²</div>

基准接近零的项有实现中的跳过条件。优化变量是中间控制点，端点固定。代价降低表示当前加权目标改善，不保证曲线在所有时间和所有足迹位置安全。

## 3. JPS+B 样条的工程流程

先用最新地形生成并检查 JPS 路径；路径足够长时拟合样条；在 `fit()` 后注入代价图；优化和采样；转换回世界坐标并复核足迹与线段。候选失败时回退到已检查 JPS 路径。

当前适配只对足够多节点的路径尝试平滑，源码条件为 `path.size() >= 8`。并非选了 `jps_bspline` 后每条短路径都执行优化。规划仍然是二维地形模型。

## 4. 数值与单位例子

若优化变量使用格坐标，1 个单位等于 resolution 米。把地图分辨率从 0.2 m 改到 0.1 m 时，不能沿用所有以格定义的安全距离而认为物理意义不变。若 q(s) 切过拐角内侧，即使原折线每段安全也可能碰墙。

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
