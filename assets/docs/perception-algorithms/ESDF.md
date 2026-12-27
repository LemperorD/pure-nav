# ESDF：距离查询与梯度避障

> **一句话看懂：** 占据地图只告诉你“这一格撞不撞”，但轨迹优化想知道“**往哪边挪 5 cm 能离墙更远**”。ESDF 给每个格子算好到最近障碍的带符号欧氏距离（空地为正、障碍内为负），它的梯度天然指着远离障碍物的方向。

## 先读来源：论文与实现关系

- [H. Oleynikova et al., Voxblox: Incremental 3D Euclidean Signed Distance Fields for On-Board MAV Planning (2017)](https://arxiv.org/abs/1611.03631)：相关距离场方法，不是当前工程实现来源声明。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

全局 B 样条可以消费二维通行栅格的 ESDF。ROG-Map 的三维 ESDF 通过可选调试切片显示。
[感知算法总览](../navigation/PERCEPTION.md) · [建模基础](../learning/MODELING.md)

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `esdf_distance` | `nullptr` | 调用者拥有的米制距离数组，非空时才有距离证据。 |
| `esdf_gradient_x / esdf_gradient_y` | `nullptr` | 可选空间导数数组；与距离场同网格。 |
| `esdf_w / esdf_h` | `0` | 二维数组列/行数。 |
| `esdf_resolution` | `0.05` | 米/格，影响插值和梯度尺度。 |
| `esdf_origin_x / esdf_origin_y` | `0` | 网格原点 m。 |
| `esdf_max_distance` | `2.0` | 距离场最大距离约定 m。 |
| `esdf_safe_distance / esdf_weight` | `0.3 / 100` | 安全距离 m 与软代价权重，见 B 样条页。 |
| `enable_esdf` | `true` | 公共库开关；ROG 的 rog_map.esdf.enable 当前默认 false，两者不是同一个开关。 |

### 概括性的调参顺序

先用解析墙/圆验证距离与梯度方向，检查地图平移和分辨率缩放，再调 esdf_safe_distance 和 esdf_weight。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 调用者提供的距离数组 d、可选梯度 ∇d、宽高、分辨率和原点；必须声明 unknown 的语义。 |
| 输出 | 连续查询距离（m）、梯度及样条避障代价/梯度；ROG 另有距离场计算与 distanceSlice 调试输出，但当前导航适配不将其注入样条库。 |

<div class="equation">d(x)=min_y∈O ‖x−y‖（障碍外）；J=w·max(0,d_safe−d(x))²。</div>
<div class="equation">∂J/∂P_i=−2w·max(0,d_safe−d)·∇d·N_i(u)。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`esdf_resolution` 把米制位置映到数组；`esdf_origin_x/y` 平移查询起点。`esdf_safe_distance` 是希望保留的距离，`esdf_weight` 只改变软代价；没有输入距离场时开启 enable_esdf 不会自动建图。

占据图回答是不是障碍，距离场进一步回答离障碍多远。它可帮助轨迹优化连续地远离障碍，但不会自动建立支撑或多层道路关系。

## 在完整导航链路中的位置

| 距离场 | 输入 | 当前用途 |
| --- | --- | --- |
| 二维 Grid ESDF | `TerrainMap.surface` 经支撑、坡度、台阶、净高、时效和车体膨胀足迹检查后的通行代价栅格 | 各 `grid_esdf_*` 后端在全局 B 样条拟合成功后按需生成，作为贴障软代价 |
| ROG-Map 三维 ESDF | 滑动窗口中概率融合后的三维占据 | 默认关闭，启用后通过 `distanceSlice(z)` 输出调试采样 |

二维距离场测量的是 XY 平面上离不可通行格有多远。ROG-Map 的距离字段衡量三维空间中离占据体素有多远，固定高度的切片仍然是对这个三维距离的查询。例如，坑洞上方的空间可能在三维占据图中为空闲，二维地形会将缺少地面支撑的区域标为不可通行。两种距离变换各自使用一维抛物线下包络，ROG-Map 的实现直接访问三维滑动地图缓冲区。
[二维变换源码](../../../src/navigation/perception/grid_esdf/src/grid_esdf.cpp) · [ROG-Map 变换源码](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/esdf_map.cpp)

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 定义与符号约定

设障碍集合为 O，空闲区外部距离可写 d(x)=min_y∈O‖x−y‖。有符号距离约定外正内负；不同库的符号、体素中心与表面定义可能不同，调用方必须核对。


$$
\begin{aligned}
J_{\mathrm{obs}}(\mathbf p)&=\max(0,d_{\mathrm{safe}}-d(\mathbf p))^2,\\
\nabla J_{\mathrm{obs}}(\mathbf p)&=-2(d_{\mathrm{safe}}-d(\mathbf p))\nabla d(\mathbf p),\qquad d(\mathbf p)<d_{\mathrm{safe}}.
\end{aligned}
$$


梯度下降沿 −∇J 移动，因此会沿增大距离的方向走。若梯度符号错，会把轨迹推向障碍。最近障碍切换处梯度可能不光滑，离散插值也会影响数值。

## 2. ESDF 与 TSDF 的区别

TSDF 通常存相对表面的截断有符号距离，生成机制与射线投影相关；ESDF 关心最近表面的欧氏距离，适合任意点查询。二者不是换名字即可互相替代。

Voxblox 是研究增量构建 ESDF 的相关系统，本文没有把它当作本仓库已接入算法。unknown 的距离值必须有独立策略，不能默认代表很远或安全。

## 3. 查询如何进入曲线优化

曲线位置 q(s)=ΣNᵢ(s)Pᵢ。链式求导得 ∂J/∂Pᵢ=(∂J/∂q)Nᵢ(s)。这使样条控制点可接受距离梯度，但需要地图与曲线坐标、分辨率和单位全部一致。

例如安全距离 0.30 m、当前距离 0.20 m，违反量为 0.10 m，平方惩罚 0.01 m²；权重决定偏好强度，不是硬碰撞保证。仍需复核采样点与线段足迹。

## 4. 当前实现边界

公共 B 样条库可接收 ESDF 距离及可选梯度指针。它不会替调用方凭空生成可靠三维距离图；`fit()` 重置内部状态，数据需在拟合后注入并保持有效。

旧 JPS+B 样条适配注入二维代价图。各 `grid_esdf_*` 后端还向全局样条注入同一栅格的距离数组。局部规划复核地表、三维占据与动态预测。[MPPI](../planning-algorithms/MPPI.md) 另对局部通行掩码计算二维距离场，供速度采样评分。 [地图总览](../navigation/MAP_REPRESENTATIONS.md)

## 5. 参数与验证

用单个圆或墙的解析距离核对距离、单位和梯度方向；检查地图边界与未知区；将地图平移、改变分辨率后结果应保持物理一致。再测增量障碍删除与更新延迟，避免优化使用过期梯度。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 一维 Felzenszwalb 抛物线下包络：\(D_f(q) = \min_p \bigl((q-p)^2 + f(p)\bigr)\)，交点 \(s = \frac{(f(q)+q^2)-(f(p)+p^2)}{2(q-p)}\) | \(f(p)\) 为已知距离平方初值（`0` 或无穷大），\(v[k], z[k]\) 为顶点栈与交点表 | [grid_esdf.cpp](../../../src/navigation/perception/grid_esdf/src/grid_esdf.cpp) / [esdf_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/esdf_map.cpp) | `edt`、`ESDFMap::fillESDF` | 均以 \(O(n)\) 逐维计算精确平方距离；`fillESDF` 额外通过 `q + id_l` 与 `mem_end` 处理三维环形缓冲区回绕。 |
| 二维通行网格有符号距离：\(d = r\cdot\bigl(\mathbf 1_{c < c_b}\sqrt{d_{\mathrm{occ}}^2} - \mathbf 1_{c \ge c_b}\sqrt{d_{\mathrm{free}}^2}\bigr)\) | \(c\) 为输入代价，`blocked_at` \(c_b\)，\(r\) 为 `resolution` | [grid_esdf.cpp](../../../src/navigation/perception/grid_esdf/src/grid_esdf.cpp) / [grid_esdf.hpp](../../../src/navigation/perception/grid_esdf/include/grid_esdf/grid_esdf.hpp) | `signedDistance2D` | 障碍内外分别执行行-列二维 `edt`（非目标类初值 `1e12`），可通行格输出正值（m），障碍格内部输出负值。 |
| ROG-Map 三维 ESDF 与三线性查询：\(d = d_+ + (-d_- + r)\)（当 \(d_- > 0\)）；连续点对 \(2\times 2\times 2\) 格心做三线性插值 | \(d_+\) 为障碍外部距离，\(d_-\) 为自由外部距离（障碍内），\(r\) 为 `sc_.resolution` | [esdf_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/esdf_map.cpp) / [rog_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map.cpp) | `ESDFMap::updateESDF3D`、`evaluateEDT`、`evaluateFirstGrad`、`evaluateSecondGrad`、`Kernel::distanceSlice` | 仅更新 `[update_local_map_min_i_, update_local_map_max_i_]` 窗口；`distanceSlice` 通过 `getUpdatedBbox` 避开未更新滑窗区；默认 `rog_map.esdf.enable` 为 `false`。 |
| 二维 ESDF 双线性连续查询：\(f_x = \frac{w_x - o_x}{r}\)，\(\delta_x = f_x - \lfloor f_x\rfloor\)，\(d = \sum_{a,b\in\{0,1\}} w_{ab}(\delta_x,\delta_y)\,d_{i_x+a,i_y+b}\) | \((o_x, o_y)\) 为 `esdf_ox / esdf_oy`，\(r\) 为 `esdf_res` | [esdf_utils.cpp](../../../src/common/bspline/src/detail/esdf_utils.cpp) / [cost_function.hpp](../../../src/common/bspline/include/bspline_optimizer/detail/cost_function.hpp) | `esdfDistanceAt`、`esdfGradientAt`、`EsdfData` | 当 `ix < 0`、`ix + 1 >= esdf_w`（或 `iy` 越界）时，`esdfDistanceAt` 返回 `esdf_max`，`esdfGradientAt` 将输出梯度清零。 |
| B 样条避障惩罚与控制点梯度：\(J_{\mathrm{esdf}} = \sum_{d < d_{\mathrm{safe}}} (d_{\mathrm{safe}} - d)^2\)，\(\frac{\partial J}{\partial P_j} = -2\frac{w_{\mathrm{esdf}}}{j_{e0}}(d_{\mathrm{safe}} - d)\,\mathbf g\,N_j\) | \(d_{\mathrm{safe}}\) 为 `esdf_safe_dist`，\(j_{e0}\) 为 `costnormal.je0`，\(\mathbf g\) 为空间梯度（回退中心差分 \(g_x = \frac{1}{2}(d(w_x+r,w_y)-d(w_x-r,w_y))\)） | [cost_function.cpp](../../../src/common/bspline/src/detail/cost_function.cpp) | `evalTerms`、`evalCost`、`computeGradient` | 回退中心差分未再除以 `esdf_res`，因为控制点坐标 `px` 已处于格尺度（\(w_x = p_x\cdot r + o_x \Rightarrow \partial w_x/\partial p_x = r\)）；系数 `fac < 0` 确保梯度下降推离障碍。 |

## 仓库实现与配置

- [src/common/bspline/src/detail/esdf_utils.cpp](../../../src/common/bspline/src/detail/esdf_utils.cpp)
- [src/common/bspline/src/detail/cost_function.cpp](../../../src/common/bspline/src/detail/cost_function.cpp)
- [src/navigation/nav_common/perception/README.md](../../../src/navigation/nav_common/perception/README.md)

当前 ROG 配置默认关闭三维 ESDF。默认全局规划已连接二维距离数组与网格尺度；详见[默认两级规划](../navigation/GRID_ESDF_EGO.md)。

返回[算法目录](../learning/ALGORITHMS.md)。
- [src/navigation/perception/grid_esdf/src/grid_esdf.cpp](../../../src/navigation/perception/grid_esdf/src/grid_esdf.cpp)
