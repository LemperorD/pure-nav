# 局部高程与障碍高度：PerFrameHeightMap

> **一句话看懂：** PerFrameHeightMap 把当前点云按平面网格分桶，在每个格子里用**低分位数**估算地面基准高度，再把明显高于地面的点标成障碍——思路简单直观，适合快速分辨平地与立面障碍，但受限于单层地表假设。

## 先读来源：论文与实现关系

- [P. Fankhauser et al., Robot-Centric Elevation Mapping with Uncertainty Estimates (2014)](https://doi.org/10.3929/ethz-a-010173654)：高程地图与不确定度建模背景；当前分位数内核不是论文融合方法的复现。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已有地形算法内核。** 先读[感知算法总览](../navigation/PERCEPTION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


这些是当前内核结构体字段，保留原拼写；不是论文配置键。来源：[config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp)。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `use_sorting` | `true` | 启用分位数地面估计；否则取最小值。 |
| `quantile_z` | `0.25` | 地面候选的分位点比例 [0,1]。 |
| `consider_drop` | `false` | 按实现将负高度差取绝对值以表达凹陷。 |
| `limit_ground_lift` | `false` | 限制估计地面相对最低候选点的抬升。 |
| `max_ground_lift` | `0.15` | 允许抬升上限 m，仅在启用抬升限制时使用。 |
| `min_block_point_num` | `10` | 平面格所需最小有效点数。 |
| `min_obstacle_height` | `0.04` | 相对局部地面的障碍输出死区 m。 |
| `ceiling_clearance` | `0.62` | 地面上方障碍输出上界 m；按车体高度与余量设定。 |
| `min_relative_z` | `-1.5` | 输出点相对雷达的下界 m，不是地面估计绝对高度。 |
| `ground_floor_z` | `-0.2` | odom 系地面候选绝对下界 m。 |
| `planar_voxel_size` | `0.2` | 二维高度网格边长 m。 |

### 概括性的调参顺序

先核对 ground_floor_z 的绝对参考，再调网格和点数门限，接着调 quantile_z，最后用最小障碍/下坡/悬空物测试输出高度带。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 历史点云、当帧回波、雷达位置与高度配置；所有坐标必须处于同一个 odom 参考系。 |
| 输出 | 局部地面估计、用于障碍标记的高度点及当帧射线回波；缺少点数的格不能假装已知平地。 |

<div class="equation">对格内候选高度 Z={z_i}：z_g=quantile(Z,quantile_z) 或 min(Z)；h_i=z_i−z_g。</div>
<div class="equation">障碍依据 h_i、min_obstacle_height、ceiling_clearance 等门限；consider_drop 时按实现对负高度使用绝对值。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`ground_floor_z` 筛地面候选，不跟随雷达上下抖动；`min_relative_z` 则限制输出的相对雷达地板。`min_obstacle_height` 是吸收地面误差的死区，不能用于过滤清除射线。`ceiling_clearance` 针对地面上方障碍，应按车体真实高度与间隙设定。

把每个点的绝对高度与本地地面高度相减，才能区分坡面和地面上的障碍。算法输出相对高度障碍点，不自动给出全部可通行语义。

## 在完整导航链路中的位置

本算法读取配准扫描 \(\mathcal P_k^W\) 及所需的时空信息，提供局部证据或地形建模的一部分。结果还须形成完整 \(\mathcal T_k\)，再与本车能力 \(\boldsymbol\rho\) 共同生成通行查询 \(\chi_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 地面是需要估计的量

对网格 j 收集候选高度 Zⱼ={z₁,…,zₙ}，用低分位数或最小值估计地面 hⱼ，再计算点相对地面的高度 dᵢ=zᵢ−hⱼ。


$$
\begin{aligned}
h_j&=\operatorname{quantile}_{q}(Z_j),\\
h_j&\leftarrow\min(h_j,\min(Z_j)+h_{\mathrm{lift},\max}),\\
h_{\mathrm{obs},\min}&\le d_i<h_{\mathrm{ceiling}}.
\end{aligned}
$$


当前实现把点加入邻域 3×3 格，改善稀疏采样；代价是边界可能跨格混合。高度带是地面相对量，地面候选的 `ground_floor_z` 却是 odom 绝对高度，两者不能互换。

## 2. 低分位数为何比最高点更合理

一个格里 80% 回波来自地面，20% 来自障碍，低分位数往往更接近地面；但若地面被遮住，低分位数也可能是障碍顶面。最小值更容易受穿透点或噪声拖低。分位数不是“真地面”的证明。

例如真实地面 z=0.10 m，被估计为 0.06 m，真实地面点会有 d=0.04 m；障碍死区可以容纳小误差，但也可能忽略同高度的真实矮物体，这是阈值取舍。

## 3. 当前计算顺序

1. 按绝对地板筛选地面候选，归格并收集邻域高度。
2. 根据 `use_sorting` 选择分位数或最小值，得到每格地面高度。
3. 遍历累积点，计算相对高度并应用穿透地板、障碍高度带和最少点数。
4. 输出障碍云，将相对高度写入 intensity；另有当前帧回波云供不同用途使用。

`consider_drop` 可让负高度差以绝对值进入障碍表达，但这不等于完整的坑洞支撑判断。代码中没有候选的格会保持内部默认值，适配层不能把它直接包装成“已观测地面为零”。

## 4. 这张图还缺什么

单层高程无法表达桥面与桥下；障碍点云没有提供完整单位法向、坡度、净高证据及置信度。规划要求的 `GroundSupport` 与 `Traversability` 需要额外计算和验证。

点数门限主要是数据充分性筛选，不等于量测独立或分类置信概率。横梁遮挡、悬空物与场地下沉都可能违反高度候选假设。

## 5. 参数与实验

先确定 `planar_voxel_size` 和最小障碍尺度，再检查 q、最少点数、地板和净空带。用坡面、台阶边、遮挡以及空格分别验收，统计地面高度偏差和矮障碍漏检，而非只看障碍点数量。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 绝对地板筛选与 \(3\times 3\) 邻域收集：\(z > z_{\mathrm{floor,abs}}\)，并将 \(z\) 写入 \((i_{\mathrm{row}}+\Delta r, i_{\mathrm{col}}+\Delta c)\)，\(\Delta r,\Delta c\in\{-1,0,1\}\) | \(z_{\mathrm{floor,abs}}\) 为 `ground_floor_z`（odom 系），网格分辨率 `planar_voxel_size` | [per_frame_height_map.cpp](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp) / [grid_utils.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/grid_utils.hpp) / [grid.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/grid.hpp) | `PerFrameHeightMap::estimateTerrainGround`、`aboveGroundFloor`、`gridIndex`、`addToNeighborhood3x3`、`PerFrameHeightGrid` | 平面网格固定 \(51\times 51\)（`WIDTH = 51`）并以雷达 XY 为锚点；`aboveGroundFloor` 严格大于 `ground_floor_z`；\(3\times 3\) 摊开使有效候选范围扩大，同时会稀释 `min_block_point_num` 门限。 |
| 逐格地面高程估计：\(k = \lfloor q \cdot \lvert Z_j\rvert \rfloor\)，\(z_q = Z_j[k]\)；\(h_j = \min(z_q, Z_j[0] + h_{\mathrm{lift,max}})\) | \(Z_j\) 为升序候选集合 `point_elev_[cell]`，\(q\) 为 `quantile_z`，\(h_{\mathrm{lift,max}}\) 为 `max_ground_lift` | [per_frame_height_map.cpp](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp) / [config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp) | `PerFrameHeightMap::computePlanarElevation`、`elevateByQuantile`、`elevateByMinimum`、`voxel_elev_` | `computePlanarElevation` 先调用 `voxel_elev_.fill(0)`，空格保留 `0`；`use_sorting = false` 时退化为 `elevateByMinimum`；`limit_ground_lift` 控制是否对分位数抬升限幅。 |
| 相对地面高度与输出带判定：\(h = z - h_j\)，需满足 \(z - z_{\mathrm{lidar}} > z_{\mathrm{rel,min}}\)、\(h < h_{\mathrm{ceiling}}\)、\(h_{\mathrm{out}} \ge h_{\mathrm{obs,min}}\) 且 \(\lvert Z_j\rvert \ge N_{\min}\) | \(z_{\mathrm{rel,min}}\) 为 `min_relative_z`，\(h_{\mathrm{ceiling}}\) 为 `ceiling_clearance`，\(h_{\mathrm{obs,min}}\) 为 `min_obstacle_height`，\(N_{\min}\) 为 `min_block_point_num` | [per_frame_height_map.cpp](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp) / [config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp) | `PerFrameHeightMap::computeHeightMap`、`abovePenetrationFloor`、`insideOutputBand`、`obstacle_cloud_` | `insideOutputBand` 对净空上界 `ceiling_clearance` 使用带符号 `h_ground`（凹坑不占净空），而下界死区与输出 `intensity` 在 `consider_drop = true` 时取 `std::abs(h_ground)`。 |
| 当帧雷达清除回波旁路：\(z - z_{\mathrm{lidar}} > z_{\mathrm{rel,min}}\) 且 \(z > z_{\mathrm{floor,abs}}\)，输出 `intensity = 0` | `frame_cloud` 为单帧输入云（不经多帧累积与平面格裁剪） | [per_frame_height_map.cpp](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp) / [per_frame_height_map.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/per_frame_height_map.hpp) | `PerFrameHeightMap::computeFrameReturns`、`frame_return_cloud_` | 不做 `min_block_point_num` 与离地高度减法，保留地面回波并清零借存观测时间的 `intensity`，供代价地图射线清除。 |

## 仓库实现与配置

- [src/navigation/perception/terrain/src/per_frame_height_map.cpp](../../../src/navigation/perception/terrain/src/per_frame_height_map.cpp)
- [src/navigation/perception/terrain/include/terrain_analysis/config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp)

参数见 `PerFrameHeightConfig`，由调用方注入；本内核不是一个能直接替换完整自主地形后端的工厂产品。

返回[算法目录](../learning/ALGORITHMS.md)。
