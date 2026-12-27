# 历史体素累积：PersistentVoxelMap

> **一句话看懂：** 单帧激光点云比较稀疏，地面常有扫漏的空洞；PersistentVoxelMap 在体素格子里**持续保留并更新多帧代表点**，让下游地形分析拿到更密、更稳的局部几何，但注意它本身还不等于完整的地形语义快照。

## 先读来源：论文与实现关系

- [P. Fankhauser et al., Robot-Centric Elevation Mapping with Uncertainty Estimates (2014)](https://doi.org/10.3929/ethz-a-010173654)：相关地形建模背景；本文代表点累积不是该文不确定度融合算法。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已有地形算法内核。** 先读[感知算法总览](../navigation/PERCEPTION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


这些是当前内核结构体字段，保留原拼写；不是论文配置键。来源：[config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp)。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `scan_voxel_size` | `0.1` | 水平融合叶尺寸 m，决定 x/y 去重粒度。 |
| `scan_voxel_size_z` | `0.05` | 垂直叶尺寸 m，小障碍与地面必须避免落到同一叶。 |
| `decay_time` | `2.0` | 历史点寿命 s，控制残留时间。 |
| `min_relative_z` | `-1.5` | 相对雷达的接收带下沿 m。 |
| `max_relative_z` | `0.2` | 相对雷达的接收带上沿 m。 |
| `distance_ratio_z` | `0.2` | 高度带随水平距离的扩展比例，无量纲。 |
| `terrain_voxel_size` | `1.0` | 滚动地形格边长 m，同时影响接收窗口尺度。 |

### 概括性的调参顺序

先按需要保留的最小台阶设置垂直叶尺寸，再设置水平叶尺寸和接收带；最后以动态目标离开实验调 decay_time。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | odom 系点集 Pₖ、雷达位置 oₖ∈R³ 和 timestamp_sec；不能拿 base 位置替代雷达锚点。 |
| 输出 | 滚动窗口内的历史代表点云和本帧裁剪点云；累计点 intensity 在这里承载相对观测时间，不再是反射强度。 |

<div class="equation">体素键 v=(floor(x/scan_voxel_size),floor(y/scan_voxel_size),floor(z/scan_voxel_size_z))。</div>
<div class="equation">每叶保留最近观测代表点；过期判据由当前时间与点时间差对比 decay_time。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`scan_voxel_size_z` 过大会把地面与低障碍落入同一叶，新的地面点覆盖障碍点。`decay_time` 增大有助补足稀疏观察，却会延长历史障碍残留。`min_relative_z/max_relative_z` 是相对雷达的高度带，`distance_ratio_z` 随水平距离扩展高度范围，不是地面高度阈值。

单帧点云稀疏且受遮挡影响。历史累积用短时空间记忆提高地形覆盖，但必须控制运动物体残留与坐标误差；本算法存的是代表点，不是占据概率。

## 在完整导航链路中的位置

本算法读取配准扫描 \(\mathcal P_k^W\) 及所需的时空信息，提供局部证据或地形建模的一部分。结果还须形成完整 \(\mathcal T_k\)，再与本车能力 \(\boldsymbol\rho\) 共同生成通行查询 \(\chi_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 空间离散与时间状态

每个点带世界/里程计系位置 p 和观测时刻 t。按横向、纵向叶尺寸划分体素：


$$
\begin{aligned}
\operatorname{key}(\mathbf p)&=\left[
\left\lfloor\frac{x}{r_{xy}}\right\rfloor,
\left\lfloor\frac{y}{r_{xy}}\right\rfloor,
\left\lfloor\frac{z}{r_z}\right\rfloor\right],\\
V[\operatorname{key}(\mathbf p)]&=(\mathbf p_{\mathrm{rep}},t_{\mathrm{obs}}),\\
t_{\mathrm{now}}-t_{\mathrm{obs}}&\le t_{\mathrm{decay}}.
\end{aligned}
$$


当前内核按叶保存代表观测，过期清理与窗口重建控制规模。同一体素反复被看到并不等同于累计若干次独立概率证据。位置配准的误差会让同一物体散布到多个体素。

## 2. 为什么垂直叶尺寸可以更小

假设地面高度 0，台阶 0.06 m，垂直叶宽 0.20 m，二者可能落在同一叶。地面反复被观测后会替换台阶代表点，导致矮障碍消失。减小 rz 可以保留这个高度差，同时保持较大的水平叶宽控制点数。

这说明降采样分辨率必须由最小关心障碍尺度反推，不能只按希望得到多少点决定。

## 3. 接收、累积与输出流程

1. 校验输入已在稳定参考系，并携带真实观测时刻。
2. 按距离及相对雷达高度带筛选可接收点。
3. 更新体素叶代表点与时间，清除过期或离窗数据。
4. 输出供每帧地形估计使用的局部点集；保留与当前回波云的区别。

接收高度带相对雷达位置，不能混用后续地面相对高度阈值。代码中借用 intensity 保存的内部时间信息也不是原始反射强度，应在对外输出前按契约处理。

## 4. 参数与故障

`decay_time` 大，静态覆盖更连续，但动态物体残留更久；小则干净却容易缺地面。`scan_voxel_size_z` 大可能吞矮台阶，过小则增加噪声点及计算。接收带过窄会在姿态变化时裁掉需要的观测。

累积云没有保存每个历史点的完整射线关系，不能把它拿来从当前雷达原点统一做空闲清除。定位坐标重置后历史点必须清理或正确重投影。

## 5. 验证方法

用平面加 6 cm 台阶，逐步改变 rz，观察台阶保留率；让物体驶离，测残留寿命；注入姿态偏差，看重影和后续高度误差。不要用“点云更密”单独评价质量。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 接收带与水平距离裁剪：\(\lvert \mathbf p_{xy} - \mathbf o_{xy}\rvert_2 < r_{\max}\)，\(z_{\min}-k_z d < z - o_z < z_{\max}+k_z d\) | \(\mathbf o\) 为雷达原点，\(d\) 为水平距离，\(k_z\) 为 `distance_ratio_z`，\(r_{\max} = r_{\mathrm{grid}}(W_{\mathrm{half}}+1)\) | [persistent_voxel_map.cpp](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp) / [grid_utils.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/grid_utils.hpp) / [grid.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/grid.hpp) | `PersistentVoxelMap::receiveFrame`、`insideReceiveBand`、`horizontalDistance`、`PersistentVoxelGrid::HALF_WIDTH` | `receiveFrame` 将相对首帧秒数 `elapsedSeconds()` 写入 `cropped.intensity`；`insideReceiveBand` 两侧用严格不等号（`>` 与 `<`），在接收与重建两处共用。 |
| 局部网格随雷达滚动：\(\lvert o_x - c_x\rvert > r_{\mathrm{grid}}\)（\(y\) 同理）触发逐格搬移 | \(c_x = r_{\mathrm{grid}}\cdot\text{shift\_x\_}\)，\(r_{\mathrm{grid}}\) 为 `terrain_voxel_size` | [persistent_voxel_map.cpp](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp) / [grid.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/grid.hpp) | `PersistentVoxelMap::rollover`、`shift`、`PersistentVoxelGrid::WIDTH` | 网格尺寸固定为 \(21\times 21\)（`WIDTH = 21`）；沿 `ShiftAxis::X`（列）或 `ShiftAxis::Y`（行）搬移并执行 `dst_cell->clear()` 清空滑入格。 |
| 平面网格归格索引：\(i_{\mathrm{col}} = \lfloor (x - o_x + r_{\mathrm{grid}}/2)/r_{\mathrm{grid}}\rfloor + W_{\mathrm{half}}\)（\(i_{\mathrm{row}}\) 对 \(y\) 同理） | \(W_{\mathrm{half}} = 10\) 为锚点中心下标 | [grid_utils.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/grid_utils.hpp) / [persistent_voxel_map.cpp](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp) | `gridIndex`、`PersistentVoxelMap::addFrame`、`PersistentVoxelGrid::linearIndex` | 半格偏移使雷达锚点落在格心；`index.valid` 检查 `[0, WIDTH)`，越界点直接跳过。 |
| 异向体素叶哈希键：\(k_u = \lfloor u/r_{xy}\rfloor + B\)，\(k_z = \lfloor z/r_z\rfloor + B\)，\(\mathrm{key} = (k_x \ll 42) \mid (k_y \ll 21) \mid k_z\) | \(r_{xy}\) 为 `scan_voxel_size`，\(r_z\) 为 `scan_voxel_size_z`，偏置 \(B=10^6\) | [persistent_voxel_map.cpp](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp) / [config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp) | `PersistentVoxelMap::leafKey`、`kBits`、`kBias` | `kBits = 21`、`kBias = 1000000` 确保移位非负；垂直叶宽 `0.05` m 小于水平 `0.1` m，避免高频地面点覆盖矮台阶代表点。 |
| 代表点更新与时间衰减：\(\arg\max t_{\mathrm{obs}}\) 保留，且 \(t_{\mathrm{now}} - t_{\mathrm{obs}} < t_{\mathrm{decay}}\) | \(t_{\mathrm{obs}}\) 借存于 `point.intensity`，\(t_{\mathrm{decay}}\) 为 `decay_time` | [persistent_voxel_map.cpp](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp) / [persistent_voxel_map.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/persistent_voxel_map.hpp) | `PersistentVoxelMap::rebuildGrids`、`keepPoint`、`collectCloud` | `rebuildGrids` 仅保留每叶最新一点，不累计占据概率；`keepPoint` 同时复检接收带与 `< config_.decay_time`；`collectCloud` 经 `collectWindow` 提取中央 \(11\times 11\) 格（`EXTRACT_HALF_WINDOW = 5`）。 |

## 仓库实现与配置

- [src/navigation/perception/terrain/src/persistent_voxel_map.cpp](../../../src/navigation/perception/terrain/src/persistent_voxel_map.cpp)
- [src/navigation/perception/terrain/include/terrain_analysis/config.hpp](../../../src/navigation/perception/terrain/include/terrain_analysis/config.hpp)

当前参数由调用方注入，见 `PersistentVoxelConfig`；不是独立导航工厂算法名，也不直接生成完整的 `TerrainMap.surface`。

返回[算法目录](../learning/ALGORITHMS.md)。
