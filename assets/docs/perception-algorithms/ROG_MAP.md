# ROG-Map：概率占据与滑动局部地图

> **核心原理概要：** ROG-Map 是以机器人为中心的滑动局部三维概率占据网格：对每帧配准点云沿雷达射线执行对数几率（log-odds）更新，将射线穿过体素向空闲偏移、命中端点向占据偏移，未观测体素显式保持未知状态，并在窗口平移时采用循环寻址增量重置滑出区域，实现恒定内存占用与低延迟更新。

## 先读来源：论文与实现关系

- [Y. Ren et al., ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning](https://arxiv.org/abs/2302.14819)：原始算法；重点阅读局部地图管理与增量膨胀。
- [ROG-Map 本地 PDF](../research/papers/rog-map.pdf)：离线阅读。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已原生接入概率占据内核。** 先读[感知算法总览](../navigation/PERCEPTION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 上游参数命名规则

[上游 Config 加载器](../../../src/navigation/perception/ROG-Map/rog_map/include/rog_map/rog_map_core/config.hpp)
使用 `rog_map/raycasting/p_hit` 等斜杠路径；下面表格的 `rog_map.raycasting.p_hit` 只是在文档中展开 YAML 层级，
没有重命名末级参数。`NativeParameters` 按斜杠读取同一棵 YAML 树。
`p_hit/p_miss/p_min/p_max/p_occ/p_free` 保持原名；当前适配已支持 ESDF 计算与距离切片导出。上游 ROS 回调、可视化、加载 PCD 等参数未在本产品开放。

当前配置：[ `config/perception/rog_map.yaml` ](../../../config/perception/rog_map.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `rog_map.resolution` | `0.2` | 原始占据体素边长 m；体素数随三轴分辨率变细迅速增长。 |
| `rog_map.inflation_resolution` | `0.2` | 膨胀网格分辨率 m，当前验证要求不小于占据分辨率。 |
| `rog_map.map_size` | `[20.0, 20.0, 6.0]` | 三维局部窗口边长 [x,y,z] m；影响内存和可见范围。 |
| `rog_map.map_sliding.enable` | `true` | 启用局部地图随传感器滚动，当前适配要求 true。 |
| `rog_map.map_sliding.threshold` | `0.2` | 地图中心移动触发阈值 m；较小意味着更频繁滚动。 |
| `rog_map.inflation_step` | `1` | 以膨胀网格计的离散膨胀步数；近似膨胀尺度=步数×inflation_resolution。 |
| `rog_map.unk_inflation_en` | `false` | 未知区膨胀开关，当前适配只接受 false。 |
| `rog_map.frontier_extraction_en` | `false` | 边界提取开关，当前适配只接受 false。 |
| `rog_map.point_filt_num` | `1` | 点抽稀步数，1 表示不按此步长抽稀。 |
| `rog_map.intensity_thresh` | `-1` | 反射强度筛选门限；不能将写入时间/高度的自定义 intensity 当反射强度。 |
| `rog_map.virtual_ground_height` | `-100.0` | 固定参考系虚拟地板高度 m，不是局部估计地面。 |
| `rog_map.virtual_ceil_height` | `100.0` | 固定参考系虚拟顶棚高度 m。 |
| `rog_map.raycasting.enable` | `true` | 启用射线自由空间更新，当前适配要求 true。 |
| `rog_map.raycasting.batch_update_size` | `1` | 概率更新批次大小，当前适配要求 1。 |
| `rog_map.raycasting.ray_range` | `[0.3, 15.0]` | 射线可用距离 [min,max] m。 |
| `rog_map.raycasting.local_update_box` | `[20.0, 20.0, 6.0]` | 单次更新三维范围 m，不能大于局部地图范围。 |
| `rog_map.raycasting.p_hit` | `0.7` | 命中更新概率，>0.5，logit(p_hit)>0 增加占据证据。 |
| `rog_map.raycasting.p_miss` | `0.35` | 穿越更新概率，<0.5，logit(p_miss)<0 增加自由证据。 |
| `rog_map.raycasting.p_min` | `0.12` | 概率下截断，避免无限积累自由证据。 |
| `rog_map.raycasting.p_max` | `0.97` | 概率上截断，避免无限积累占据证据。 |
| `rog_map.raycasting.p_occ` | `0.8` | 占据分类阈值；需多次命中才可能跨过此阈值。 |
| `rog_map.raycasting.p_free` | `0.3` | 自由分类阈值；介于分类阈值之间不能直接视为自由。 |
| `rog_map.raycasting.unk_thresh` | `0.7` | 未知分类相关比例阈值，保持上游原名；不等同 p_occ 或单次命中概率。 |
| `rog_map.esdf.enable` | `false` | 可选三维占据距离场与调试切片。全局样条使用地面通行栅格的二维 ESDF，局部 EGO 和 MINCO 查询占据。 |

### 概括性的调参顺序

先设置地图范围、雷达有效距离和正确原点，再调分辨率/膨胀尺度；用静态墙与移走物体测试命中累积、清除速度，最后调概率门限。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 世界系点集 P∈R^(N×3) 与真实雷达原点 o∈R³；位姿、帧序号和会话必须相容。 |
| 输出 | 三维概率占据内核与 `GridMap3D` 三态快照；快照输出 Unknown/Free/Occupied，不直接输出每格概率或 ESDF。 |

<div class="equation">l=log(p/(1−p))；命中更新 l←clip(l+logit(p_hit),logit(p_min),logit(p_max))，穿越以 p_miss 更新。</div>
<div class="equation">索引 i=floor((p−origin)/resolution)；对 o→p 的射线更新经过格与端点。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`p_hit` 增大使障碍更快建立，`p_miss` 远离 0.5 向下使清除更强；`p_min/p_max` 控制证据饱和后的恢复时间。`p_occ/p_free` 是分类门限，不是观测模型。`map_sliding.threshold` 影响窗口滚动；`inflation_step` 与 `inflation_resolution` 共同定义离散安全余量，不能只看步数。

ROG-Map 维护机器人附近的三维占据证据。它把射线观测变成 unknown/free/occupied，适合高频空间查询，但不能单独回答地面能否承载车轮。

## 在完整导航链路中的位置

本算法读取配准扫描 \(\mathcal P_k^W\) 及所需的时空信息，提供局部证据或地形建模的一部分。结果还须形成完整 \(\mathcal T_k\)，再与本车能力 \(\boldsymbol\rho\) 共同生成通行查询 \(\chi_k\)。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 地图状态与概率更新

给每个体素 v 定义是否占据的二值随机变量。实际不必存完整观测历史，可用截断 log-odds 累积证据：


$$
\begin{aligned}
\ell_k(v)&=\log\frac{p_k(v)}{1-p_k(v)},\\
\ell_k(v)&=\operatorname{clip}(\ell_{k-1}(v)+\ell_{\mathrm{obs},k}(v)-\ell_0,\ell_{\min},\ell_{\max}),\\
p_k(v)&=\frac{1}{1+\exp[-\ell_k(v)]}.
\end{aligned}
$$


命中端点倾向增加占据证据；沿有效射线经过的体素倾向增加空闲证据。重复观测通常相关，概率阈值不是实车安全概率的直接保证。

## 2. 为什么需要真实射线原点

一条扫描点的端点 p 与传感器原点 s 定义观测线段 s→p。只有按传感器量程、遮挡及输入规则接受的射线，才支持沿途清除；端点背后和未覆盖区域仍未知。

例如墙面在 5 m 处命中，不能因此把墙后 6 m 位置标为空闲。累计 LIO 地图中的点来自不同历史原点，不能从当前雷达位置统一射线更新。

## 3. 滑窗与膨胀怎样工作

固定体积的局部窗口跟随机器人，移出区域释放、移入区域重新作为未知；不会无限保存全局自由空间。增量膨胀减少反复处理全部障碍的代价，但膨胀层与原始占据层语义不同。

地面车若直接把机器人附近 free 体素当二维通路，会忽略坑洞支撑；将所有高度 occupied 投影到二维又会把横梁下方封死。应结合单层或多层地表模型查询。

## 4. 本工程输入与输出

遥控建图用 SLAM 当前帧 `registeredScan()` 和扫描末雷达位姿；自主链路将同帧扫描用于占据和地形。导出 `GridMap3D` 是原始概率分类快照，不是膨胀层或 ESDF。

只有 Tracking 融合观测，会话、坐标变化与失定位触发清理。适配去掉盲目清空雷达附近未知区的行为；滑图和观测融合顺序经过项目处理。

## 5. 参数与验收

分辨率降低一半，在相同三维窗口下格数约增至八倍；窗口大小、射线范围与更新频率要一起预算。阈值影响清除速度与噪声残留；高低边界应与场地和安装匹配。

测一面静止墙的重复命中、移走障碍后的清除、遮挡后未知保留、跨窗大位移以及失定位清图。三维 ESDF 默认关闭，启用后可导出调试切片；默认全局规划使用由二维代价栅格构建的 ESDF。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| Log-Odds 映射与三态门限：\(l = \log\frac{p}{1-p}\)；\(l \ge l_{\mathrm{occ}}\) 判占据，\(l < l_{\mathrm{free}}\) 判自由 | \(l_{\mathrm{hit}}, l_{\mathrm{miss}}, l_{\min}, l_{\max}, l_{\mathrm{occ}}, l_{\mathrm{free}}\) 由 `logit()` 预计算 | [config.hpp](../../../src/navigation/perception/ROG-Map/rog_map/include/rog_map/rog_map_core/config.hpp) / [prob_map.h](../../../src/navigation/perception/ROG-Map/rog_map/include/rog_map/prob_map.h) / [rog_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map.cpp) | `Config::Config`、`ProbMap::isOccupied`、`isKnownFree`、`isUnknown`、`validateConfig` | 初始化 `occupancy_buffer_` 全 `0`（对应 `UNKNOWN`）；`validateConfig` 严格校验 \(p_{\min} < p_{\mathrm{free}} < 0.5 < p_{\mathrm{occ}} < p_{\max}\) 且 `batch_update_size == 1`。 |
| 坐标离散化与循环缓冲区寻址：\(\mathbf i_g = \lfloor \mathbf p/r\rfloor\)，\(i_{l,k} = \mathrm{norm}(i_{g,k} \bmod M_k)\)，\(\mathbf p_c = (\mathbf i_g + 0.5)r\) | \(r\) 为 `resolution`，\(M_k = 2 H_k + 1\) 为局部格数 `map_size_i` | [sliding_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/sliding_map.cpp) / [rog_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map.cpp) | `SlidingMap::posToGlobalIndex`、`globalIndexToLocalIndex`、`getLocalIndexHash`、`Kernel::snapshot` | 编译定义 `ORIGIN_AT_CORNER`；`Kernel::snapshot()` 将 `local_map_bound_min_d_` 减去 `0.5 * resolution` 转成 `GridMap3D::origin` 最小角点。 |
| 滑窗平移与滑出区域增量重置：\(\Delta\mathbf i = \mathbf i_{g,\mathrm{new}} - \mathbf i_{g,\mathrm{old}}\)，若 \(\lvert \Delta i_k\rvert > M_k\) 全图清零，否则只清滑出切片 | \(d_{\mathrm{slide}}\) 为 `map_sliding.threshold` | [rog_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map.cpp) / [sliding_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/sliding_map.cpp) / [prob_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/prob_map.cpp) | `Kernel::integrate`、`SlidingMap::mapSliding`、`clearMemoryOutOfMap`、`ProbMap::resetCell` | `Kernel::integrate` 在位姿超窗时先 `slideAllMap` 再融合当前帧；`resetCell` 将非未知格退回 `0` 并联动 `InfMap` / `ESDFMap` 减计数。 |
| 射线裁剪与命中/穿越缓存：虚拟高度、最大射程 \(\mathbf o + r_{\max}\hat{\mathbf d}\)、更新盒求交；沿 \(\mathbf o + r_{\min}\hat{\mathbf d} \to \mathbf p\) 步进 | \(\mathbf o\) 为 `cur_odom`，\(r_{\min}, r_{\max}\) 为 `ray_range` | [prob_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/prob_map.cpp) | `ProbMap::raycastProcess`、`insertUpdateCandidate`、`updateLocalBox`、`raycast_data_` | 触发虚拟顶/底、最大射程或 `local_update_box` 截断的端点将 `update_hit` 置 `false`（只清自由空间、不记命中）；同批次每个体素只入队一次 `update_cache_id_g`。 |
| 截断 Log-Odds 更新与球形膨胀联动：\(l \leftarrow \mathrm{clip}(l + n_{\mathrm{hit}}l_{\mathrm{hit}}, l_{\min}, l_{\max})\)（无命中则加 \(n_{\mathrm{miss}}l_{\mathrm{miss}}\)） | \(n_{\mathrm{hit}}\) 为 `hit_cnt`，\(n_{\mathrm{miss}} = \text{operation\_cnt} - \text{hit\_cnt}\) | [prob_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/prob_map.cpp) / [inf_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map/src/rog_map/inf_map.cpp) | `ProbMap::probabilisticMapFromCache`、`hitPointUpdate`、`missPointUpdate`、`InfMap::triggerJumpingEdge`、`updateInflation` | 同格同时存在命中与穿越时优先走 `hitPointUpdate`；状态跨越 `l_occ` / `l_free` 跳变时，按 `cfg_.spherical_neighbor` 增量增减 `InfMap` 膨胀计数。 |

## 仓库实现与配置

- [src/navigation/perception/ROG-Map/rog_map.cpp](../../../src/navigation/perception/ROG-Map/rog_map.cpp)
- [src/navigation/nav_common/perception/README.md](../../../src/navigation/nav_common/perception/README.md)

`occupancy_mapping: true` 启用，集中参数见 [rog_map.yaml](../../../config/perception/rog_map.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
