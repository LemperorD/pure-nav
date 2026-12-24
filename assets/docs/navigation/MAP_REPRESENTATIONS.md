# 地图总览：感知输出、先验导入与全局 / 局部规划


## 先回答最关心的四个问题

以下按 **2026-12-06 当前仓库实现**说明。这里的“层”指不同用途的数据，不是楼层；单张地形图里的高程、坡度等字段也不各算一张地图。

| 问题 | 当前实现的答案 |
|---|---|
| 感知层输出几层地图？ | 自主运行的合同是 **2 类地图快照：`surface` 地表 + 可选 `volume` 三维占据**；另外有 **1 类可选 ESDF 距离调试切片**。不是三个独立的规划地图。各层是否有有效数据取决于模式、配置和后端。 |
| 导航先验导入几张？ | 自主运行框架要求 **1 份 XYZ / XYZI 点云先验**供 SLAM 使用；网页可额外加载 **1 套 YAML + PGM 底图**作背景。没有另行导入“全局规划地图”和“局部规划地图”的配置。 |
| 全局规划用什么？ | 当前 `TerrainMap.surface`，经 `TerrainGuard` 与车体能力检查后生成临时二维代价数组，再交给 JPS，默认后端随后用同一栅格构建二维 ESDF 优化。不是直接使用先验点云、网页 PGM 或 ROG 三维占据。 |
| 局部规划用什么？ | 默认 `grid_esdf_ego` 使用最新 `surface`、`volume`、动态预测和全局近端子目标，进行无局部 ESDF 的反弹优化。旧 `jps_bspline` 仍为二维重规划。 |

**“全局 / 局部”目前是规划阶段的名字，不意味着已经拥有“全场静态地图 + 车旁滚动地图”两套规划地图。** 全局规划能走多远，取决于地形后端实际提供的 `surface` 范围和有效证据。

## A. 导航启动时到底读了什么

![先验点云与网页底图的用途分流](../media/map-inputs.svg)

- `config/navigation.yaml → prior_map`：读取为 `PointCloudMap`，调用 `slam_->setPriorMap(map_)`。`NavigationRuntime` 没有把它自动投影为 `TerrainMap.surface`，也没有用它初始化 ROG 的全场占据。
- `config/ui.yaml → web.prior_map`：可选的二维显示底图。YAML 保存分辨率、原点及图像引用，PGM 保存像素；这是同一套地图的两个文件。网页提示也明确写着“仅作参考，规划使用实时地形”。
- 仿真 `assets/simulation/maps/*.yaml` 的 `origin` 已换算到 `Map=World`；原 guganav 中以出生时 odom 为起点的地图已加上红方出生平移，避免底图与里程计/地形错位。
- `output_map`：建图保存的输出点云，**不是第三份输入先验**，也不保存完整地形语义、占据快照或 ESDF。

默认配置是 `mode: mapping`、`motion: remote`、`prior_map: ""`，因此默认遥控建图不要求加载先验。上表的“1 份必填”针对自主运行；不能理解为所有模式启动都自动加载一张地图。

## B. 感知输出如何计数

![地表、三维占据和距离切片的来源与用途](../media/map-perception.svg)

| 数据 | 内容和来源 | 当前规划是否直接使用 |
|---|---|---|
| `TerrainMap.surface` / `GridMap2D` | 地形后端 `analyze()` 产生。每个 x/y 格子保存一层地表及高程、法向、坡度、支撑、净空、台阶、落差、通行性、代价与时效 | **是**，全局和局部都读它 |
| `TerrainMap.volume` / `GridMap3D` | ROG 当前扫描射线更新生成三态体素快照；默认分辨率 0.2 m、滑动窗口配置 20 × 20 × 6 m，实际格数由内核调整 | **是**，默认局部规划检查三维车体包络；旧二维后端不使用 |
| `distanceSlice(z)` / 调试 `esdf` | ROG ESDF 在一个高度上的距离采样，距离存入点的 `intensity`；运行时请求高度为状态 z + 0.2 m，内核对齐到体素中心 | **否**，默认全局 ESDF 直接来自二维代价图，局部不需要 ESDF |
| SLAM 点云 `map` | 建图累计几何或定位用的先验几何，属于定位 / 建图链路 | **否**，不等同可通行地形 |
| `TerrainMap.passages` | 通道几何列表，是合同扩展字段，不是一张已打通的独立地图 | 当前二维产品不支持 Passage / Overhang 通行 |

因此，**网页有点云、占据、地形、ESDF 四种可选显示数据，不等于感知输出四张规划地图**。ROG 的概率层、膨胀层是内部表示；导出的 `volume` 是原始占据分类，没有把膨胀层另算成规划输入。`surface` 本身也不是高程图之外再附加一张坡度图、一张支撑图：这些信息存于同一 `TerrainCell`。

三维 ESDF 在 `config/perception/rog_map.yaml` 中默认关闭。全局样条拟合后按需对车体通行栅格做二维距离变换，局部使用三维占据与动态预测。三维占据里的空闲空间可能位于坑洞上方，地表支撑检查会在二维通行栅格中将这里标为障碍。 [两级规划](GRID_ESDF_EGO.md) · [距离场的数据来源](../perception-algorithms/ESDF.md)

## C. 全局与局部规划实际怎样读地图

![共同的地形输入与两个规划阶段](../media/map-planners.svg)

`NavigationRuntime::planningInput()` 将当前 `terrain_` 放入 `PlanningInput`；`planGlobal()` 和 `planLocal()` 都调用这个入口。两个规划器是独立实例以避免并发访问同一算法对象，**不是两套独立地图源**。由于调用时刻不同，它们可能拿到不同版本的同源地形快照。

以下描述保留的旧 `jps` / `jps_bspline` 后端；默认后端的全局、局部流程已经分开：

1. 读取 `in.terrain.surface`，检查地图、状态、任务及车体参数有效性。
2. `TerrainGuard` 检查支撑、地形类别、坡度、台阶、落差、净空、格子年龄和保守车体足迹；未知不直接放行。
3. 创建与 `surface` 同尺寸的临时 `costs[]`：默认 254；检查通过的格子使用 `traversal_cost`，上限 252。这才是 JPS 实际读取的二维代价图。
4. JPS 搜索，并对输出路径做足迹与沿边复核。局部 `jps_bspline` 还尝试平滑；失败或复核不通过时保留已检查的 JPS 路径。

**旧二维后端没有从全局路线中截取前方一段作为子目标。** 它先检查传入路线的任务、会话、时效等，再对最新地形调用同一个规划过程，仍搜索当前状态到同一最终目标。默认 `grid_esdf_ego` 则沿全局路线截取约两秒的近端子目标，在局部窗口中使用三维占据和动态预测绕障。

若目标在 `surface` 覆盖外，或途中地表未知 / 过期，即使先验点云和网页背景画出了道路，当前规划也不能据此补出通路。要实现更完整的远距离导航，还需明确全局可通行地图的构建、在线更新；局部子目标已实现，但全场通行图构建不属于先验加载功能。

## D. 为什么仿真看起来已经有全场地图

![遥控建图、实车自主和仿真三条地图链路](../media/map-modes.svg)

`sim_navigation.cpp` 使用真值定位和 `terrainTruth()`；Gazebo 地形来自场景碰撞几何采样，全局读取这份 `surface`，默认局部还读取由静态碰撞真值保守体素化的 `volume`。仿真雷达另行生成 ROG 占据和可选 ESDF 显示数据。**仿真通路不是从网页 PGM 先验中读出来的，也不能证明实车的点云到完整地形语义转换已经完成。**

实车自主框架要求后端提供 `terrain`、配准扫描和车体能力；`PersistentVoxelMap` / `PerFrameHeightMap` 算法内核本身不等于完整有效的 `TerrainMap`。遥控建图则只运行 SLAM 和可选占据更新，不会调用自主 `terrain->analyze()`。

## E. 对照代码的位置

| 要验证的结论 | 源码入口 |
|---|---|
| 地图字段与单层地表合同 | [`nav_ds.hpp`](../../../src/core/data/nav_ds.hpp)：`TerrainCell`、`TerrainMap`、`PlanningInput` |
| 先验只交给 SLAM；感知快照；两个规划入口 | [`navigation_runtime.cpp`](../../../src/navigation/nav_common/runtime/navigation_runtime.cpp)：构造函数、`perceive`、`planningInput`、`planGlobal`、`planLocal` |
| JPS 真正的地图输入和局部重规划行为 | [`planner/factory.cpp`](../../../src/navigation/nav_common/planner/factory.cpp)：`globalPlan`、`localPlan`、`plan` |
| ROG 占据与距离切片 | [`rog_map.cpp`](../../../src/navigation/perception/ROG-Map/rog_map.cpp)、[`rog_map.yaml`](../../../config/perception/rog_map.yaml) |
| 网页先验及显示图层 | [`ui.yaml`](../../../config/ui.yaml)、[`web/app.js`](../../../src/ui/web/app.js) |
| 仿真真值来源 | [`sim_navigation.cpp`](../../../src/app/sim_navigation.cpp)、[`gazebo_sim.cpp`](../../../src/simulation/backends/gazebo_sim/gazebo_sim.cpp) |

以下继续解释地图职责及 2D / 2.5D / 3D 的建模差别。


[感知模块](PERCEPTION.md)先按任务把环境处理结果分成不同类型的 Map。本篇进一步说明地图的职责与维度是两回事。\(\mathcal M_0\) 表示“事先获得的资料”，\(\mathcal M_k^{\mathrm{loc}}\) 表示“当前在线维护的局部证据”；它们都可能采用点云、栅格或体素。规划最终需要的是可查询的地形 \(\mathcal T_k\)，不是仅凭地图文件存在就能运行。

## 1. 先把三种地图职责分开

| 地图 | 数据怎样产生 | 怎样进入导航 | 能否替代其他地图 |
|---|---|---|---|
| 先验几何 \(\mathcal M_0\) | 前一次建图保存 | 定位匹配、初始化、离线构造环境 | 不能代表当前临时障碍或有效地形证据 |
| 局部证据 \(\mathcal M_k^{\mathrm{loc}}\) | 当前扫描与历史窗口更新 | 在线占据、自由 / 未知及变化证据 | 窗口外不自动具有全场连通信息 |
| 地形快照 \(\mathcal T_k\) | 点云、局部证据、地表分析 | 支撑、坡度、台阶、净空及足迹查询 | 不能从一个裸占据概率推断全部语义 |

导航模式继续更新局部地图，但不必改写先验几何文件。全场规划若需要全局通行图，必须明确其构建与更新过程；当前产品不会自动由先验点云生成全场地形。

## 2. 所有栅格先统一索引与空间位置

分辨率为 \(r\)，原点为 \(\mathbf o\) 时，二维格子索引为：

$$
(i,j)=\left(
\left\lfloor\frac{x-o_x}{r}\right\rfloor,
\left\lfloor\frac{y-o_y}{r}\right\rfloor
\right).
$$

二维索引决定“在哪个格子存数据”，不决定存的是什么。三维体素再增加 z 的同类索引。原点、分辨率、边界、参考系、会话和版本必须随地图一起传递；不同分辨率的两张图不能直接按同一下标比较。

## 3. 2D：存障碍或代价，适合单层平面搜索

二维占据图保留每格的占据状态或概率；代价图保留规划偏好。代价并不天然等于概率。把三维点云投到二维前，必须定义哪个高度带会与车体碰撞。

平面场地上这种表示直接、查询快。坡面上的固定高度裁剪可能把地面误判成障碍；保留最高点又可能封死可穿越横梁。因此需要地表模型帮助解释点的相对高度。

## 4. 2.5D：二维索引加一层地表

单层高程可写成 \(z=h_k(x,y)\)，并为每格保存法向、粗糙度和顶棚信息。局部平面模型及坡角为：

$$
\begin{aligned}
z&=ax+by+c,\\
\mathbf n&=\frac{[-a,-b,1]^\mathsf T}{\sqrt{a^2+b^2+1}},\\
\alpha&=\arccos(\mathbf n^\mathsf T\mathbf e_z),\qquad
\mathbf e_z=[0,0,1]^\mathsf T.
\end{aligned}
$$

\(h_k\) 和 \(\mathbf n\) 进入地形快照，再与车体能力一起生成 \(\chi_k\)。当前 `TerrainMap.surface` 的 `GridMap2D` 每格带高程与语义，属于单层 2.5D 表达。

单层高度不能同时表示同一 x/y 的桥面和桥下道路。保存顶棚可以描述地面上方的净空，但不等同多层道路拓扑已经建立。

## 5. 3D：保留体积占据证据

令 \(p_k(v)\) 是体素 v 的占据概率，\(\ell_k(v)\) 是 log-odds。常见独立体素模型为：

$$
\begin{aligned}
\ell_k(v)&=\log\frac{p_k(v)}{1-p_k(v)},\\
\ell_k(v)&=\operatorname{clip}\!\left(
\ell_{k-1}(v)+\ell_{\mathrm{obs},k}(v)-\ell_0(v),\ell_{\min},\ell_{\max}\right),\\
p_k(v)&=\frac{1}{1+\exp[-\ell_k(v)]}.
\end{aligned}
$$

当前扫描的原点与端点决定哪些体素得到自由或命中证据，未观测位置仍未知。滑窗、裁剪、饱和与时间策略由具体实现决定。ROG-Map 提供这一类占据快照。

三维空闲只说明车身可能不碰撞，不能说明轮子下面有地面。必须与地表、支撑、车体姿态结合后，才能给地面车规划。

## 6. 距离场、多层与规划需求

ESDF 为位置提供到障碍的距离 \(d(\mathbf p)\)；有梯度的查询可服务轨迹优化，但不提供地面支撑。多层地表需要层号与层间连接，不能让机器人在同一 x/y 瞬间跳到另一层。

| 表达 | 规划可查询什么 | 仍需补充什么 | 当前工程 |
|---|---|---|---|
| 点云 | 几何邻域与匹配 | 空闲、支撑、净空语义 | LIO 与先验 |
| 2D 障碍 / 代价 | 节点和边可行性 | 高度与朝向信息 | JPS 内部输入 |
| 单层 2.5D | 高程、法向、台阶、净高 | 多层表面与连接 | `TerrainMap.surface` |
| 3D 占据 | 体积碰撞证据 | 支撑、地表、运动约束 | ROG-Map → `volume` |
| ESDF | 距离与可能的梯度 | 支撑、未知与时间策略 | 默认全局已接入二维 ESDF；三维调试切片可选 |
| 多层地表 | 不同层的行驶区域 | 连通图与跨层运动约束 | 当前二维产品未支持 |

将不同 Map 按查询需求组合后，继续阅读[规划建模](PLANNING.md)，理解路径和轨迹如何使用这些环境信息。
