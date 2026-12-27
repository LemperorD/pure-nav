# M-detector：基于遮挡关系的运动事件检测

> **一句话看懂：** 怎么不靠深度学习、只用激光点云就把跑动的人或车揪出来？M-detector 利用**遮挡物理常识**——如果一个点落在“刚才还是空着、现在突然冒出来”或者“遮挡了原本可见的静态背景”的位置，就把它标记为运动事件点，再做体素聚类。

## 先读来源：论文与实现关系

- [H. Wu et al., Moving Event Detection from LiDAR Point Streams (2024)](https://www.nature.com/articles/s41467-023-44554-8)：原始论文，注意出版页提供的更正链接。
- [M-detector 本地 PDF](../research/papers/m-detector.pdf)：离线阅读；更正信息仍以出版页为准。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入原生遮挡分割与体素聚类，自主模式可选用。** 先读[感知算法总览](../navigation/PERCEPTION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


上游参数路径由 `dyn_obj` 命名空间限定，以下保留实际键名。来源：
[MID360 配置](../../../config/perception/m_detector.yaml)、
[DynObjFilter.cpp](../../../src/navigation/perception/M-detector/src/DynObjFilter.cpp)。
原生产品直接加载 YAML 并接收同帧配准扫描。当前配置沿用 MID360 的角向、遮挡和聚类参数。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `dyn_obj.buffer_delay / buffer_size` | `0.1 / 100000` | 输入缓冲延迟 s 与容量；增加延迟改善数据到齐概率但增加端到端延迟。 |
| `dyn_obj.depth_map_dur / max_depth_map_num` | `0.4 / 5` | 历史深度图时间长度 s 与最多图数，决定比较的历史跨度。 |
| `dyn_obj.points_num_perframe / max_pixel_points` | `30000 / 20` | 帧点数与每角像素最多存点数，影响容量与保留证据。 |
| `dyn_obj.frame_dur` | `0.02` | 输入帧时间尺度 s，参与历史缓冲数量计算。 |
| `dyn_obj.blind_dis` | `0.3` | 近距离盲区 m，排除不可靠近点。 |
| `dyn_obj.fov_up / fov_down / fov_left / fov_right` | `52 / -7 / 180 / -180` | 视场角，代码以度转换为弧度索引；须对应雷达实际覆盖。 |
| `dyn_obj.ver_resolution_max / hor_resolution_max` | `0.04 / 0.025` | 角像素分辨率 rad。随附加载器把这两个键分别读入 hor_resolution_max/ver_resolution_max，存在交叉赋值，移植前须确认，不能凭名字推断轴。 |
| `dyn_obj.depth_thr1` | `0.5` | case1 深度差门限 m。 |
| `dyn_obj.enter_min_thr1 / enter_max_thr1` | `0.5 / 0.5` | case1 进入事件的深度门限，具体分支见原实现。 |
| `dyn_obj.map_cons_depth_thr1 / depth_cons_depth_thr1` | `0.5 / 0.5` | case1 地图与深度一致性的深度误差门限 m。 |
| `dyn_obj.map_cons_hor_thr1 / map_cons_ver_thr1` | `0.05 / 0.05` | case1 角域邻域门限 rad，经角分辨率换成像素数。 |
| `dyn_obj.occluded_map_thr1` | `3` | case1 所需遮挡地图证据数量。 |
| `dyn_obj.v_min_thr2 / v_min_thr3` | `0.5 / 0.5` | case2/3 运动速度下门限，结合时间差判定，非逐帧位移。 |
| `dyn_obj.acc_thr2 / acc_thr3` | `7 / 15` | case2/3 加速度一致性阈值，过松会放入错误事件。 |
| `dyn_obj.occluded_times_thr2 / occluding_times_thr3` | `3 / 3` | case2/3 重复遮挡证据次数。 |
| `dyn_obj.case1_interp_en / case2_interp_en / case3_interp_en` | `true / false / false` | 各事件路径是否启用插值证据。 |
| `dyn_obj.interp_hor_thr / interp_ver_thr` | `0.03 / 0.03` | 深度插值角域邻域 rad。 |
| `dyn_obj.cluster_Voxel_revolusion` | `0.1` | 聚类体素分辨率；保留上游拼写，不擅改为 resolution。 |
| `dyn_obj.cluster_thrustable_thresold` | `0.1` | 聚类可信判据参数；保留上游拼写，不将它当作已校准概率。 |
| `dyn_obj.dyn_filter_en` | `true` | 内核生成输出点时使用的动态过滤选项。 |

### 原生参数约定

第三类遮挡计数使用加载器的实际键 `occluding_times_thr3`。角分辨率沿用上游加载顺序，`ver_resolution_max` 进入方位索引，`hor_resolution_max` 进入仰角索引，保证同一标定值保持相同投影。

### 概括性的调参顺序

先检查静态场景中移动雷达的误报；校正视场、角分辨率与时间缓冲，再分别调 case1/2/3 的几何一致性门限，最后评估聚类。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 点流 p_iᴸ,t_i 与自运动 T_WL(t_i)，封装为 `TerrainInput` 中的去畸变扫描、扫描末雷达位姿及会话。深度图和时间窗口由实例持有。 |
| 输出 | `movingPoints()` 返回当前帧运动点子集，沿用输入坐标、强度与时间。后续聚类关联估计障碍速度。 |

<div class="equation">p_old=T_LW(t_old)T_WL(t_i)p_iᴸ；r=‖p_old‖，方位 α=atan2(y,x)，仰角 β=atan2(z,√(x²+y²))。</div>
<div class="equation">以 (α,β) 关联历史深度，比较 Δr=r−r_history；事件判定还需遮挡次数、时间与邻域一致性。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`dyn_obj.depth_map_dur` 与 `max_depth_map_num` 决定历史证据时间尺度；`depth_thr1` 与 `depth_cons_depth_thr*` 是深度差门限而非速度。`v_min_thr2/3`、`acc_thr2/3` 进入运动一致性，不能因为名称相近就替换阈值。保留上游 `cluster_Voxel_revolusion`、`cluster_thrustable_thresold` 的原始拼写。

运动点检测要先区分传感器自身运动与环境变化。M-detector 利用点流的时空与遮挡关系判定运动事件；它不是从两帧点坐标差直接得到完整目标速度。

## 在完整导航链路中的位置

本算法读取配准扫描 \(\mathcal P_k^W\) 及所需的时空信息，提供局部证据或地形建模的一部分。结果还须形成完整 \(\mathcal T_k\)，再与本车能力 \(\boldsymbol\rho\) 共同生成通行查询 \(\chi_k\)。 本篇仍为未完整接入的动态点检测方法，不代表当前闭环已有对应输出。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 什么叫静态一致性

对静态世界点 P，观察者运动后，它在传感器系的坐标会变化，但变回共同参考系后应与过去几何相容。位姿与时间错误也会造成不相容，因此动态检测依赖可靠自运动补偿。


$$
\begin{aligned}
\bar{\mathbf P}^W&\approx\mathbf T_{WL}(t)\bar{\mathbf p}^L(t),\\
\bar{\mathbf p}_{\mathrm{old}}^L&=\mathbf T_{LW}(t_{\mathrm{old}})\bar{\mathbf P}^W,\\
\Delta r&=\|\mathbf p_{\mathrm{old}}^L\|-r_{\mathrm{history}}(\mathrm{direction}).
\end{aligned}
$$


这些式子只是解释可见性比较的几何基础，不是论文全部事件规则。要在相近方向、相容时间及遮挡条件下分析前后关系；Δr 大并不能直接等同“目标速度”。

## 2. 遮挡关系提供了什么信息

新点出现在过去认为可见空域，或历史表面被新结构遮挡，可能产生运动证据；物体离开后暴露的背景也可能引发变化。需要多个时空证据及一致性处理，避免把新显露静态背景、噪声和边缘误差误判成物体运动。

论文的重要组织方式是按点流处理事件，避免必须先等整帧再检测。论文区分点输出与聚类等处理后的帧输出，不能把点级计算延迟等同系统总延迟。

## 3. 与目标跟踪和避障的区别

运动点标签回答“哪些观测与静态环境不一致”；聚类回答“哪些点可能属于同一对象”；跟踪再估计身份、速度与不确定度；避障还要查询未来 O(t) 与本车轨迹的时空碰撞。

移除地图中的动态点，不意味着规划可以穿过实际仍在那里的人或车。动态障碍需要单独保留并预测。

## 4. 输入合同与工程代价

接入需明确逐点时间、雷达原点、自运动估计、历史缓冲、点标签和清理规则。位姿退化、连续玻璃、细结构、稀疏回波会放大可见性判断的不确定性。

自主运行时可把分割后的运动点交给地面聚类跟踪器，生成带速度、包围半径和有效期的 `DynamicObstacle`。地表和 ROG-Map 占据继续融合完整扫描。

## 5. 验证方法

静止场景中单独移动雷达，测误报；固定雷达让目标横穿，测检测与清除延迟；加入遮挡揭露背景，区分背景误报与真实运动。记录完整传感器到标签延迟，并注明输出模式。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 局部/世界变换与盲区裁剪：\(\mathbf p^L = \mathbf R_{WL}^\top(\mathbf p^W - \mathbf t_{WL})\)；盲区 \(\lVert \mathbf p^L\rVert_2^2 < d_{\mathrm{blind}}^2\) | \(\mathbf T_{WL} = (\mathbf R_{WL}, \mathbf t_{WL})\) 为 `sensor_pose`，\(d_{\mathrm{blind}}\) 为 `blind_dis` | [m_detector.cpp](../../../src/navigation/perception/M-detector/m_detector.cpp) / [DynObjFilter.cpp](../../../src/navigation/perception/M-detector/src/DynObjFilter.cpp) | `MDetector::movingPoints`、`DynObjFilter::filter`、`InvalidPointCheck` | 若帧间跨度超过 `buffer_delay + max_depth_map_num * depth_map_dur` 则自动 `init()` 重置；`DynObjFilter::init` 保留 `ver_resolution_max` 赋给 `hor_resolution_max` 的交叉加载映射。 |
| 球面深度投影与极值维护：\(\alpha = \operatorname{atan2}(y,x)\)，\(\beta = \operatorname{atan2}(z,\sqrt{x^2+y^2})\)，\(i_h = \lfloor(\alpha+\pi)/\Delta\alpha\rfloor\)，\(i_v = \lfloor(\beta+\pi/2)/\Delta\beta\rfloor\) | \(\mathbf p_{\mathrm{proj}} = \mathbf R_m(\mathbf p_{\mathrm{glob}}-\mathbf t_m)\)，\(r = \lVert\mathbf p_{\mathrm{proj}}\rVert_2\) | [DynObjFilter.h](../../../src/navigation/perception/M-detector/include/m-detector/DynObjFilter.h) / [DynObjFilter.cpp](../../../src/navigation/perception/M-detector/src/DynObjFilter.cpp) | `point_soph::GetVec`、`DepthMap::insert`、`DynObjFilter::SphericalProjection`、`Buffer2DepthMap` | `position = hor_ind * MAX_1D_HALF + ver_ind`（`MAX_2D_N = 564393`）；队列按 `buffer_delay` 延迟入图，最多轮转保留 `max_depth_map_num` 张图、每像素上限 `max_pixel_points` 点。 |
| Case 1 遮挡前景与静态三角插值：\(r < r_{\min,\mathrm{static}} - \theta_{\max}\) 等入门；插值 \(r_{\mathrm{interp}} = (1-\alpha-\beta)r_1 + \alpha r_2 + \beta r_3\) | \(\theta_{\min/\max}\) 含线性深度项 `k_depth_*`；\((\alpha,\beta)\) 为角域三角形重心坐标 | [DynObjFilter.cpp](../../../src/navigation/perception/M-detector/src/DynObjFilter.cpp) | `DynObjFilter::Case1`、`Case1Enter`、`Case1MapConsistencyCheck`、`DepthInterpolationStatic` | 空像素在 FoV 内（`CheckVerFoV`）退化调用 `CheckNeighbor`；邻域静态点一致性或三角插值（\(\alpha,\beta,\alpha+\beta\in(0,1)\)）接近则拒判；需满足 `occluded_map_thr1` 张图。 |
| Case 2 / Case 3 互遮挡与加速度一致性：\(v_i = \frac{\Delta r}{\Delta t}\)，\(\lvert v_i - v_c\rvert < \lvert t_i - t_c\rvert\cdot a_{\mathrm{thr}}\) | Case 2 为后移被遮（`v_min_thr2`, `acc_thr2`），Case 3 为前移遮挡（`v_min_thr3`, `acc_thr3`） | [DynObjFilter.cpp](../../../src/navigation/perception/M-detector/src/DynObjFilter.cpp) / [m_detector.yaml](../../../config/perception/m_detector.yaml) | `DynObjFilter::Case2`、`Case2IsOccluded`、`Case2VelCheck`、`Case3`、`Case3IsOccluding`、`Case3VelCheck` | 链式回溯历史图并联合 `MapConsistencyCheck` 与 `DepthConsistencyCheck`；累计次数分别达到 `occluded_times_thr2` / `occluding_times_thr3` 方确认。 |
| 体素聚类、地面剔除与簇可信度：\(\mathbf n^\top \mathbf p + 1 = 0\) 拟合局部地面并剔除 \(d < 0.10\,\text{m}\)；要求 \(\frac{N_{\mathrm{event}}}{N_{\mathrm{cluster}}} \ge \tau_{\mathrm{trust}}\) | 聚类体素分辨率 `Voxel_revolusion`（YAML `cluster_Voxel_revolusion`），\(\tau_{\mathrm{trust}}\) 为 `thrustable_thresold` | [DynObjCluster.cpp](../../../src/navigation/perception/M-detector/src/DynObjCluster.cpp) / [DynObjFilter.cpp](../../../src/navigation/perception/M-detector/src/DynObjFilter.cpp) | `DynObjCluster::Clusterprocess`、`RefineEvents`、`ground_estimate`、`event_extend`、`ground_remove`、`isolate_remove`、`esti_plane` | 当 `cluster_coupled` 或 `cluster_future` 为真时执行聚类并回写 `dyn_tag_cluster`；`MDetector::movingPoints` 在 `cluster_coupled` 开启时输出 `dyn_tag_cluster > 0` 的原始世界点。 |
| 管线混合融合（`kHybrid`）：全扫描聚类与前景精确 XYZ 匹配，命中 \(m \ge 3\) 且 \(5m \ge N_c\) 触发快速确认 | \(N_c\) 为全扫描簇点数，快速门限：`min_hits <= 2`、`min_span_s <= 0.05`、`min_displacement_m <= 0.06` | [dynamic_pipeline.cpp](../../../src/navigation/perception/terrain/dynamic_pipeline.cpp) / [dynamic_tracker.cpp](../../../src/navigation/perception/terrain/dynamic_tracker.cpp) | `DynamicPipeline::update`、`MotionSegmentationMode::kHybrid`、`DynamicTracker::matchForeground`、`updateWindow` | 区别于仅喂前景点的 `kMDetector` 模式，`kHybrid` 保留全扫描簇关联与静态抑制，仅用遮挡前景证据加速新航迹晋升。 |

## 仓库实现与配置

- [src/navigation/perception/M-detector](../../../src/navigation/perception/M-detector)

选择 `algorithms.dynamic_obstacles: m_detector` 启用，默认配置为 `cluster_tracker`。设备如果提供独立障碍跟踪回调，该回调优先。

返回[算法目录](../learning/ALGORITHMS.md)。
