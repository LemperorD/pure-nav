# Point-LIO：逐点时序与惯性融合

## 先读来源：论文与实现关系

- [D. He et al., Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry (2023)](https://doi.org/10.1002/aisy.202200459)：原始算法论文；先读状态设计与时间组织，再读实验。
- [Point-LIO 作者预印本](https://github.com/hku-mars/Point-LIO/files/10989136/Point-LIO_preprint.pdf)：作者公开版本。
- [Point-LIO 本地 PDF](../research/papers/point-lio.pdf)：离线阅读。
- [Kalman Filters on Differentiable Manifolds](https://arxiv.org/abs/2102.03804)：理解 IKFoM 的流形滤波背景。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：支持 24 维输入状态和 30 维输出状态，使用独立的增量体素索引。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 上游原名与当前适配对应

从 [state.hpp](../../../src/navigation/slam/Point-LIO-new/state.hpp) 查看两种状态的成员和误差块位置。
[filter.cpp](../../../src/navigation/slam/Point-LIO-new/filter.cpp) 根据工厂选择实例化
`Ikfom<InputState>` 或 `Ikfom<OutputState>`，两者共用 [ikfom.hpp](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp) 中的传播和观测更新。
下表是语义对应与实现路径，不宣称数值可以不经单位/离散化核对直接复制。

| 上游配置原名 | 当前配置/状态 | 对应关系与限制 |
| --- | --- | --- |
| `mapping.gyr_cov_input` | `noise.gyro_variance` | input-state 陀螺过程噪声方向；当前桥接直接填 Q 的旋转块 |
| `mapping.acc_cov_input` | `noise.acceleration_variance` | input-state 加速度过程噪声方向；填速度块 |
| `mapping.b_gyr_cov` / `mapping.b_acc_cov` | `noise.gyro_bias_variance` / `noise.acceleration_bias_variance` | 偏置过程噪声 |
| `mapping.lidar_meas_cov` | `solver.measurement_variance` | 每行点面残差的方差，观测行数变化时含义不变 |
| `mapping.extrinsic_R` / `mapping.extrinsic_T` | `frames.lidar_in_base.orientation_xyzw` / `position_m` | 旋转矩阵与四元数表示不同，必须核对变换方向 |
| `mapping.plane_thr` / `mapping.match_s` | 项目 `matching.*` | 体素近邻、平面阈值与基于量程的点面门限 |
| `mapping.acc_cov_output` / `mapping.gyr_cov_output` / `mapping.imu_meas_acc_cov` / `mapping.imu_meas_omg_cov` | 输出模型的默认常量 | 角速度和比力的随机游走与 IMU 量测噪声 |
| `mapping.satu_acc` / `mapping.satu_gyro` / `mapping.extrinsic_est_en` | `solver.acceleration_saturation_mps2` / `solver.gyro_saturation_rps` | 输出模型逐轴屏蔽饱和观测，雷达外参固定标定 |

24 维误差状态由位置、旋转、雷达外参旋转与平移、速度、两种偏置和重力八个三维局部块组成。
30 维输出状态在速度后插入角速度和比力，重力在两个偏置之前。导航接口从中读取位姿、速度和角速度。

当前配置：[ `config/slam/pointlio.yaml` ](../../../config/slam/pointlio.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `pointlio` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frames.initial_pose.position_m` | `[0.0, 0.0, 0.0]` | 三维平移 m；initial_pose 是初始位置，lidar_in_base 是雷达到基准体的安装平移。 |
| `frames.initial_pose.orientation_xyzw` | `[0.0, 0.0, 0.0, 1.0]` | 单位四元数 [x,y,z,w]；旋转方向由父配置块决定，不能填欧拉角。 |
| `frames.lidar_in_base.position_m` | `[-0.011, -0.02329, 0.04412]` | 三维平移 m；initial_pose 是初始位置，lidar_in_base 是雷达到基准体的安装平移。 |
| `frames.lidar_in_base.orientation_xyzw` | `[0.0, 0.0, 0.0, 1.0]` | 单位四元数 [x,y,z,w]；旋转方向由父配置块决定，不能填欧拉角。 |
| `imu.gravity_mps2` | `9.80665` | 重力模长 m/s²；须与驱动单位和惯性模型一致。 |
| `imu.max_gap_s` | `0.05` | IMU 相邻采样允许间隔 s，超限属时序问题而非量测噪声。 |
| `map.voxel_size_m` | `0.2` | 公共地图的去重体素边长，单位 m。 |
| `map.index_resolution_m` | `0.5` | 点面匹配时用于查找近邻的体素边长，单位 m。 |
| `map.max_points` | `200000` | 公共匹配地图点数预算；影响内存与保留范围。 |
| `matching.max_distance_m` | `1.0` | 最近邻匹配最大距离 m；大值增多候选也增大错误关联风险。 |
| `matching.plane_tolerance_m` | `0.1` | 项目平面拟合容差 m；不保证与上游同名/近名判据完全等价。 |
| `matching.plane_eigenvalue_ratio` | `0.1` | 局部协方差特征值平面性门限，无量纲；越严格越少几何量测。 |
| `matching.min_matches` | `6` | 允许几何更新的最少有效匹配数。 |
| `state.validity_ms` | `100.0` | 状态有效期 ms；不是更新频率。 |
| `solver.measurement_variance` | `0.01` | 米制点面残差量测方差 m²；小值更信任平面约束。 |
| `solver.initial_covariance` | `1.0` | 初始化协方差对角缩放；状态含 m/rad/速度等混合单位，不能当单一物理方差。 |
| `noise.gyro_variance` | `0.0001` | 传入滤波过程噪声矩阵的陀螺噪声系数；具体离散化由后端 predict 实现，不再平方。 |
| `noise.acceleration_variance` | `0.01` | 传入过程噪声矩阵的加速度噪声系数，不再平方；不要与标准差配置混用。 |
| `noise.gyro_bias_variance` | `1e-06` | 陀螺偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |
| `noise.acceleration_bias_variance` | `1e-06` | 加速度偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |

### 概括性的调参顺序

先校准时间、IMU 单位和外参，再用静态和旋转回放验证传播。然后调公共地图分辨率、匹配距离和平面门限，最后调过程噪声和量测方差。每次对照有效匹配数、残差和轨迹误差，不以“点云看起来重合”作为唯一指标。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | `LocalizationInput`：N 个带逐点时间的 pᵢᴸ∈R³（m），M 个 IMU (a_m,ω_m,t)，以及标定 T_IL 和初始 T_WI。IMU 历史须覆盖扫描及上次积分边界。 |
| 输出 | `NavigationState`：T_WI/T_WB∈SE(3)、v_W∈R³（m/s）、角速度、健康状态及期限；另有同一扫描身份的配准点云 {pᵢᵂ} 和雷达原点。导航接口没有完整协方差字段。 |

<div class="equation">pᵢᵂ=R_WI(tᵢ)(R_IL pᵢᴸ+t_IL)+p_WI(tᵢ)；rᵢ=nᵢᵀ(pᵢᵂ−qᵢ)∈R，单位 m。</div>
<div class="equation">滤波预测 P⁻=F P Fᵀ+G Q Gᵀ；线性化 r≈r₀+Hδx，量测协方差 R_r=measurement_variance·I。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`map.voxel_size_m` 决定保留几何尺度，`matching.max_distance_m` 限制关联候选，`matching.plane_tolerance_m` 和 `matching.plane_eigenvalue_ratio` 决定哪些候选能形成平面。之后 `solver.measurement_variance` 才决定已通过检查的残差权重；不能用大噪声代替关联拒绝。`noise.*` 进入传播 Q，`solver.initial_covariance` 只设置初值；减小初始协方差不会提高标定精度。

Point-LIO 的学习重点是：雷达一帧并非同一时刻采样，估计可以沿点的采样时间推进。高带宽来自处理与更新的组织方式，不能仅把发布线程频率调高。

## 在完整导航链路中的位置

本算法处于“\(\mathcal Z_k\) → \(\hat{\mathbf x}_k\)”的定位环节。接入层再恢复底盘状态 \(\mathcal S_k\)，生成 \(\mathcal P_k^W\) 与扫描原点，供后续环境更新；滤波状态本身不是通行地图。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 未知量与观测是什么

用 R、p、v 表示 IMU 在世界系的旋转、位置和速度，b_g/b_a 表示偏置，g 表示重力；外参描述雷达到 IMU 的刚性变换。本文先用这些物理量解释共同运动学，不把简化符号表当作完整 24 维内存布局。

IMU 提供角速度与比力，雷达提供 pᵢᴸ 和采样时刻 tᵢ。默认输入模型用去偏读数传播。输出模型用估计的角速度和比力传播，在真实 IMU 时刻校正这两个量及其偏置。


$$
\begin{aligned}
\mathbf p_{k,i}^W&=\mathbf R_{WI}(t_{k,i})(\mathbf R_{IL}\mathbf p_{k,i}^L+\mathbf t_{IL})+\mathbf p_{WI}(t_{k,i}),\\
r_{k,i}&=\mathbf n_i^\mathsf T(\mathbf p_{k,i}^W-\mathbf a_i^W).
\end{aligned}
$$


\(\mathbf a_i^W\)、\(\mathbf n_i\) 是局部地图平面上的点与单位法向，\(r_{k,i}\) 为米制点面残差。外参错误、时间错配、假平面都会进入残差，滤波器未必能区分它们与真正运动。

### 原生状态的具体组成

`InputState` 的局部自由度按 [p, R, R_IL, t_IL, v, b_g, b_a, g] 排列为八个三维块，共计 24 维。旋转块在 SO(3) 上以单位四元数保存，每个块对应三个局部误差分量。外参保持标定值。


$$
\begin{aligned}
\dot{\mathbf p}&=\mathbf v,\qquad \dot{\mathbf R}=\mathbf R[\boldsymbol\omega_m-\mathbf b_g]_\times,\\
\dot{\mathbf v}&=\mathbf R(\mathbf a_m-\mathbf b_a)+\mathbf g,\\
\frac{\partial\dot{\mathbf v}}{\partial\delta\boldsymbol\theta}&=-\mathbf R[\mathbf a_m-\mathbf b_a]_\times,\qquad
\frac{\partial\dot{\mathbf v}}{\partial\mathbf b_a}=-\mathbf R.
\end{aligned}
$$


[a]× 是叉乘矩阵，满足 [a]×b=a×b。最后两项解释姿态与加速度偏置为何能影响速度预测，也说明重力与姿态初值错误会被积分成位置漂移。

### 如何阅读模板滤波器

1. `predict` 用当前速度、姿态推进位置和速度。姿态右乘机体系角增量的指数映射，保留小于或等于 10⁻⁷ rad 的微小转动。
2. `linearize` 在传播后的姿态处计算误差转移矩阵 F，按原实现更新 P ← F P Fᵀ + Δt² Q。输入模型用读数减偏置，偏置增加会减小用于传播的角速度或比力。输出模型直接使用状态中的角速度和比力，因此这两组雅可比的符号相反。
3. `observeImu` 只用于 `OutputState`。每个轴的观测等于运动状态加偏置。读数绝对值达到对应门限的 99% 时跳过该轴，其余轴照常更新。
4. `update` 对同一时间组只匹配一次。点面雅可比 H 只有位姿六列。超过六行时，`compressObservation` 对 H 做 QR 分解，并对残差施加相同的正交变换。等方差噪声在变换后仍然独立，六行以外的雅可比为零，可以丢弃对应残差。
5. `correct` 在同一个切空间内逐行更新。每行先从残差中减去已有增量的贡献，再更新增量和协方差。最后 `inject` 一次性把整组增量加到欧氏状态并右乘到旋转状态。这样既能处理单点，也无需对大矩阵求逆。

## 2. 为什么更新必须尊重逐点时间

传统“所有点贴扫描末时刻”会把扫描期间运动误差写进地图。点级方法按时间传播状态并利用几何约束修正；本仓库把**相同逐点时间的点分组**，按不同时间组推进传播与观测，不保证每个输入点都触发一次对外状态发布。

在局部误差状态 δx 中，r≈r₀+Hδx。滤波把残差与先验协方差组合，修正姿态、位置等耦合量；姿态更新在流形上完成，不能直接把旋转矩阵元素当普通状态相加。

### 匹配时如何选取五个近邻

公共 SLAM 层先按 `voxel_size_m` 去重，限制地图总点数，并把新体素的首个点交给索引。
[voxel_index.cpp](../../../src/navigation/slam/Point-LIO-new/voxel_index.cpp) 用 `index_resolution_m` 划分搜索网格。每个轴的坐标除以格宽后向下取整，负坐标也遵循左闭右开的区间。

每次查询只遍历中心格及相邻的 26 格。候选点与查询点的距离必须小于 `matching.max_distance_m`。
索引按距离递增返回最近的五点，不足五点时公共层跳过该次平面拟合。
因此单独扩大距离门限不会扩大搜索的格数。等距点按遍历顺序保留。

## 3. 一次扫描的计算流程

1. 校验扫描身份、点时间范围和 IMU 覆盖，初始化重力、状态及外参。
2. 沿采样时序用惯性信息传播，建立运动补偿和状态预测。
3. 查询邻域，检查邻域是否能可靠拟合平面，构造残差/Jacobian。
4. 在有效几何证据下更新滤波，按统一地图策略融合点。
5. 导出状态及当前帧配准扫描，保留真实雷达原点、扫描身份与健康状态。

## 4. 一个时间误差的例子

机器人以 1 rad/s 旋转，10 m 处的点错配 10 ms，横向误差量级约为 10×1×0.01=0.10 m。这不是距离传感器本身的噪声，而是时序误差；调大点面量测噪声只能弱化影响，无法修好同步。

## 5. 参数与失败条件

逐点时间是否可靠优先于迭代次数；匹配半径过小会失配，过大可能关联错误表面；平面判定太松会接受角点/薄物体；地图体素过大损失细节，过小增加查询成本。

静止数据难以充分识别所有偏置与外参；长走廊、稀疏场景和快速振动仍可能退化。将 `solver.imu_model` 设为 `output` 可启用 30 维状态。传播使用状态中的角速度和比力，真实 IMU 采样时按轴更新，接近饱和的轴本次跳过量测校正。固定外参和本机采样频率应按设备校验。

## 6. 怎样验证

记录点时间分布、IMU 最大间隔、有效匹配数、点面残差和状态。分别测试静止、原地转动与平移，再故意注入时间偏移；用相同输入与共享地图策略比较三个原生产品。

## 仓库实现与配置

- [模板滤波器](../../../src/navigation/slam/Point-LIO-new/ikfom.hpp)
- [整组更新对照、微小转动与饱和测试](../../../src/navigation/nav_common/test/slam/test_pointlio_ikfom.cpp)
- [产品装配](../../../src/navigation/slam/Point-LIO-new/product.cpp)和[参数解析](../../../src/navigation/slam/Point-LIO-new/parameters.cpp)
- [近邻与模型配置测试](../../../src/navigation/nav_common/test/slam/test_pointlio_product.cpp)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: pointlio`，实际参数见 [config/slam/pointlio.yaml](../../../config/slam/pointlio.yaml)。产品使用增量体素索引做逐点时间组匹配，默认选 `input`，支持切换 `output`。先验地图提供从初始位姿开始的局部匹配。

返回[算法目录](../learning/ALGORITHMS.md)。
