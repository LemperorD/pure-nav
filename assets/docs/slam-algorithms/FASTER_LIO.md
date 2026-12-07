# Faster-LIO：紧耦合滤波与 iVox 的边界

## 先读来源：论文与实现关系

- [C. Bai et al., Faster-LIO: Lightweight Tightly Coupled Lidar-Inertial Odometry Using Parallel Sparse Incremental Voxels (2022)](https://doi.org/10.1109/LRA.2022.3152830)：原始论文；地图加速与滤波模型分开阅读。
- [Faster-LIO 本地 PDF](../research/papers/faster-lio.pdf)：离线阅读。
- [FAST-LIO2: Fast Direct LiDAR-Inertial Odometry](https://arxiv.org/abs/2107.06829)：上游算法背景，不是第四个原生 SLAM 产品。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入迭代误差状态滤波内核。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 上游原名与当前适配对应

命名依据 [上游 mid360.yaml](../../../src/navigation/slam/faster-lio/config/mid360.yaml) 与
[当前 filter.cpp](../../../src/navigation/nav_common/slam/backends/fasterlio/filter.cpp)。

| 上游原名 | 当前键 | 是否同一实现 |
| --- | --- | --- |
| `mapping.gyr_cov` / `mapping.acc_cov` | `noise.gyro_variance` / `noise.acceleration_variance` | 过程噪声角色对应，按 predict 离散化核对单位，不直接承诺数值一致 |
| `mapping.b_gyr_cov` / `mapping.b_acc_cov` | 两个 `noise.*_bias_variance` | 偏置噪声角色对应 |
| `max_iteration` | `solver.iterations` | 传入上游迭代滤波初始化的上限 |
| `mapping.extrinsic_R` / `mapping.extrinsic_T` | `frames.lidar_in_base.*` | 表示转换及方向需核对 |
| `esti_plane_threshold` | `matching.plane_tolerance_m` | 项目换用了共享匹配判据，不能称为完全等价别名 |
| `ivox_grid_resolution` / `ivox_nearby_type` | 未接入 | 当前使用 PCL KD-tree/共享体素图，不是论文 iVox 地图速度路径 |
| `filter_size_surf` / `filter_size_map` / `cube_side_length` | 非直接映射 | 当前公共地图以 `map.voxel_size_m/max_points` 管理，不能直接迁移数值 |

上游重力在 S² 上的局部自由度是 2；虽然重力存储为三维向量，当前滤波误差维度为 23，
不能把“每个对象三个分量”机械相加当作误差协方差维度。

当前配置：[ `src/navigation/nav_common/slam/backends/fasterlio/config.yaml` ](../../../src/navigation/nav_common/slam/backends/fasterlio/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `fasterlio` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frames.initial_pose.position_m` | `[0.0, 0.0, 0.0]` | 三维平移 m；initial_pose 是初始位置，lidar_in_base 是雷达到基准体的安装平移。 |
| `frames.initial_pose.orientation_xyzw` | `[0.0, 0.0, 0.0, 1.0]` | 单位四元数 [x,y,z,w]；旋转方向由父配置块决定，不能填欧拉角。 |
| `frames.lidar_in_base.position_m` | `[0.0, 0.0, 0.0]` | 三维平移 m；initial_pose 是初始位置，lidar_in_base 是雷达到基准体的安装平移。 |
| `frames.lidar_in_base.orientation_xyzw` | `[0.0, 0.0, 0.0, 1.0]` | 单位四元数 [x,y,z,w]；旋转方向由父配置块决定，不能填欧拉角。 |
| `imu.gravity_mps2` | `9.81` | 重力模长 m/s²；须与驱动单位和惯性模型一致。 |
| `imu.max_gap_s` | `0.05` | IMU 相邻采样允许间隔 s，超限属时序问题而非量测噪声。 |
| `map.voxel_size_m` | `0.2` | 项目公共地图的去重体素边长 m；不是上游 iVox/hash 参数的直接别名。 |
| `map.max_points` | `200000` | 公共匹配地图点数预算；影响内存与保留范围。 |
| `matching.max_distance_m` | `1.0` | 最近邻匹配最大距离 m；大值增多候选也增大错误关联风险。 |
| `matching.plane_tolerance_m` | `0.1` | 项目平面拟合容差 m；不保证与上游同名/近名判据完全等价。 |
| `matching.plane_eigenvalue_ratio` | `0.1` | 局部协方差特征值平面性门限，无量纲；越严格越少几何量测。 |
| `matching.min_matches` | `6` | 允许几何更新的最少有效匹配数。 |
| `state.validity_ms` | `100.0` | 状态有效期 ms；不是更新频率。 |
| `solver.iterations` | `4` | 求解最大迭代数；增加计算预算，不保证模型正确或任意问题可解。 |
| `solver.convergence_epsilon` | `0.001` | 状态增量收敛阈值；各状态量混合单位，需按后端定义使用。 |
| `solver.measurement_variance` | `0.01` | 米制点面残差量测方差 m²；小值更信任平面约束。 |
| `solver.initial_covariance` | `1.0` | 初始化协方差对角缩放；状态含 m/rad/速度等混合单位，不能当单一物理方差。 |
| `noise.gyro_variance` | `0.0001` | 传入滤波过程噪声矩阵的陀螺噪声系数；具体离散化由后端 predict 实现，不再平方。 |
| `noise.acceleration_variance` | `0.0001` | 传入过程噪声矩阵的加速度噪声系数，不再平方；不要与标准差配置混用。 |
| `noise.gyro_bias_variance` | `1e-05` | 陀螺偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |
| `noise.acceleration_bias_variance` | `1e-05` | 加速度偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |

### 概括性的调参顺序

先校准时间、IMU 单位和外参，再用静态/旋转回放验证传播；然后调公共地图分辨率、匹配距离和平面门限；最后调过程噪声、量测方差和迭代预算。每次对照有效匹配数、残差和轨迹误差，不以“点云看起来重合”作为唯一指标。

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

Faster-LIO 需要分两层学习：LIO 如何估计运动，以及原论文如何用稀疏增量体素加速近邻查询。本工程保留前者的滤波内核，地图查询经过统一适配。

## 在完整导航链路中的位置

本算法处于“\(\mathcal Z_k\) → \(\hat{\mathbf x}_k\)”的定位环节。接入层再恢复底盘状态 \(\mathcal S_k\)，生成 \(\mathcal P_k^W\) 与扫描原点，供后续环境更新；滤波状态本身不是通行地图。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 紧耦合意味着什么

紧耦合直接让雷达几何残差参与惯性状态更新，而非先独立算出两条位姿再平均。状态包含姿态、位置、速度、偏置及其他算法定义量，旋转误差在局部切空间表达。


$$
\begin{aligned}
\hat{\mathbf x}_k^-&=f(\hat{\mathbf x}_{k-1},\mathrm{IMU},\Delta t),\\
r_i(\mathbf x)&=\mathbf n_i^\mathsf T[\mathbf R_{WI}(\mathbf x)(\mathbf R_{IL}\mathbf p_i^L+\mathbf t_{IL})+\mathbf p_{WI}(\mathbf x)-\mathbf a_i^W],\\
\delta\mathbf x^*&=\underset{\delta\mathbf x}{\arg\min}\left(
\|\delta\mathbf x\|_{\mathbf P^{-1}}^2+\sum_i\|r_i(\hat{\mathbf x}_k^-\boxplus\delta\mathbf x)\|_{\mathbf R_i^{-1}}^2\right).
\end{aligned}
$$


\(\mathbf a_i^W\)、\(\mathbf n_i\) 是匹配平面的点与单位法向；\(\boxplus\) 表示把局部误差注入状态，MAP 是最大后验估计。迭代更新会在线性化点变化后重新计算残差/Jacobian；不能把每次迭代当作独立新观测反复增加信息。

## 2. 原论文 iVox 的作用

稀疏增量体素把局部点按空间位置索引，减少大地图维护与近邻查找的负担；并行近邻查询用于提升匹配效率。它改变的是几何查询组织，仍需可靠时序、局部平面和惯性模型。

不要把“体素索引”与“概率占据地图”混淆：索引里有点不等于沿途空间已知空闲，iVox 本身不输出地面支撑或规划净高。

## 3. 本工程实际流程

1. 公共管线接收扫描和 IMU，完成时序与身份检查。
2. 用 Faster-LIO 的 IKFoM 状态与过程模型传播。
3. 对运动补偿后的扫描，在统一 KD-tree 地图查询邻域并建立点面残差。
4. 在扫描末尾执行迭代观测更新，按公共策略维护地图。
5. 输出统一状态、健康状态与当前帧配准扫描。

因此这个产品适合比较不同滤波内核的行为，却不能直接用来宣称复现论文 iVox 的速度增益。原生版本未接入上游专用 iVox 加速路径及在线外参估计。

## 4. 参数与代价

地图体素决定保留多少空间细节；近邻半径与平面阈值决定匹配证据质量；迭代次数影响收敛与时延，不能保证弥补差初值。地图上限达到后覆盖策略会限制继续扩图，应同时记录有效地图范围。

**例子：** 在长走廊中，墙面可能强约束横向而弱约束纵向。增加点数可以降低已有约束的噪声，却不一定增加缺失方向的信息。

## 5. 比较与验收

使用相同扫描、IMU、外参、初始状态和公共地图设置，比较位姿误差、匹配率、处理延迟分布与内存。若希望评测 iVox，应另外明确上游完整系统与本工程原生桥接的区别。

## 仓库实现与配置

- [src/navigation/slam/faster-lio](../../../src/navigation/slam/faster-lio)
- [src/navigation/nav_common/slam/backends/fasterlio](../../../src/navigation/nav_common/slam/backends/fasterlio)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: fasterlio`，参数见 [后端配置](../../../src/navigation/nav_common/slam/backends/fasterlio/config.yaml)。三种原生产品统一使用项目的体素去重地图、PCL KD-tree 和点面残差，初始化猜测由配置给定；安装先验只提供局部匹配，不是全局重定位。定位降级时不得用旧状态续期。

返回[算法目录](../learning/ALGORITHMS.md)。
