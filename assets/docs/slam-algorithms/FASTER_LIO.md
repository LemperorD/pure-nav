# Faster-LIO：紧耦合滤波与 iVox 的边界

> **一句话看懂：** Faster-LIO 沿用 FAST-LIO2 的紧耦合迭代误差状态卡尔曼滤波（IEKF），用 IMU 消除一帧扫描内的运动畸变，再通过**稀疏增量体素哈希（iVox）**替代传统 k-d 树找近邻平面，在保持点面配准精度的同时大幅降低查找耗时。

## 先读来源：论文与实现关系

- [C. Bai et al., Faster-LIO: Lightweight Tightly Coupled Lidar-Inertial Odometry Using Parallel Sparse Incremental Voxels (2022)](https://doi.org/10.1109/LRA.2022.3152830)：原始论文；地图加速与滤波模型分开阅读。
- [Faster-LIO 本地 PDF](../research/papers/faster-lio.pdf)：离线阅读。
- [FAST-LIO2: Fast Direct LiDAR-Inertial Odometry](https://arxiv.org/abs/2107.06829)：上游算法背景，不是第四个原生 SLAM 产品。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入迭代误差状态滤波和线性 iVox。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 上游原名与当前适配对应

原生滤波配置映射见 [filter.cpp](../../../src/navigation/slam/faster-lio/native/filter.cpp)，空间索引装配见 [product.cpp](../../../src/navigation/slam/faster-lio/native/product.cpp)。

| 上游原名 | 当前键 | 是否同一实现 |
| --- | --- | --- |
| `mapping.gyr_cov` / `mapping.acc_cov` | `noise.gyro_variance` / `noise.acceleration_variance` | 过程噪声角色对应，按 predict 离散化核对单位，不直接承诺数值一致 |
| `mapping.b_gyr_cov` / `mapping.b_acc_cov` | 两个 `noise.*_bias_variance` | 偏置噪声角色对应 |
| `max_iteration` | `solver.iterations` | 传入上游迭代滤波初始化的上限 |
| `mapping.extrinsic_R` / `mapping.extrinsic_T` | `frames.lidar_in_base.*` | 表示转换及方向需核对 |
| `esti_plane_threshold` | `matching.plane_tolerance_m` | 邻点到拟合平面的最大距离，另有公共特征值比校验 |
| `ivox_grid_resolution` / `ivox_nearby_type` | `map.index_resolution_m` | 线性 iVox 使用 26 邻域 |
| `filter_size_surf` / `filter_size_map` / `cube_side_length` | 非直接映射 | 当前公共地图以 `map.voxel_size_m/max_points` 管理，不能直接迁移数值 |

上游重力在 S² 上的局部自由度是 2；虽然重力存储为三维向量，当前滤波误差维度为 23，
不能把“每个对象三个分量”机械相加当作误差协方差维度。

当前配置：[ `config/slam/fasterlio.yaml` ](../../../config/slam/fasterlio.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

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
3. 对运动补偿后的扫描，用线性 iVox 查询邻域并建立点面残差。
4. 在扫描末尾执行迭代观测更新，按公共策略维护地图。
5. 输出统一状态、健康状态与当前帧配准扫描。

当前产品将去重后的新增地图点增量写入 iVox。定位使用已标定的固定外参，耗时和精度需在同一数据与平台上测量。

## 4. 参数与代价

地图体素决定保留多少空间细节；近邻半径与平面阈值决定匹配证据质量；迭代次数影响收敛与时延，不能保证弥补差初值。地图上限达到后覆盖策略会限制继续扩图，应同时记录有效地图范围。

**例子：** 在长走廊中，墙面可能强约束横向而弱约束纵向。增加点数可以降低已有约束的噪声，却不一定增加缺失方向的信息。

## 5. 比较与验收

使用相同扫描、IMU、外参、初始状态和公共地图设置，比较位姿误差、匹配率、处理延迟分布与内存。若希望评测 iVox，应另外明确上游完整系统与本工程原生桥接的区别。

## 公式与代码逐项对应

下表给出 Faster-LIO 紧耦合迭代滤波、线性 iVox 近邻索引及公共管线去畸变的公式与 C++ 源码对应关系。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 流形状态与初值：\(x=(p,R,R_{IL},t_{IL},v,b_g,b_a,g)\)，切空间误差 \(\delta x\in\mathbb R^{23}\)（\(g\in S^2\) 仅 2 维自由度） | \(p,v\) 在世界系；\(R\) 为 I 到 G 姿态；\(b_g,b_a\) 在 I 系 | [faster_lio_state.hpp](../../../src/navigation/slam/faster-lio/include/faster_lio_state.hpp)、[filter.cpp](../../../src/navigation/slam/faster-lio/native/filter.cpp) | `faster_lio::state_ikfom`、`faster_lio::S2`、`FasterFilter::reset` | 重力存储 3 维但流形切空间为 2 维，协方差与 `eps` 数组均为 23 维；`reset` 显式配置 `s.grav.length` 与 `s.grav.vec` 并以 `c.initial_covariance` 缩放单位阵 `P`。 |
| 连续运动学与名义积分：\(\dot p=v\)，\(\dot R=R[\omega_m-b_g]_\times\)，\(\dot v=R(a_m-b_a)+g\)，\(x_{k+1}=x_k\boxplus(\Delta t\cdot f(x_k,u_k))\) | \(\omega_m,a_m\) 为基座系原始 IMU 采样；\(\Delta t\) 为步长 | [faster_lio_state.hpp](../../../src/navigation/slam/faster-lio/include/faster_lio_state.hpp)、[esekfom.hpp](../../../src/navigation/slam/common/ikfom/include/ikfom/esekfom/esekfom.hpp)、[filter.cpp](../../../src/navigation/slam/faster-lio/native/filter.cpp) | `faster_lio::get_f`、`ikfom::IteratedEkf::predict`、`FasterFilter::predict` | 公共层 `LioSlam::Impl::advance` 按样本时间逐条推进并在帧末插值补齐至 `end_ns`；外参旋转、平移与偏置名义导数均为零。 |
| 线性化与流形协方差传播：\(P^-=F_{x1}P F_{x1}^\top+(\Delta t\,f_{w,\mathrm{final}})Q(\Delta t\,f_{w,\mathrm{final}})^\top\) | \(f_{x,\mathrm{final}},f_{w,\mathrm{final}}\) 含 \(SO(3)\) 左雅可比与 \(S^2\) 切空间投影 | [faster_lio_state.hpp](../../../src/navigation/slam/faster-lio/include/faster_lio_state.hpp)、[esekfom.hpp](../../../src/navigation/slam/common/ikfom/include/ikfom/esekfom/esekfom.hpp)、[filter.cpp](../../../src/navigation/slam/faster-lio/native/filter.cpp) | `faster_lio::df_dx`、`faster_lio::df_dw`、`ikfom::IteratedEkf::predict`、`FasterFilter::noise_` | `noise_` 为 12×12 对角阵，依次填入陀螺、加速度及其偏置方差；`predict` 中对 `SO3` 块左乘 `ikfom::manifold::A_matrix(-rotation_delta_*dt)`，对 `S2` 块左乘 `sphere_basis_`/`sphere_map_` 切空间映射。 |
| 去畸变与整帧更新策略：\(s_i^e=R_e^\top(R_i s_i+p_i-p_e)\) | \((R_i,p_i)\) 为按点偏移线性/SLERP 插值的 IMU 历史位姿 | [lio_product.cpp](../../../src/navigation/nav_common/slam/lio_product.cpp)、[product.cpp](../../../src/navigation/slam/faster-lio/native/product.cpp) | `LioSlam::Impl::process`、`interpolate`、`FasterLio`、`UpdatePolicy::kScan` | 先在帧内用 IMU 传播历史将所有点转换到扫描末机体系，再于扫描末触发一次 `filter->update`；要求全帧有效点面匹配数至少 `min_matches`。 |
| 线性 iVox 哈希索引：\(k=\operatorname{round}(p/\mathrm{res})\)，遍历 26 邻域收集 `< r` 候选并 `nth_element` 取前 5 点 | `res` 为 `map.index_resolution_m`；\(r\) 为 `matching.max_distance_m` | [ivox3d.h](../../../src/navigation/slam/faster-lio/include/ivox3d/ivox3d.h)、[ivox3d_node.hpp](../../../src/navigation/slam/faster-lio/include/ivox3d/ivox3d_node.hpp)、[ivox_index.hpp](../../../src/navigation/nav_common/slam/ivox_index.hpp)、[product.cpp](../../../src/navigation/slam/faster-lio/native/product.cpp) | `faster_lio::IVox`、`Pos2Grid`、`GetClosestPoint`、`IVoxNode::KNNPointByCondition`、`detail::IVoxIndex` | 固定使用线性 `IVoxNode` 与 `NearbyType::NEARBY26`；容量为 `max_map_points + 1`，满载按 LRU 链表 `grids_cache_` 淘汰；`minimumNeighbors() = 3`、`refinesPoints() = false`。 |
| 点面残差与位姿雅可比：\(r_i=-n_i^\top(R s_i+p-q_i)\)，\(H_i=\begin{bmatrix}n_i^\top & -n_i^\top R[s_i]_\times & 0_{1\times 6}\end{bmatrix}\) | \(n_i,q_i\) 为 5 近邻拟合平面法向与点；\(s_i=R_{IL}p_i^L+t_{IL}\) | [lio_product.cpp](../../../src/navigation/nav_common/slam/lio_product.cpp)、[filter.cpp](../../../src/navigation/slam/faster-lio/native/filter.cpp) | `LioSlam::Impl::observe`、`FasterFilter::reset`（`init_dyn_share` 回调） | 校验 \(\lambda_1\ge 10^{-8}\)、\(\lambda_0\le\mathrm{ratio}\cdot\lambda_1\)、近邻残差 \(\le\mathrm{plane\_tolerance\_m}\) 及 \(\lVert s_i\rVert>81 r_i^2\)；回调只填充 `d.h_x.leftCols(6)`，6–11 列外参雅可比保持 0。 |
| IEKF 迭代求解与重投影：\(\delta x^\star=K_h+(K_x-I)\delta x_{\mathrm{new}}\)，\(K_h=P_{\mathrm{inv},:,0:12}h_x^\top r\)（\(m\ge 23\)）或 Kalman 增益（\(m<23\)） | \(m\) 为有效观测行数；\(R_r=\mathrm{measurement\_variance}\cdot I\) | [esekfom.hpp](../../../src/navigation/slam/common/ikfom/include/ikfom/esekfom/esekfom.hpp)、[filter.cpp](../../../src/navigation/slam/faster-lio/native/filter.cpp) | `ikfom::IteratedEkf::update_iterated_dyn_share_modified`、`FasterFilter::update` | 每次迭代经 `ikfom::manifold::A_matrix(rotation_delta_).transpose()` 与 `sphere_basis_ * sphere_map_` 将先验协方差投影到当前线性化点；\(\lvert \text{state_correction}_i\rvert\le\mathrm{convergence\_epsilon}\) 连续满足两次或达 `iterations` 停止，结束时重投影 `covariance_` 并执行 `covariance_ = linearized_covariance_ - state_gain_.block<n,12>(0,0) * covariance_.block<12,n>(0,0)`。 |

## 仓库实现与配置

Faster-LIO 不再携带自己的 IKFoM 副本：`faster_lio_state.hpp` 只定义状态、噪声与过程模型，滤波内核包含 Fast-LIO2 的共享 `ikfom` 头文件。共享库的命名空间为 `ikfom` 和 `ikfom::manifold`，滤波器类为 `ikfom::IteratedEkf`；观测回调改用普通函数指针，并通过 `thread_local` 绑定当前滤波器实例。迁移同时采用共享实现中修正后的四元数半角写法，faster-lio 的数值结果可能与旧副本略有差异。

- [src/navigation/slam/faster-lio](../../../src/navigation/slam/faster-lio)
- [src/navigation/slam/faster-lio/native](../../../src/navigation/slam/faster-lio/native)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: fasterlio`，参数见 [后端配置](../../../config/slam/fasterlio.yaml)。先验定位从配置给出的初始位姿开始，在 iVox 中做局部点面匹配。定位降级时状态不续期。

返回[算法目录](../learning/ALGORITHMS.md)。
