# Super-LIO：误差状态滤波与紧凑地图

> **一句话看懂：** Super-LIO 同样用误差状态卡尔曼滤波（ESKF）融合雷达与 IMU，但把地图存进更紧凑的**八子体素结构（OctVox）**并用预先算好的查表近邻替代通用树搜索，主打低内存占用与稳定的高帧率配准。

## 先读来源：论文与实现关系

- [L. Wang et al., Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy](https://arxiv.org/abs/2509.05723)：作者预印本；期刊信息见页面。
- [Super-LIO 期刊版](https://doi.org/10.1109/LRA.2026.3653372)：正式出版标识。
- [Super-LIO 本地 PDF](../research/papers/super-lio.pdf)：离线阅读。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 ESKF、OctVox 和查表近邻搜索。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 上游原名与当前适配对应

本产品直接使用 [ESKF::Options](../../../src/navigation/slam/Super-LIO/src/super_lio/include/lio/ESKF.h)，
映射可在 [filter.cpp](../../../src/navigation/slam/Super-LIO/native/filter.cpp) 核对。

| 上游 C++ 原字段 | 当前 YAML | 实际作用 |
| --- | --- | --- |
| `num_iterations_` | `solver.iterations` | 迭代上限 |
| `quit_eps_` | `solver.convergence_epsilon` | 状态增量停止阈值 |
| `gyro_var_` | `noise.gyro_variance` | 陀螺过程噪声 |
| `acce_var_` | `noise.acceleration_variance` | 加速度过程噪声，保留上游 acce 拼写 |
| `bias_gyro_var_` | `noise.gyro_bias_variance` | 陀螺偏置噪声 |
| `bias_acce_var_` | `noise.acceleration_bias_variance` | 加速度偏置噪声 |

原生配置的 `map.index_resolution_m` 和 `map.max_points` 用于关联索引分辨率和地图容量。OctVox 为每个格子维护八个子体素代表点，并对重复观测作有界更新。
上游 COV 是 18×18，源码另定义 17 维流形自由度类型；应分别解释存储、误差与重力约束，不将二者混为一谈。

当前配置：[ `config/slam/superlio.yaml` ](../../../config/slam/superlio.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `superlio` | 工厂选择标识；必须与加载器支持的算法一致。 |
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
| `solver.convergence_epsilon` | `1e-06` | 状态增量收敛阈值；各状态量混合单位，需按后端定义使用。 |
| `solver.measurement_variance` | `0.01` | 米制点面残差量测方差 m²；小值更信任平面约束。 |
| `solver.initial_covariance` | `0.0001` | 初始化协方差对角缩放；状态含 m/rad/速度等混合单位，不能当单一物理方差。 |
| `noise.gyro_variance` | `1e-05` | 传入滤波过程噪声矩阵的陀螺噪声系数；具体离散化由后端 predict 实现，不再平方。 |
| `noise.acceleration_variance` | `0.01` | 传入过程噪声矩阵的加速度噪声系数，不再平方；不要与标准差配置混用。 |
| `noise.gyro_bias_variance` | `1e-06` | 陀螺偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |
| `noise.acceleration_bias_variance` | `0.0001` | 加速度偏置随机游走噪声矩阵系数，增大允许更快偏置变化。 |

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

Super-LIO 论文强调紧凑地图与高效匹配。本页先讲它与状态估计的关系，再说明为什么本工程的产品名称不意味着完整复现论文地图。

## 在完整导航链路中的位置

本算法处于“\(\mathcal Z_k\) → \(\hat{\mathbf x}_k\)”的定位环节。接入层再恢复底盘状态 \(\mathcal S_k\)，生成 \(\mathcal P_k^W\) 与扫描原点，供后续环境更新；滤波状态本身不是通行地图。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 状态误差怎样表示

惯性状态可用 {R,p,v,b_g,b_a,g} 理解。名义姿态 R 属于 SO(3)，局部误差 δθ 是三维小转角；误差注入示意为 R⁺=R⁻Exp([δθ]×)，具体左右乘约定以对应内核为准。


$$
\begin{aligned}
\delta\mathbf x_{k+1}&\approx\mathbf F_k\delta\mathbf x_k+\mathbf G_k\mathbf w_k,\\
\mathbf P_{k+1}&=\mathbf F_k\mathbf P_k\mathbf F_k^\mathsf T+\mathbf G_k\mathbf Q_k\mathbf G_k^\mathsf T,\\
r_i&\approx r_{i,0}+\mathbf H_i\delta\mathbf x.
\end{aligned}
$$


ESKF 在局部误差空间维护协方差，让三维旋转约束与物理状态更新相容。点面观测提供对惯性漂移的修正，但仍受地图错误与可观测性限制。

## 2. 论文地图的主要思想

论文的 OctVox 用紧凑体素结构约束点密度，并结合融合与增量去噪；HKNN 利用空间局部性组织对应搜索。它们试图让匹配成本可控，同时保留估计所需的几何结构。

这两部分不是三维概率占据或地形语义，不能据此判定坑洞、净空或可通行性。论文的实验结果属于其系统、参数与设备。

## 3. 本工程接入的内容

本工程复用 `ESKF.cpp`、basic Manifold 与 `OctVoxMap`。公共管线负责输入同步与去畸变，OctVox 处理增量融合与查表近邻。扫描末更新使用点面距离残差。

计算步骤为：传播名义状态与协方差 → OctVox 查近邻 → 拟合平面与构造残差 → ESKF 迭代更新 → 输出位姿与配准扫描。

## 4. 参数含义与典型失败

量测方差越小，算法越信任点面约束；若平面错误或存在动态物体，会更容易将错误约束写入状态。初始协方差太小可能妨碍纠正差初值。迭代次数、收敛阈值、平面容差和最少匹配数需要一起观察。

例如用地面单平面匹配，可能约束高度和倾斜，却不足以约束所有平面运动。低残差不自动等于完整六自由度准确。

## 5. 怎样验证与阅读论文

先记录姿态误差、位置漂移和残差，再统计 CPU、内存与长尾时延。对比原生三后端时统一公共地图参数；若比较 OctVox 与其他地图，需要独立确认实际被调用的索引实现。

论文阅读顺序建议是地图结构 → 对应搜索 → 状态估计接口 → 实验设置，最后核对本工程接入边界。

## 公式与代码逐项对应

下表将 Super-LIO 的 18 维 ESKF 传播、信息矩阵迭代更新与 OctVox/HKNN 紧凑地图索引对应到仓库中的真实 C++ 实现。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 18 维误差状态与初始化：\(\delta x=(\delta\theta,\delta p,\delta v,\delta b_g,\delta b_a,\delta g)\in\mathbb R^{18}\) | \(R\in SO(3)\) 在前，位置/速度/偏置/重力依次排列 | [ESKF.h](../../../src/navigation/slam/Super-LIO/src/super_lio/include/lio/ESKF.h)、[ESKF.cpp](../../../src/navigation/slam/Super-LIO/src/super_lio/src/lio/ESKF.cpp)、[filter.cpp](../../../src/navigation/slam/Super-LIO/native/filter.cpp) | `LI2Sup::ESKF`、`ESKF::STATE`、`ESKF::SetInitialConditions`、`SetX`、`SuperFilter::reset` | 头文件另有 17 维类型别名 `STATE_DOF`，实际协方差与转移阵均为 18×18；`SuperFilter::reset` 以 `initial_covariance * M18::Identity()` 覆盖默认 `P_`；底层 `BASIC::scalar` 为单精度 `float`。 |
| 中值积分名义传播：\(p\leftarrow p+v\Delta t+\tfrac12(Ra+g)\Delta t^2\)，\(v\leftarrow v+(Ra+g)\Delta t\)，\(R\leftarrow R\operatorname{Exp}(\omega\Delta t)\) | \(\omega=\tfrac12(\omega_k+\omega_{k-1})-b_g\)，\(a=\tfrac12(a_k+a_{k-1})s_{\mathrm{imu}}-b_a\) | [ESKF.cpp](../../../src/navigation/slam/Super-LIO/src/super_lio/src/lio/ESKF.cpp)、[filter.cpp](../../../src/navigation/slam/Super-LIO/native/filter.cpp) | `ESKF::Predict`、`SuperFilter::predict` | `Predict` 仅在 `imu.secs > last_obs_time_` 时执行，跨 `current_obs_time_` 时截断 `dt`；先用步前姿态更新协方差再推进名义位姿；含二阶加速度积分项 \(\tfrac12(Ra+g)\Delta t^2\)。 |
| 18 维误差转移与噪声传播：\(P\leftarrow F_x P F_x^\top+F_w Q F_w^\top\)，\(F_{x,\theta\theta}=\operatorname{Exp}(-\omega\Delta t)\)，\(F_{x,\theta b_g}=-J_r(\omega\Delta t)\Delta t\)，\(F_{x,v\theta}=-R[a]_\times\Delta t\) | \(J_r\) 为 \(SO(3)\) 右雅可比；\(Q\) 为 12×12 过程噪声对角阵 | [ESKF.cpp](../../../src/navigation/slam/Super-LIO/src/super_lio/src/lio/ESKF.cpp) | `ESKF::Predict`、`ESKF::BuildNoise`、`RightJacobianSO3`、`ESKF::Q_` | `BuildNoise` 直接把 `gyro_var_`、`acce_var_`、`bias_gyro_var_`、`bias_acce_var_` 写入 `Q_` 对角线（不再平方）；`RightJacobianSO3` 在 \(\theta<10^{-6}\) 用四阶泰勒展开；`F_w` 中各噪声块均乘 \(\Delta t\)。 |
| 点面信息构建与轴序适配：\(H^\top V^{-1}H=\frac{1}{\sigma^2}H_{\mathrm{eskf}}^\top H_{\mathrm{eskf}}\)，\(H^\top V^{-1}r=\frac{1}{\sigma^2}H_{\mathrm{eskf}}^\top r\) | \(H_{\mathrm{eskf}}\) 列序为 \([\delta\theta,\delta p]\)；\(\sigma^2\) 为 `solver.measurement_variance` | [filter.cpp](../../../src/navigation/slam/Super-LIO/native/filter.cpp)、[lio_product.cpp](../../../src/navigation/nav_common/slam/lio_product.cpp) | `SuperFilter::update`、`LioSlam::Impl::observe` | 公共层 `observe` 输出 `[位置(0:3), 旋转(3:6)]` 雅可比，`SuperFilter::update` 交换前 3 列与后 3 列以匹配 `ESKF` 的旋转在前顺序，再汇总为 6×6 信息矩阵与 6 维信息向量并转为 `float`。 |
| 信息形式迭代 ESKF 更新：\(P_k=G_{\mathrm{prior}}P_{\mathrm{pred}}G_{\mathrm{prior}}^\top\)，\(Q_k=(P_k^{-1}+H^\top R^{-1}H)^{-1}\)，\(\delta x=Q_k b+(Q_k H^\top R^{-1}H-I)G_{\mathrm{prior}}\delta x_{\mathrm{prior}}\) | \(J_{\mathrm{prior}}=I-\tfrac12[\delta\theta_{\mathrm{prior}}]_\times\)；\(b=H^\top V^{-1}r\) | [ESKF.cpp](../../../src/navigation/slam/Super-LIO/src/super_lio/src/lio/ESKF.cpp) | `ESKF::UpdateObserve`、`ESKF::Update` | `Update` 注入误差后强制执行 `g_ = gravity_norm_ * g_.normalized()` 维持重力模长；满足 \(\lVert\delta x\rVert_\infty<\mathrm{quit\_eps\_}\) 且 `iter > 0` 提前收敛；循环结束后用 `G_reset` 重投影并对称化 `P_ = 0.5*(P_ + P_^T)`。 |
| OctVox 八子体素存储与增量融合：粗键 \(k=\lfloor p/\text{sub\_res}\rfloor\gg 1\)，子索引 \(\mathrm{idx}=(d_z\ll 2)\mid(d_y\ll 1)\mid d_x\)，均值融合 \(\bar q\leftarrow\frac{n\bar q+p}{n+1}\) | \(\text{sub\_res}=\text{resolution}/2\)；`local_idx` 取值 0–7 | [OctVoxMap.hpp](../../../src/navigation/slam/Super-LIO/src/super_lio/include/OctVoxMap/OctVoxMap.hpp)、[product.cpp](../../../src/navigation/slam/Super-LIO/native/product.cpp) | `LI2Sup::OctVox`、`AddPoint`、`OctVoxMap::insert`、`OctVoxIndex::refinesPoints` | 每子体素最多融合 20 次且仅接纳距均值平方距离 \(\le 0.1^2\text{ m}^2\) 的点；粗体素存入 `tsl::robin_map` 并按 LRU 链表限制总容量 `max_map_points + 1`；`refinesPoints() = true` 同步更新索引代表点。 |
| HKNN 查表近邻检索：镜像符号 \(\mathrm{mirror\_axis}\)、查表偏置 `HKNN_neighbor_voxel` 与分组早停 \(\mathrm{max\_dist2} < \mathrm{orders\_min\_dis2}[g]\) | `top_K` 为定长 `KNNHeap<5>`；\(g\) 为层级组号 | [OctVoxMap.hpp](../../../src/navigation/slam/Super-LIO/src/super_lio/include/OctVoxMap/OctVoxMap.hpp)、[HKNN_list60_gem.h](../../../src/navigation/slam/Super-LIO/src/super_lio/include/OctVoxMap/HKNN_list60_gem.h)、[product.cpp](../../../src/navigation/slam/Super-LIO/native/product.cpp) | `OctVoxMap::getTopK`、`KNNHeap::try_insert`、`OctVoxIndex::nearest`、`UpdatePolicy::kScan` | 仅取距离满足 `dist2 <= radius * radius` 的点，返回最多 5 点且 `minimumNeighbors() = 4`；`orders_min_dis2` 阈值为预计算常数，全帧去畸变后按 `kScan` 策略在帧末统一更新。 |

## 仓库实现与配置

- [src/navigation/slam/Super-LIO](../../../src/navigation/slam/Super-LIO)
- [src/navigation/slam/Super-LIO/native](../../../src/navigation/slam/Super-LIO/native)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: superlio`，参数见 [后端配置](../../../config/slam/superlio.yaml)。使用 OctVox 做局部点面匹配，先验定位从配置给出的初始位姿开始。定位降级时状态不续期。

返回[算法目录](../learning/ALGORITHMS.md)。
