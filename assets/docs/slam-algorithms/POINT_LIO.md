# Point-LIO：逐点时序与惯性融合

## 先读来源：论文与实现关系

- [D. He et al., Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry (2023)](https://doi.org/10.1002/aisy.202200459)：原始算法论文；先读状态设计与时间组织，再读实验。
- [Point-LIO 作者预印本](https://github.com/hku-mars/Point-LIO/files/10989136/Point-LIO_preprint.pdf)：作者公开版本。
- [Point-LIO 本地 PDF](../research/papers/point-lio.pdf)：离线阅读。
- [Kalman Filters on Differentiable Manifolds](https://arxiv.org/abs/2102.03804)：理解 IKFoM 的流形滤波背景。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：支持 24 维输入状态和 30 维输出状态，使用 Point-LIO 上游 IKFoM 与 iVox。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 上游原名与当前适配对应

状态定义与量测路径见 [state_types.h](../../../src/navigation/slam/Point-LIO/include/state_types.h)、[输入状态滤波器](../../../src/navigation/slam/Point-LIO/native/filter.cpp)和[输出状态滤波器](../../../src/navigation/slam/Point-LIO/native/output_filter.cpp)。
下表是语义对应与实现路径，不宣称数值可以不经单位/离散化核对直接复制。

| 上游配置原名 | 当前配置/状态 | 对应关系与限制 |
| --- | --- | --- |
| `mapping.gyr_cov_input` | `noise.gyro_variance` | input-state 陀螺过程噪声方向；当前桥接直接填 Q 的旋转块 |
| `mapping.acc_cov_input` | `noise.acceleration_variance` | input-state 加速度过程噪声方向；填速度块 |
| `mapping.b_gyr_cov` / `mapping.b_acc_cov` | `noise.gyro_bias_variance` / `noise.acceleration_bias_variance` | 偏置过程噪声 |
| `mapping.lidar_meas_cov` | `solver.measurement_variance` | 点面残差方差；桥接在上游信息形式分支中传倒数精度 |
| `mapping.extrinsic_R` / `mapping.extrinsic_T` | `frames.lidar_in_base.orientation_xyzw` / `position_m` | 旋转矩阵与四元数表示不同，必须核对变换方向 |
| `mapping.plane_thr` / `mapping.match_s` | 项目 `matching.*` | iVox 近邻、平面阈值与基于量程的点面门限 |
| `mapping.acc_cov_output` / `mapping.gyr_cov_output` / `mapping.imu_meas_acc_cov` / `mapping.imu_meas_omg_cov` | 输出模型的默认常量 | 角速度和比力的随机游走与 IMU 量测噪声 |
| `mapping.satu_acc` / `mapping.satu_gyro` / `mapping.extrinsic_est_en` | `solver.acceleration_saturation_mps2` / `solver.gyro_saturation_rps` | 输出模型逐轴屏蔽饱和观测，雷达外参固定标定 |

当前 24 维误差状态由位置、旋转、雷达外参旋转/平移、速度、两种偏置和重力八个三维局部块组成；
确切成员拼写以 state_types.h 为准。当前输出端只公开所需位姿与速度，并不把全部内部块暴露为接口。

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
| `map.voxel_size_m` | `0.2` | 项目公共地图的去重体素边长 m；不是上游 iVox/hash 参数的直接别名。 |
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

Point-LIO 的学习重点是：雷达一帧并非同一时刻采样，估计可以沿点的采样时间推进。高带宽来自处理与更新的组织方式，不能仅把发布线程频率调高。

## 在完整导航链路中的位置

本算法处于“\(\mathcal Z_k\) → \(\hat{\mathbf x}_k\)”的定位环节。接入层再恢复底盘状态 \(\mathcal S_k\)，生成 \(\mathcal P_k^W\) 与扫描原点，供后续环境更新；滤波状态本身不是通行地图。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 未知量与观测是什么

用 R、p、v 表示 IMU 在世界系的旋转、位置和速度，b_g/b_a 表示偏置，g 表示重力；外参描述雷达到 IMU 的刚性变换。本文先用这些物理量解释共同运动学，不把简化符号表当作完整 24 维内存布局。

IMU 提供角速度与比力，雷达提供 pᵢᴸ 和采样时刻 tᵢ。原生桥接读取 Point-LIO 的状态定义与传播/Jacobian 方程，采用 input-state 路径；论文与上游还包含其他状态及 IMU 处理设计。


$$
\begin{aligned}
\mathbf p_{k,i}^W&=\mathbf R_{WI}(t_{k,i})(\mathbf R_{IL}\mathbf p_{k,i}^L+\mathbf t_{IL})+\mathbf p_{WI}(t_{k,i}),\\
r_{k,i}&=\mathbf n_i^\mathsf T(\mathbf p_{k,i}^W-\mathbf a_i^W).
\end{aligned}
$$


\(\mathbf a_i^W\)、\(\mathbf n_i\) 是局部地图平面上的点与单位法向，\(r_{k,i}\) 为米制点面残差。外参错误、时间错配、假平面都会进入残差，滤波器未必能区分它们与真正运动。

### 原生状态的具体组成

`state_input` 的局部自由度按 [p, R, R_IL, t_IL, v, b_g, b_a, g] 共八个三维块排列，因此为 24 维误差状态；旋转块实际用 SO(3) 保存，不能解释成 24 个彼此无约束的普通标量。状态中有外参块不等于原生产品已开放在线外参估计。


$$
\begin{aligned}
\dot{\mathbf p}&=\mathbf v,\qquad \dot{\mathbf R}=\mathbf R[\boldsymbol\omega_m-\mathbf b_g]_\times,\\
\dot{\mathbf v}&=\mathbf R(\mathbf a_m-\mathbf b_a)+\mathbf g,\\
\frac{\partial\dot{\mathbf v}}{\partial\delta\boldsymbol\theta}&=-\mathbf R[\mathbf a_m-\mathbf b_a]_\times,\qquad
\frac{\partial\dot{\mathbf v}}{\partial\mathbf b_a}=-\mathbf R.
\end{aligned}
$$


[a]× 是叉乘矩阵，满足 [a]×b=a×b。最后两项解释姿态与加速度偏置为何能影响速度预测，也说明重力与姿态初值错误会被积分成位置漂移。

## 2. 为什么更新必须尊重逐点时间

传统“所有点贴扫描末时刻”会把扫描期间运动误差写进地图。点级方法按时间传播状态并利用几何约束修正；本仓库把**相同逐点时间的点分组**，按不同时间组推进传播与观测，不保证每个输入点都触发一次对外状态发布。

在局部误差状态 δx 中，r≈r₀+Hδx。滤波把残差与先验协方差组合，修正姿态、位置等耦合量；姿态更新在流形上完成，不能直接把旋转矩阵元素当普通状态相加。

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

- [src/navigation/slam/Point-LIO/include/state_types.h](../../../src/navigation/slam/Point-LIO/include/state_types.h)
- [src/navigation/slam/Point-LIO/native](../../../src/navigation/slam/Point-LIO/native)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: pointlio`，实际参数见 [config/slam/pointlio.yaml](../../../config/slam/pointlio.yaml)。产品使用 iVox 做逐点时间组匹配，默认选 `input`，支持切换 `output`。先验地图提供从初始位姿开始的局部匹配。

返回[算法目录](../learning/ALGORITHMS.md)。
