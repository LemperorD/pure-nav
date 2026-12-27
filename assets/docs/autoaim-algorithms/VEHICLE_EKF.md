# 整车 EKF：双半径四装甲板模型

> **一句话看懂：** 敌方打小陀螺时四块装甲板轮流出现，只追单块板会在换面瞬间算出离谱的瞬移速度；整车 EKF 用 **11 维状态把车心、转速和前后/左右双半径及高差统一建模**，让换面变成同一个刚体旋转的自然延续。

## 先读来源：论文与实现关系

- [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)：EKF 的通用理论与推导背景，不是此 11 维车模的原始论文。
- [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)：当前板位姿观测的几何算法来源。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 vehicle_ekf 产品。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml` ](../../../src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `vehicle_ekf` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `100` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `small_armor_size_m` | `[0.135, 0.055]` | 小装甲板角点间真实宽、高 m。 |
| `large_armor_size_m` | `[0.23, 0.055]` | 大装甲板角点间真实宽、高 m。 |
| `large_class_ids` | `[1]` | 按模型类别编号选择大板尺寸；需与训练标签一致。 |
| `max_reprojection_error_px` | `3.0` | 角点欧氏重投影 RMS 上限 px；增大可能接受错误点序/平面解。 |
| `min_confidence` | `0.3` | 接收检测的最低分数 [0,1]；不等于测量方差。 |
| `max_prediction_s` | `0.3` | 相对最后有效量测的最大预测时长 s；空帧不得续期。 |
| `min_tracking_frames` | `3` | 进入跟踪状态所需有效帧数；不替代几何可观测性判定。 |
| `filter.initial_radius_m` | `0.25` | 整车半径初值 m；单板初始化时它与中心位置耦合。 |
| `filter.initial_radius_std_m` | `0.08` | 半径先验标准差 m；过小会把先验误当已知量。 |
| `filter.initial_height_std_m` | `0.08` | 两组板高差先验标准差 m；初始高差为零。 |
| `filter.acceleration_std` | `3.0` | 连续白噪声加速度谱幅 m/s^(3/2)，平方后进入 Δt³/3、Δt²/2、Δt 的 Q 块。 |
| `filter.angular_acceleration_std` | `10.0` | 连续角加速度噪声谱幅 rad/s^(3/2)，越大允许角速度更快变化。 |
| `filter.geometry_process_std` | `0.0005` | 半径/高差随机游走谱幅 m/√s；方差按 σ²Δt 增长。 |
| `filter.position_std_m` | `0.03` | 三维位置量测标准差 m；R 的位置对角项取其平方。 |
| `filter.yaw_std_rad` | `0.08` | 法向角量测标准差 rad；角创新 wrap 后再用其平方加权。 |
| `filter.gate_distance_m` | `0.7` | 位置关联硬门限 m；太小易丢失，太大易串目标。 |
| `filter.gate_yaw_rad` | `0.9` | 相位关联门限 rad；整车需小于 π/2 防止邻面混淆。 |
| `filter.gate_mahalanobis_sq` | `18.47` | 四维创新马氏距离平方门限，无量纲，包含协方差尺度。 |
| `filter.min_radius_m` | `0.08` | 可接受半径下界 m。 |
| `filter.max_radius_m` | `0.5` | 可接受半径上界 m。 |
| `filter.max_height_difference_m` | `0.25` | 两组板高差绝对值上限 m。 |
| `filter.radius_ready_std_m` | `0.025` | 半径几何就绪标准差门限 m；越小越保守。 |
| `filter.height_ready_std_m` | `0.025` | 高差几何就绪标准差门限 m。 |
| `filter.min_geometry_observations` | `5` | 每组真实量测最少次数；遮挡面的模型生成状态不计数。 |

### 概括性的调参顺序

先校准相机与大小板尺寸，再估 position_std_m/yaw_std_rad，接着调关联门限和运动噪声，最后用多面观测验证半径/高度就绪阈值。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 板位置/yaw 量测 z=[x,y,z,φ]ᵀ∈R⁴，类别/颜色与同帧关联信息；位于重力对齐参考系。 |
| 输出 | 11 维整车估计、11×11 协方差、两组半径/高差及几何就绪标志，四面模型状态与选中面的预测。 |

<div class="equation">x=[cx,vx,cy,vy,zA,vz,θ,ω,rA,rB,Δh]ᵀ；h_i=[cx−r_i cosφ_i,cy−r_i sinφ_i,zA+(i mod 2)Δh,φ_i]ᵀ，φ_i=θ+iπ/2。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`initial_radius_std_m` 约束先验而非量测；`geometry_process_std` 控制几何随机游走。`gate_mahalanobis_sq` 使用 S=HPHᵀ+R 归一化创新，必须和位置/角度硬门限一起理解。`min_geometry_observations` 是每组真实量测数，不是模型生成的四块板数。

整车模型把可见装甲板视为同一车体几何的局部观测。这样换面时可以继续估计车心和相位，而不是把装甲板位置跳变误当巨大平移速度。

## 1. 状态、先验与物理假设

<div class="equation">x=[cx,vx,cy,vy,zA,vz,θ,ω,rA,rB,Δh]ᵀ</div>

cx/cy 是水平车心，zA 是 A 组板高；θ 为面 0 指向车心的内向法向相位，ω 为旋转角速度；rA/rB 是对向两组半径，Δh 是 B−A 高差。目标假设直立，四面法向相隔 π/2，面号在一次 track_id 内固定而非裁判系统编号。

只看到一块板时，初始化车心 c=p+r n 需要半径先验。当前初始化保留车心与半径、相位之间的交叉协方差，避免把一个不确定假设伪装成已知几何。

## 2. 运动方程与过程噪声

cx、cy、zA 分别按当前速度传播，θ←θ+ωΔt；半径与高差用小随机游走。位置-速度块采用连续白噪声加速度离散 Q，几何随机游走方差按时间增长。

<div class="equation">F[p,v]=[[1,Δt],[0,1]]<br>Q[p,v]=σa²[[Δt³/3,Δt²/2],[Δt²/2,Δt]]<br>Q_geometry=σg²Δt</div>

这些是短时统计假设；车体突然变速、侧倾或尺寸先验错误会造成模型失配。把几何过程噪声设大不能替代正确物理模型。

## 3. 非线性观测与雅可比

面 i 的相位 φᵢ=θ+iπ/2，半径由奇偶组选择，高度奇面加 Δh：

<div class="equation">hᵢ(x)=[cx−rᵢcosφᵢ, cy−rᵢsinφᵢ, zA+(i mod 2)Δh, φᵢ]ᵀ<br>∂px/∂θ=rᵢsinφᵢ，∂py/∂θ=−rᵢcosφᵢ<br>∂px/∂rᵢ=−cosφᵢ，∂py/∂rᵢ=−sinφᵢ</div>

量测为 PnP 变换后的 [px,py,pz,yaw]，角度创新需要 wrap。H=∂h/∂x 把相位与半径误差传播到量测，EKF 在当前预测附近线性化后修正。

## 4. 关联、门控与更新

先检查颜色/类别及物理范围，再比较候选面的位置、角度与马氏创新 d²=rᵀS⁻¹r。相位门限必须避免任意邻面互换。通过关联后更新对应真实面观测计数与状态；未见面仅由模型生成，不作为新量测回灌。

一条预测序列固定被选面，逐点传播车心和相位再重建几何。板速度为 [vx+rωsinφ,vy−rωcosφ,vz]，因此当前板速度直线外推不等于整车非线性预测。

## 5. 可观测性与几何就绪

静止单板常只约束 c−rn，车心与半径难以独立确定。看到多组面或有足够旋转激励后信息才改善。当前分别检查每组真实量测次数、半径/高差标准差和就绪标志；总帧数多不能替代几何观测充分。

例如 θ=0、板位置 x=2.0 m、半径先验 0.25 m，则车心初值 2.25 m；真实半径若为 0.30 m，单次板观测无法自己确认车心误差。

## 6. 参数与验收

先校准尺寸、相机与 PnP，再调位置/角度噪声和关联门限，最后调运动扰动与几何就绪阈值。统计车心/板位置、相位、半径误差、面关联、协方差与未来预测；专测遮挡、换面、停止、反转与长时单面。

本模型是仓库自有建模，引用通用 EKF/PnP 理论，不把它归因于某篇未核实的战队方案。

## 公式与代码逐项对应

下表将 11 维整车状态、单板先验交叉初始化、四面非线性观测与全局关联更新逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 11 维状态与单板交叉先验：<br>\(c_x=p_x+r\cos\psi\)，\(c_y=p_y+r\sin\psi\)，\(P_0=J_0 \Sigma_0 J_0^T\) | `state_` 为 \([c_x,v_x,c_y,v_y,z_A,v_z,\theta,\omega,r_A,r_B,\Delta h]^T\) | `src/auto_aim/predictor/vehicle_ekf.cpp` | `VehicleEkf::initialize`, `state_`, `covariance_`, `transform` | 用 `initial_radius_m` 建面 0，经 `transform` 把 `position_std_m`、`yaw_std_rad` 与 `initial_radius_std_m` 交叉耦合到 \(c_x,c_y\)，防止单板把未知半径误锁死 |
| 运动预测与过程噪声：<br>\(x^-=Fx\)，\(P^-=FPF^T+Q\) | 平移用 `acceleration_std`，角运动用 `angular_acceleration_std`，几何用 `geometry_process_std` | `src/auto_aim/predictor/vehicle_ekf.cpp` | `VehicleEkf::predict`, `wrap` | 对索引 `{0,2,4,6}` 构造连续白噪声积分块，对 `{8,9,10}` 施加 \(\sigma_g^2 \Delta t\) 随机游走；`state_[6]` 归一化并清零 `observed_mask_` |
| 四面几何与观测雅可比：<br>\(h_i(x)=\begin{bmatrix}c_x-r_i\cos\phi_i\\c_y-r_i\sin\phi_i\\z_A+(i\bmod 2)\Delta h\\\phi_i\end{bmatrix}\)，\(\phi_i=\theta+\frac{i\pi}{2}\) | \(r_i\) 偶面取 `state_[8]`、奇面取 `state_[9]`；\(\Delta h\) 为 `state_[10]` | `src/auto_aim/predictor/vehicle_ekf.cpp` | `VehicleEkf::armor`, `VehicleEkf::jacobian` | 雅可比 `h` 填入 \(\partial p_x/\partial\theta=r_i\sin\phi_i\)、\(\partial p_y/\partial\theta=-r_i\cos\phi_i\)、\(\partial p_x/\partial r_i=-\cos\phi_i\)、\(\partial p_y/\partial r_i=-\sin\phi_i\) 及 `h(2,10)=face%2` |
| 三重门控与全局一对一关联：<br>\(d^2=r^T S^{-1} r \le \text{gate\_mahalanobis\_sq}\) | \(r=z-h_i(x^-)\)，\(r_3\) 经 `wrap` 到 \([-\pi,\pi)\) | `src/auto_aim/predictor/vehicle_ekf.cpp` | `VehicleEkf::update`, `search` | 过滤 `observed_mask_` 已占位面及错类/错色观测；先校验 `gate_distance_m` 与 `gate_yaw_rad`，再 `LDLT` 求马氏距离；DFS 搜索四面最大匹配数下的最小总代价 |
| Joseph 更新与物理边界拒绝：<br>\(P^+=(I-KH)P^-(I-KH)^T+KRK^T\) | `physical(next)` 校验半径与高差上下界 | `src/auto_aim/predictor/vehicle_ekf.cpp` | `VehicleEkf::correct`, `physical`, `measurementCovariance` | `LDLT` 求解卡尔曼增益 `k`；若新状态超出 `[min_radius_m, max_radius_m]` 或 `\lvert \Delta h\rvert > max_height_difference_m` 则整步回滚不提交 |
| 几何可观测性与就绪判定 | 两组真实量测次数与方差双门限 | `src/auto_aim/predictor/vehicle_ekf.cpp` | `VehicleEkf::geometryReady`, `observationCounts` | 分别检查 `observation_counts_[0/1] >= min_geometry_observations` 且 `covariance_(8,8)/(9,9) <= radius_ready_std_m^2`、`(10,10) <= height_ready_std_m^2` |
| 接入层量测提取、只读外推与输出 | 过滤非四板类别 0..5 并维护生命周期 | `src/auto_aim/autoaim_common/tracker/vehicle_product.cpp` | `VehicleEkfTracker::observations`, `update`, `predict`, `output` | `update` 建轨后立即 `erase(seed)` 避免同帧重复更新；`predict` 在副本 `forecast = filter_` 上推进并调用 `armor`/`armorVelocity`，不修改在线状态 |

## 仓库实现与配置

- [src/auto_aim/predictor/vehicle_ekf.cpp](../../../src/auto_aim/predictor/vehicle_ekf.cpp)
- [src/auto_aim/autoaim_common/tracker/vehicle_product.cpp](../../../src/auto_aim/autoaim_common/tracker/vehicle_product.cpp)
- [src/core/data/autoaim_ds.hpp](../../../src/core/data/autoaim_ds.hpp)

选择 `algorithms.predictor: vehicle_ekf`，参数见 [vehicle_ekf/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml)。要求四关键点检测合同。

返回[算法目录](../learning/ALGORITHMS.md)。
