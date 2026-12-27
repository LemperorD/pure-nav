# 前哨站 EKF：固定中心三板旋转

> **一句话看懂：** 前哨站中心固定不动、三块装甲板按 120° 均匀分布且半径已知——利用这个极强的物理先验，前哨站 EKF 只需 5 维状态就能极其稳健地估计旋转相位和转速，抗单帧抖动和短时遮挡能力很强。

## 先读来源：论文与实现关系

- [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)：通用 EKF 方法背景；三板几何是本仓库模型。
- [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)：板位姿观测来源。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 outpost 产品。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml` ](../../../src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `outpost` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `100` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `max_prediction_s` | `0.25` | 相对最后有效量测的最大预测时长 s；空帧不得续期。 |
| `min_confidence` | `0.5` | 接收检测的最低分数 [0,1]；不等于测量方差。 |
| `max_reprojection_error_px` | `5` | 角点欧氏重投影 RMS 上限 px；增大可能接受错误点序/平面解。 |
| `prediction_horizon_s` | `0.1` | 特殊目标产品输出预测点的超前时间 s；与最大允许预测年龄不同。 |
| `min_tracking_frames` | `5` | 进入跟踪状态所需有效帧数；不替代几何可观测性判定。 |
| `armor_size_m` | `[0.135, 0.055]` | 目标角点之间的真实宽、高 m；按实物测量。 |
| `outpost.radius_m` | `0.2765` | 固定几何半径 m；不是此滤波器在线估计参数。 |
| `outpost.position_std_m` | `0.04` | 三维位置量测标准差 m；R 的位置对角项取其平方。 |
| `outpost.yaw_std_rad` | `0.15` | 法向角量测标准差 rad；角创新 wrap 后再用其平方加权。 |
| `outpost.center_process_std` | `0.002` | 中心随机游走谱幅 m/√s，用 σ²Δt 表达微小移动。 |
| `outpost.angular_acceleration_std` | `3` | 连续角加速度噪声谱幅 rad/s^(3/2)，越大允许角速度更快变化。 |
| `outpost.gate_distance_m` | `0.5` | 位置关联硬门限 m；太小易丢失，太大易串目标。 |
| `outpost.gate_yaw_rad` | `0.8` | 相位关联门限 rad；整车需小于 π/2 防止邻面混淆。 |
| `outpost.max_speed_rps` | `20` | 允许相位角速度绝对值上限 rad/s，用于拒绝跳变。 |

### 概括性的调参顺序

先实测 radius_m 和量测噪声，再检查三板关联，随后调整角加速度扰动；中心过程噪声只允许小幅漂移。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 同一重力对齐参考系中的前哨板位置、内向法向角与颜色/置信度。 |
| 输出 | x=[cx,cy,z,θ,ω]ᵀ∈R⁵、5×5 协方差、三块板的模型状态及选中面预测。 |

<div class="equation">φ_i=θ+2πi/3，h_i=[cx−radius_m cosφ_i,cy−radius_m sinφ_i,z,φ_i]ᵀ；θ(t+Δt)=θ+ωΔt。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`radius_m` 为固定先验，协方差不包括其标定误差。`center_process_std²·Δt` 放入中心随机游走；`angular_acceleration_std` 作用在相位/角速度块。`max_speed_rps` 拒绝不合理旋转，不是运行频率。

前哨站模型利用固定中心、已知半径与三块板的结构先验。它减少未知量，但固定半径与固定中心假设错误时也会产生系统误差。

## 1. 状态与观测模型

<div class="equation">x=[cx,cy,z,θ,ω]ᵀ<br>φᵢ=θ+i·2π/3，i=0,1,2<br>hᵢ(x)=[cx−r cosφᵢ,cy−r sinφᵢ,z,φᵢ]ᵀ</div>

r 为配置半径，不是滤波估计状态。旋转法向约定沿用板的内向方向。中心用小过程扰动，θ 按 ωΔt 传播，角速度扰动允许变速。

## 2. 为什么不用整车双半径

三板前哨不需要四面、两组半径与高差状态。正确先验可让有限观测更稳定，但若把四板车观测送入此模型，会强行用错误几何解释数据。工作模式应显式选择。

当前 5×5 状态协方差不含固定半径标定误差，因此输出方差不能被解释成涵盖全部几何误差。半径若误差 δr，即使相位正确也会造成板位置的径向偏差。

## 3. 计算步骤

板四点 PnP → 同时刻观察者变换 → 类别/颜色与候选面关联 → 距离和角度门控 → EKF 预测更新 → 生成三面模型状态 → 在固定被选面上按请求网格预测。

三板相邻相位间隔为 120°，不能沿用四板的 90°换面规则。没有量测时仅在预测期限内外推；反向旋转或停止依赖实际量测更新 ω，不能假定永远以某赛季固定速度旋转。

## 4. 参数与例子

若 ω=2 rad/s，预测 0.1 s 相位前进 0.2 rad；r=0.2765 m 时板沿圆弧位移约 0.0553 m。直接线性位置外推会逐渐偏离圆，长预测应重建相位几何。

`radius_m` 需按实际目标核对；`angular_acceleration_std` 太小会跟不上变速，太大则未来相位抖动；`gate_yaw_rad` 与空间门限共同避免换错面。

## 5. 验收

测试正转、反转、停止、速度阶跃、单面遮挡与长间隔；分别统计中心稳定性、相位误差、面切换与预测板误差。模型生成三块板不表示每块都已被检测。

## 公式与代码逐项对应

下表将前哨站 EKF 的内部 7 维扩展状态、三板观测雅可比、门控更新及对外 5 维中心映射逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 7 维内部状态与建轨先验：<br>\(c_x=p_x+r\cos\psi\)，\(c_y=p_y+r\sin\psi\)，\(P_0=J_0 R J_0^T\) | 代码内部 `state_` 为 7 维 \([c_x,c_y,z_0,\theta,\omega,\Delta z_1,\Delta z_2]^T\)；\(r\) 为 `radius_m` | `src/auto_aim/predictor/outpost.cpp` | `OutpostFilter::initialize`, `state_`, `covariance_` | 仅接受非白色（`color_id != 2`）6 号前哨板建轨；`7×4` `jacobian` 保留中心与 \(\psi\) 相关性，`covariance_(4,4)=100`，面 1/2 高差方差初值为 `height_offset_std_m^2` |
| 中心微漂移与角运动预测：<br>\(\theta^-=\theta+\omega\Delta t\)，\(P^-=FPF^T+Q\) | 中心随机游走 `center_process_std`；角加速度 `angular_acceleration_std` | `src/auto_aim/predictor/outpost.cpp` | `OutpostFilter::predict`, `wrap` | `f(3,4) = dt`，`state_[3]` 经 `wrap`；前三轴对角加 \(\sigma_c^2\Delta t\)，\((3,4)\) 块加连续白噪声角加速度积分项，并清零 `mask_` |
| 三板等间隔几何与切向速度：<br>\(\phi_i=\theta+\omega\Delta t+\frac{2\pi i}{3}\) | \(i \in \{0,1,2\}\)；高差项为 `face == 0 ? 0 : state_[4 + face]` | `src/auto_aim/predictor/outpost.cpp` | `OutpostFilter::armor`, `OutpostFilter::velocity`, `observationJacobian` | `observationJacobian` 填入 \(\partial p_x/\partial\theta=r\sin\phi_i\)、\(\partial p_y/\partial\theta=-r\cos\phi_i\) 及 `h(2, 4+face) = 1`（\(i\ne 0\)）；`velocity` 输出平面切向速度 |
| 门控、贪心匹配与 Joseph 更新：<br>\(r^T S^{-1} r \le 25\)，\(\lvert \omega^+\rvert \le \text{max\_speed\_rps}\) | 归一化位置/角度代价排序后逐个关联 | `src/auto_aim/predictor/outpost.cpp` | `OutpostFilter::update` | 先按 `gate_distance_m` 与 `gate_yaw_rad` 生成候选并按归一化平方和升序排序；再经 `LDLT` 马氏距离 `<= 25` 与角速度上限检验，用 Joseph 形式更新并置位 `mask_` |
| 对外 5 维 `OutpostState` 映射：<br>\(z_{\text{center}}=z_0+\frac{\Delta z_1+\Delta z_2}{3}\) | `center` 为 `5×7` 线性投影矩阵 | `src/auto_aim/autoaim_common/tracker/special_product.cpp` | `SpecialTracker::updateOutpost`, `output`, `predict` | `updateOutpost` 仅筛选 `class_id == 6` 且水平法向 `>= 0.2` 的装甲板；`output` 用 `center` 投影均值高度与协方差，并在 `predict` 中按 `selectedFace()` 沿圆弧外推 |

## 仓库实现与配置

- [src/auto_aim/predictor/outpost.cpp](../../../src/auto_aim/predictor/outpost.cpp)
- [src/auto_aim/autoaim_common/tracker/special_product.cpp](../../../src/auto_aim/autoaim_common/tracker/special_product.cpp)

单路可选择 `outpost`；默认专用目标分发按设备模式选输出，配置见 [outpost/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
