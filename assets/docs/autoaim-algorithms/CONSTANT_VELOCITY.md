# 恒速卡尔曼：位置、速度与短期预测

> **一句话看懂：** 最经典易懂的 6 维线性卡尔曼滤波——假设目标短时间内沿三维直线匀速运动，用多帧观测滤掉测距抖动并算出速度，从而预测未来位置；视觉短时遮挡时还可选用同参考系雷达动态航迹做速度保持。

## 先读来源：论文与实现关系

- [R. E. Kalman, A New Approach to Linear Filtering and Prediction Problems (1960)](https://doi.org/10.1115/1.3662552)：线性滤波的原始理论。
- [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)：入门推导与非线性扩展背景，不代表当前原型采用全部数值改进。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 constant_velocity 原型。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/tracker/backends/constant_velocity/config.yaml` ](../../../src/auto_aim/autoaim_common/tracker/backends/constant_velocity/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `constant_velocity` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `30` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `target_size_m` | `[0.135, 0.055]` | 检测框近似深度用的目标宽高 m；透视侧转会使框宽高测距产生系统偏差。 |
| `max_prediction_s` | `0.3` | 相对最后有效量测的最大预测时长 s；空帧不得续期。 |
| `process_noise` | `5.0` | 当前代码将其平方乘连续白噪声积分 Q；头文件标 m/s²，但量纲严格解释应为 m/s^(3/2)，不能照搬离散加速度 σ。 |
| `measurement_noise` | `0.05` | 位置量测标准差 m；代码平方后形成 R。 |
| `gate_distance_m` | `1.0` | 位置关联硬门限 m；太小易丢失，太大易串目标。 |
| `min_confidence` | `0.3` | 接收检测的最低分数 [0,1]；不等于测量方差。 |
| `lidar_assist.enabled` | `true` | 视觉丢失时允许雷达动态航迹保持；没有外部航迹时等于关闭。 |
| `lidar_assist.max_age_s` | `0.3` | 雷达动态航迹快照的最大年龄 s；过期快照拒绝关联。 |
| `lidar_assist.association_gate_m` | `1.0` | 雷达航迹与视觉预测位置的最大关联距离 m。 |
| `lidar_assist.velocity_noise_mps` | `0.3` | 雷达平移速度伪量测的标准差 m/s。 |
| `lidar_assist.max_hold_s` | `1.2` | 距最后一次视觉观测的最长辅助保持时间 s。 |

### 概括性的调参顺序

先验证框尺寸测距偏差和外参，再用静态数据估 R；运动回放调 process_noise，
然后设置关联距离与最大预测年龄。启用雷达辅助时，先检查同一时刻雷达与视觉
的坐标/时间戳，再调 `association_gate_m` 和速度噪声；不要用压低噪声来掩盖未对齐的坐标或时延。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 检测框、相机标定、曝光时刻观察者状态与目标尺寸；生成统一参考系的位置量测 z∈R³。可选同参考系的雷达动态航迹用于视觉丢失保持。 |
| 输出 | 六维 x=[p_x,p_y,p_z,v_x,v_y,v_z]ᵀ 对应的 TargetState 及有限时长预测；辅助保持时置 `lidar_assisted`。 |

<div class="equation">F=[I,Δt I;0,I]，H=[I,0]；Q=q[Δt³I/3,Δt²I/2;Δt²I/2,Δt I]，q=process_noise²；R=measurement_noise² I。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`measurement_noise` 增大使观测权重减小；`process_noise` 增大允许速度更快变化。代码的 Q 是连续白噪声积分形式，与 Δt⁴/4 的分段常加速度模型不同；现有注释单位有差异，按实际 Q 解释，不混拷调参值。

单帧只能看到位置，多帧才能推断速度。恒速模型不是认为目标绝不加速，而是把短期加速度作为过程扰动处理。

## 1. 状态与线性模型

状态按 [px,py,pz,vx,vy,vz] 排列，位置量测 z∈R³。令 I 是 3×3 单位阵：

<div class="equation">F=[[I,ΔtI],[0,I]]，H=[I,0]<br>x⁻=Fx，P⁻=FPFᵀ+Q<br>r=z−Hx⁻，S=HP⁻Hᵀ+R<br>K=P⁻HᵀS⁻¹，x⁺=x⁻+Kr</div>

当前原型用已知宽/高与框尺寸分别反投影估深度，对有效估计取平均，再得到相机三维点并做坐标变换。这不是双目三角测量；侧向倾斜和遮挡会破坏尺寸假设。

## 2. Q 与 R 的物理含义

代码每轴采用 q[[Δt³/3,Δt²/2],[Δt²/2,Δt]]，q 为参数平方，位置量测 R=σ²I。这对应连续白噪声加速度谱的离散形式；参数注释若写 m/s²，不能据此忽略谱强度与离散噪声的单位区别。

Q 大更容易响应加速但预测更不确定；R 大更相信运动预测、较少跟随抖动。二者不能修复系统性尺度与时延偏差。

## 3. 滤波与只读外推

真实图像到来时按观测间隔预测并更新；无观测时在期限内保留预测状态；控制器请求绝对时刻序列时，按 p(t+τ)=p(t)+vτ 生成样本，不推进在线滤波历史。

当前原型核心的协方差更新是简单形式，显式求逆；通用工程改进可考虑分解求解和 Joseph 更新，但不能把改进建议写成现有实现。

## 4. 一个预测误差例子

初始位置/速度准确而目标保持加速度 a，恒速外推 τ 的位置偏差为 ½aτ²。a=2 m/s²、τ=0.3 s 时约 0.09 m，说明预测窗口越长模型偏差增长越快。

旋转装甲板换面是更强的模型变化，不能靠单一板位置恒速状态正确解释整车几何，宜使用整车 EKF。

## 5. 参数与生命周期

距离门限决定是否继续关联，分数门限决定量测采用；`max_prediction_s` 限制丢测预测，空帧不得续期。初始速度不确定度应足够大，防止把静止初值误当已知速度。

验证静止、恒速、加速和遮挡，统计预测误差随 τ 的曲线、创新与误关联。有效空检测与推理失败应保留区别。

## 6. 雷达动态航迹的视觉丢失保持

当视觉没有新检测时，接入层可以检查 `AutoAimInput.lidar_obstacles`。只有同参考系、
已确认、未过期、快照年龄不超过 `max_age_s`，且按速度对齐到当前时刻后与视觉
预测位置距离不超过 `association_gate_m` 的航迹才参与。参与后使用速度伪量测：

<div class="equation">H_v=[0 I]，R_v=σ_v² I<br>r_v=v_L−v⁻，S_v=H_v P⁻ H_vᵀ+R_v<br>K_v=P⁻ H_vᵀ S_v⁻¹，x⁺=x⁻+K_v r_v</div>

该更新是速度伪量测，不是位置量测；位置状态会按状态协方差交叉项随卡尔曼
更新变化，但不把雷达簇中心当作装甲板位置观测。视觉最后观测时刻
和 `track_id` 不因雷达辅助而更新；最长保持时间为 `max_hold_s`，实际
`valid_until` 还受雷达 `valid_until_ns` 限制。保持期间输出状态为 `kPredicting`
且带 `lidar_assisted=true`；视觉重新出现后恢复 `kTracking`，该标记清零。
这使云台可以在短时遮挡时继续跟踪，但弹道/发射许可仍要求视觉观测，不能把
雷达辅助状态当成开火依据。

本实现的仿真验证见[自瞄接入雷达动态障碍辅助](../research/AUTOAIM_LIDAR_ASSIST_20261217.md)：
视觉遮挡 1 s 时，纯视觉只有 5/17 帧有效解算，雷达辅助 17/17 帧有效，遮挡期间
平均角误差从 3.26° 降到 1.34°。该结果使用合成目标点簇和恒速仿真目标，不代表
M-detector 或实车雷达的端到端精度。

## 公式与代码逐项对应

下表将单目尺寸测距、6 维恒速卡尔曼滤波、门控重置、雷达速度辅助与线性外推逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 框尺寸近似测距与反投影：<br>\(Z=\frac{1}{n}\sum f\frac{S}{s_{\text{px}}}\)，\(p_C=\begin{bmatrix}(u-c_x)Z/f_x\\(v-c_y)Z/f_y\\Z\end{bmatrix}\) | \(S\) 为目标真实宽高 `target_size_m`；\(s_{\text{px}}\) 为框像素宽高 | `src/auto_aim/predictor/constant_velocity.cpp` | `triangulate` | 对有效 `width_px > 1e-6` 与 `height_px > 1e-6` 分别估深求平均；`depth <= 0` 或非有限时拒绝 |
| 坐标链变换（相机→参考系）：<br>\(p_W=R_{WB}(R_{BG}(R_{GC}p_C+t_{GC}))+t_{WB}\) | \(R_{GC},t_{GC}\) 为 `camera_in_gimbal`；\(R_{BG}\) 为云台欧拉角；\(R_{WB},t_{WB}\) 为 `base_pose` | `src/auto_aim/autoaim_common/tracker/product.cpp` | `ConstantVelocityTracker::toReference` | 云台旋转按 `Z(yaw)*Y(pitch)*X(roll)` 合成，当前忽略云台相对 base 的安装平移 |
| 6 维状态预测与连续白噪声积分：<br>\(F=\begin{bmatrix}I&\Delta t I\\0&I\end{bmatrix}\)，\(Q=q\begin{bmatrix}\frac{\Delta t^3}{3}I&\frac{\Delta t^2}{2}I\\\frac{\Delta t^2}{2}I&\Delta t I\end{bmatrix}\) | `state_` 为 \([p_x,p_y,p_z,v_x,v_y,v_z]^T\)；\(q=\text{process\_noise}^2\) | `src/auto_aim/predictor/constant_velocity.cpp` | `Filter::predict`, `transfer`, `processCovariance` | 仅当 `initialized_ && dt > 0` 时执行；`now <= *last_now_ns_` 时接入层不推进滤波并输出 `kLost` |
| 位置量测更新：<br>\(r=z-Hx^-\)，\(S=HP^-H^T+R\)，\(K=P^-H^T S^{-1}\) | \(H=[I,0]\)；\(R=\text{measurement\_noise}^2 I\) | `src/auto_aim/predictor/constant_velocity.cpp` | `Filter::update` | 首次未初始化调用 `reset`；内核采用 `(I - k*h) * covariance_` 与显式 `s.inverse()` 更新 |
| 距离门限与目标跳变重置：<br>\(\lVert \hat{p}-z\rVert_2 > \text{gate\_distance\_m}\) | \(\hat{p}\) 为先验预测位置；\(z\) 为新位置量测 | `product.cpp`, `constant_velocity.cpp` | `ConstantVelocityTracker::update`, `Filter::reset` | 超门限视为新目标，递增 `track_id_` 并调用 `reset`（速度置 0，位置方差 `measurement_noise_^2`，速度方差 `100.0`） |
| 雷达速度伪量测保持：<br>\(H_v=[0,I]\)，\(R_v=\sigma_v^2 I\)，Joseph 更新 \(P^+\) | \(v_L\) 为雷达航迹速度；\(\sigma_v\) 为 `lidar_velocity_noise_mps` | `product.cpp`, `constant_velocity.cpp` | `ConstantVelocityTracker::update`, `Filter::updateVelocity` | 仅在无视觉新观测、同参考系且满足 `age <= max_age_s` 与位置距离 `< association_gate_m` 时触发；用 Joseph 形式保对称正定，置 `lidar_assisted = true` 与 `kPredicting` |
| 只读未来预测序列：<br>\(p(t+\tau)=p(t)+v\tau\) | \(\tau\) 为相对最新观测的预测超前时间 | `src/auto_aim/autoaim_common/tracker/product.cpp` | `ConstantVelocityTracker::predict`, `buildPrediction` | 读取 `latest_` 按恒速直线外推生成预测点，不改变在线滤波器的 `state_` 与 `covariance_` |

## 仓库实现与配置

- [src/auto_aim/predictor/constant_velocity.cpp](../../../src/auto_aim/predictor/constant_velocity.cpp)
- [src/auto_aim/autoaim_common/tracker/product.cpp](../../../src/auto_aim/autoaim_common/tracker/product.cpp)

选择 `algorithms.predictor: constant_velocity`，配置见 [constant_velocity/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/constant_velocity/config.yaml)。

返回[算法目录](../learning/ALGORITHMS.md)。
