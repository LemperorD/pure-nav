# 大符预测：积分正弦相位与频率搜索

> **一句话看懂：** 大符的难点在于转速不是恒定的，而是按正弦规律周期性忽快忽慢；算法先在三维圆平面内解缠连续相位，再通过**频率网格搜索 + 稳健最小二乘**拟合积分正弦相位模型，预测未来击打角度。

## 先读来源：论文与实现关系

- [G. H. Golub & V. Pereyra, The Differentiation of Pseudo-Inverses and Nonlinear Least Squares Problems Whose Variables Separate (1973)](https://doi.org/10.1137/0710036)：可分离非线性最小二乘的理论背景；本文网格搜索与 IRLS 是当前实现策略。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 rune_large 产品，真实回放仍需验收。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml` ](../../../src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `rune_large` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `100` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `max_prediction_s` | `0.25` | 相对最后有效量测的最大预测时长 s；空帧不得续期。 |
| `min_confidence` | `0.5` | 接收检测的最低分数 [0,1]；不等于测量方差。 |
| `max_reprojection_error_px` | `5` | 角点欧氏重投影 RMS 上限 px；增大可能接受错误点序/平面解。 |
| `prediction_horizon_s` | `0.1` | 特殊目标产品输出预测点的超前时间 s；与最大允许预测年龄不同。 |
| `min_tracking_frames` | `5` | 进入跟踪状态所需有效帧数；不替代几何可观测性判定。 |
| `rune.radius_m` | `0.7` | 固定几何半径 m；不是此滤波器在线估计参数。 |
| `rune.half_width_m` | `0.15` | 符五点几何的实物半宽 m。 |
| `rune.half_height_m` | `0.15` | 符五点几何的实物半高 m。 |
| `rune.center_gate_m` | `0.5` | 符中心变化门限 m，拒绝不相容的几何观测。 |
| `rune.radius_gate_m` | `0.2` | 符观测半径误差门限 m。 |
| `motion.window_s` | `4` | 拟合保留的时间窗口 s；长窗口降噪但对运动变化反应慢。 |
| `motion.min_span_s` | `2` | 完整运动拟合所需最少时间跨度 s。 |
| `motion.min_frequency_rps` | `1.6` | 大符候选角频率下界 rad/s；小符线性拟合不使用它。 |
| `motion.max_frequency_rps` | `2.3` | 大符候选角频率上界 rad/s；频率不是 Hz。 |
| `motion.max_residual_rad` | `0.1` | 相位拟合 RMS 上限 rad，超过则不能宣称模型就绪。 |
| `motion.max_speed_rps` | `6` | 允许相位角速度绝对值上限 rad/s，用于拒绝跳变。 |

### 概括性的调参顺序

先确认五点顺序和实际尺寸，再校验圆心/半径门控，随后设置时间窗口与相位残差；大符最后搜索频率区间，小符不需要频率网格。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 符五点几何、相机标定和同步位姿；构成三维圆心 c_W、平面基 e₁/e₂、半径与按时间排序的相位样本。 |
| 输出 | RuneState：圆心/法向/半径、当前连续相位和角速度、拟合 RMS、motion_ready 与未来靶心。 |

<div class="equation">θ(t)=c+b t+C cos(ωt)+D sin(ωt)，θ̇=b−Cω sin(ωt)+Dω cos(ωt)；p(t)=c_W+radius_m[e₁cosθ(t)+e₂sinθ(t)]；v=radius_m·θ̇[−e₁sinθ+e₂cosθ]。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`window_s/min_span_s` 决定可用于估计的时间跨度；相位按 2π/5 处理扇叶身份跳变。大符 `min_frequency_rps/max_frequency_rps` 是角频率搜索范围，需按赛季与实际装置核对；`max_residual_rad` 作用在角度拟合而非像素误差。

大符使用变化角速度模型。直接对噪声角度做差分再拟合速度会放大噪声，因此当前实现直接拟合积分后的连续相位。

## 1. 从角速度到相位

若角速度有常值与周期分量，积分后可写为：

<div class="equation">θ(t)=c+bτ+C cos(ωτ)+D sin(ωτ)，τ=t−t₀<br>θ̇(t)=b−Cωsin(ωτ)+Dωcos(ωτ)<br>速度调制幅值 = ω√(C²+D²)</div>

ω 是调制频率，b 是平均角速度，二者不能混用。C/D 表达幅值与相位组合，可避免直接同时优化幅值和相位产生的部分非线性耦合。

## 2. 固定频率后为什么容易求解

给定 ω，设计矩阵每行 [1,τᵢ,cos(ωτᵢ),sin(ωτᵢ)] 对 β=[c,b,C,D] 线性。于是可以外层搜索 ω，内层求加权最小二乘：

<div class="equation">β*(ω)=argminβ ‖W(A(ω)β−θ)‖²<br>ω*=在合法候选中选择残差较小且满足物理门限者</div>

当前使用候选网格，不是声称实现了所有可分离最小二乘优化理论。拟合通过 QR 检查秩，并做少量 Huber IRLS 降权。

## 3. 当前流程

先处理三维圆平面与按 2π/5 换叶解缠；维护滚动相位窗口；样本数及时间跨度不足时只用线性阶段；满足条件后扫描频率网格，拟合并检查 RMS、秩与最大速度。

内核当前频率网格用 48 个区间、含端点 49 个候选；保存窗口端点并在密集内部删样，避免高帧率下样本上限导致时间跨度永远不足。参数与实现可演进，应按源码核对。

## 4. 可辨识性与错误就绪

短时间内正弦曲线很像直线，多组频率都可能拟合同一小段。低残差不足以证明正确频率，必须有足够时间跨度和运动激励。把 `min_span_s` 一味调小会更早输出，但未来误差可能更大。

例如拟合窗口不到一个明显弯曲区间，b 与周期项可以相互抵消；继续外推时它们迅速分离。应评价预测误差随 τ 变化，而非只看当前拟合 RMS。

## 5. 输出与验收边界

把 θ(t)、θ̇(t) 代入固定圆平面，生成位置和切向速度。预测序列固定被选扇叶，不在未来网格中换叶；窗口读取不能更新真实观测年龄。

频率和尺寸必须按实际目标核对。当前真实大符回放尚未达到持续拟合就绪，不能宣称完成实战预测。先测合成数据的已知频率恢复，再分开验收检测、解缠、平面几何和未来误差。

## 公式与代码逐项对应

下表将大符圆平面几何、\(2\pi/5\) 相位解缠、频率网格扫描与积分正弦 IRLS 拟合逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 圆平面建立、射线求交与解缠 | 共享五点 IPPE 初始化、固定平面求交及 \(2\pi/5\) 扇区解缠 | `special_product.cpp`, `rune_motion.cpp` | `runePose`, `intersectRunePlane`, `SpecialTracker::updateRune`, `RuneMotion::update` | 仅接收 `class_id == 0` 扇叶；后续帧用去畸变射线与固定平面 `(center_, normal_)` 相交，用最近两点局部速度 `local_speed` 解缠并记录 `offset_` |
| 积分正弦相位基函数：<br>\(\theta(t)=c+b\tau+C\cos(\omega\tau)+D\sin(\omega\tau)\) | \(\tau=t-t_0\)；`coefficients_` 为 \([c,b,C,D]^T\)；\(\omega\) 为 `frequency_` | `src/auto_aim/predictor/rune_motion.cpp` | `basis`, `RuneMotion::phase`, `origin_`, `coefficients_` | `basis(t, frequency)` 返回 `{1, t, cos(w*t), sin(w*t)}`；`origin_` 取当前滚动窗口首样本时刻 `samples_.front().time` |
| 频率网格扫描与分阶段切换：<br>\(\omega_k=\omega_{\min}+\frac{k}{48}(\omega_{\max}-\omega_{\min})\) | \(k=0\dots 48\)；周期模式需 `span >= min_span_s && count >= 24` | `src/auto_aim/predictor/rune_motion.cpp` | `RuneMotion::fit`, `periodic`, `steps` | 条件未满足时退化为 `dimensions = 2` 线性阶段；满足后在 `[min_frequency_rps, max_frequency_rps]` 间扫描 48 区间（49 个候选频率） |
| 满秩 QR、Huber IRLS 与速度门限：<br>\(\lvert b\rvert+\omega\sqrt{C^2+D^2} \le \text{max\_speed\_rps}\) | 权重 \(w_i=\sqrt{\min(1,\frac{r_{\max}}{\max(10^{-9},\lvert e_i\rvert)})}\) | `src/auto_aim/predictor/rune_motion.cpp` | `RuneMotion::fit`, `colPivHouseholderQr`, `amplitude` | 每个候选频率执行 3 轮 IRLS，非满秩跳过；用未加权残差算 RMS，拒绝峰值速度超 `max_speed_rps` 的过拟合，取最小 `rms` |
| 瞬时角速度与模型就绪：<br>\(\dot{\theta}(t)=b-C\omega\sin(\omega\tau)+D\omega\cos(\omega\tau)\) | 就绪须 `span >= min_span_s && count >= 24 && rms <= max_residual_rad` | `src/auto_aim/predictor/rune_motion.cpp` | `RuneMotion::speed`, `ready`, `residual` | 未满 24 点或跨度不足或 RMS 超 `max_residual_rad` 时 `ready_ = false`，接入层 `SpecialTracker::output` 保持 `kAcquiring` 不输出可用预测 |
| 固定圆平面三维位置与速度重建：<br>\(p=c_W+r(e_1\cos\theta+e_2\sin\theta)\)，\(v=\dot{\theta}(n\times(p-c_W))\) | \(\theta=\text{phase}(t)+\text{bladeOffset}()\) | `src/auto_aim/autoaim_common/tracker/special_product.cpp` | `SpecialTracker::output`, `SpecialTracker::predict`, `planeUp` | 预测序列固定在 `bladeOffset()` 对应的同一目标扇叶上求值，不在未来序列内自动换叶 |

## 仓库实现与配置

- [src/auto_aim/predictor/rune_motion.cpp](../../../src/auto_aim/predictor/rune_motion.cpp)
- [src/auto_aim/autoaim_common/tracker/special_product.cpp](../../../src/auto_aim/autoaim_common/tracker/special_product.cpp)

配置见 [rune_large/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml)，重点是窗口、跨度、频率范围、残差与最大速度。

返回[算法目录](../learning/ALGORITHMS.md)。
