# 小符预测：三维圆平面与线性相位

> **一句话看懂：** 小符扇叶在固定三维平面内匀速画圆旋转——算法先拟合出这个三维圆平面与圆心，再把每次观测投影成圆周相位角并用直线 \(\theta(t)=a+bt\) 拟合，就能准确推算出子弹飞过去时扇叶会转到哪里。

## 先读来源：论文与实现关系

- [G. H. Golub & V. Pereyra, The Differentiation of Pseudo-Inverses and Nonlinear Least Squares Problems Whose Variables Separate (1973)](https://doi.org/10.1137/0710036)：线性/可分离最小二乘背景；当前线性相位为仓库自有模型，不是论文中的能量机关算法。
- [S. Hutchinson, G. D. Hager & P. I. Corke, A Tutorial on Visual Servo Control (1996)](https://doi.org/10.1109/70.538972)：三维几何与视觉闭环背景，不提供比赛目标尺寸依据。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 rune_small 产品。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/tracker/backends/rune_small/config.yaml` ](../../../src/auto_aim/autoaim_common/tracker/backends/rune_small/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `rune_small` | 工厂选择标识；必须与加载器支持的算法一致。 |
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

<div class="equation">θ(t)=c+b t；p(t)=c_W+radius_m[e₁cosθ(t)+e₂sinθ(t)]；v=radius_m·θ̇[−e₁sinθ+e₂cosθ]。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`window_s/min_span_s` 决定可用于估计的时间跨度；相位按 2π/5 处理扇叶身份跳变。大符 `min_frequency_rps/max_frequency_rps` 是角频率搜索范围，需按赛季与实际装置核对；`max_residual_rad` 作用在角度拟合而非像素误差。

圆周目标的速度方向一直变化，即使角速度恒定，也不能用三维恒速直线长期预测。小符模型在三维固定圆平面上拟合连续相位。

## 1. 几何与相位状态

圆心 c、单位正交平面基 e₁/e₂、半径 r 描述空间几何；θ 描述靶点在圆上的相位。

<div class="equation">p(t)=c+r[e₁cosθ(t)+e₂sinθ(t)]<br>θ(t)=a+b(t−t₀)<br>v(t)=rb[−e₁sinθ(t)+e₂cosθ(t)]</div>

a 是参考相位，b 为 rad/s 角速度，可正可负。圆平面与观察者变换通过独立五点检测/PnP 初始化，不能从二维像素圆直接假定世界系圆平面。

## 2. 换叶与相位解缠

五叶结构每个扇区相隔 2π/5。检测对象换叶时，原始角度可能跳一个扇区；需要结合最近真实观测的局部速度，选取连续转子相位分支，并记录被选扇叶偏移。

<div class="equation">θ_cont = θ_pred + remainder(θ_obs−θ_pred, 2π/5)</div>

如果采样间隔与最大速度允许超过半扇区运动，就无法唯一判断跳了几叶。当前内核拒绝这种混叠情形，而不是随意补圈。

## 3. 线性相位拟合

窗口内样本 (tᵢ,θᵢ) 构成设计矩阵行 [1,tᵢ−t₀]，求 min Σwᵢ(θᵢ−a−bτᵢ)²。内核使用 QR 与鲁棒权重，降低通过初始门控后仍存在的角点抖动影响。

每帧不是差分像素求速度；拟合的是连续角度。预测读取模型在绝对时刻的相位与瞬时速度，不修改真实窗口。

## 4. 参数与例子

窗口长降低噪声，却更慢响应速度变化；残差阈值太严会迟迟不就绪，太松会接收错误相位。r=0.7 m、b=1 rad/s 时切向速度为 0.7 m/s，方向随相位变化。

半径与平面误差会成为位置预测误差；小符恒角速度假设不应自动用于大符。设备显式选择大小符，不从激活类别猜测。

## 5. 验证

先用已知圆心、平面、半径的合成相位检查换叶、正反转和掉帧；再用真实标定视频测几何和相位误差。当前真实小符与实车效果尚未验收，软件模型可运行不表示精度达标。

## 仓库实现与配置

- [src/auto_aim/predictor/rune_motion.cpp](../../../src/auto_aim/predictor/rune_motion.cpp)
- [src/auto_aim/autoaim_common/tracker/special_product.cpp](../../../src/auto_aim/autoaim_common/tracker/special_product.cpp)

配置见 [rune_small/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/rune_small/config.yaml)，需要独立符五点检测。

返回[算法目录](../learning/ALGORITHMS.md)。
