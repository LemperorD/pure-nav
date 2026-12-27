# 弹道云台：拦截时间、发射方向与发射许可

> **一句话看懂：** 子弹飞过去要花时间 \(T\)，这期间敌人跑了一段、重力还把子弹拽低了 \(\frac{1}{2}gT^2\)；弹道云台数值求解相遇方程 \(F(T)=0\) 的最小低弧根，算出抬枪角度与飞行时间，并在观测/反馈新鲜且对准误差达标时给出 `fire_authorized` 发射许可建议。

## 先读来源：论文与实现关系

- [Projectile motion](https://en.wikipedia.org/wiki/Projectile_motion)：无空气阻力抛体运动的通用几何与公式背景；本页只用最低阶的恒定重力模型，没有复现文献中的阻力、马格努斯力或弹道系数模型。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库已经标定实车初速、枪口偏移和发射延迟。

> **实现状态：已接入 `gimbal_ballistic` 位置模式。** 输出拦截方向、飞行时间和 `fire_authorized` 许可位；不控制扳机、不保证命中，也没有把弹道接入 `gimbal_pid`/`gimbal_mpc` 的速度环。先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)和[云台控制](../autoaim/AIM_CONTROL.md)。

## 参数概要：先确定哪些量能调

当前配置：[`src/auto_aim/autoaim_common/solver/backends/gimbal_ballistic/config.yaml`](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_ballistic/config.yaml)。参数表按配置层级原样列出；默认值只是示例，不是跨车型推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `gimbal_offset_m` | `[0, 0, 0]` | 云台转轴相对 base 的平移，m。 |
| `muzzle_offset_m` | `[0, 0, 0]` | 枪口相对云台转轴的 base 系附加平移，m；与 `gimbal_offset_m` 相加得到发射点。 |
| `validity_s` | `0.1` | 解算结果有效时长，s。 |
| `ballistics.initial_speed_mps` / v₀ | `25.0` | 弹丸离开枪口时的初速，m/s；必须按本车弹丸、摩擦轮和电池状态标定。 |
| `ballistics.gravity_mps2` / g | `9.80665` | 发射参考系中的重力加速度，m/s²。 |
| `ballistics.launch_latency_s` / t_l | `0.0` | 从解算时刻到实际发射的控制/通信延迟，s。 |
| `ballistics.max_flight_time_s` / T_max | `0.8` | 搜索和预测的最大飞行时间，s；与发射延迟之和不超过 2 s。 |
| `ballistics.fire_tolerance_rad` | `0.01` | 反馈云台角与弹道瞄准角的最大允许差，rad。 |
| `ballistics.max_target_age_s` | `0.2` | 允许发射的目标观测最大年龄，s。 |
| `ballistics.max_feedback_age_s` | `0.1` | 允许发射的云台反馈最大年龄，s。 |

### 概括性的调参顺序

先用固定距离、已知高度的静止靶标定 `muzzle_offset_m` 和 `initial_speed_mps`，再测通信/发射延迟；最后用移动靶和近距离/远距离两组目标核对 `fire_tolerance_rad`。不要用提高容差掩盖初速、枪口偏移或云台反馈时间错误。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 覆盖 `[0, t_l + T_max]` 的目标预测序列、当前车体位姿、云台反馈和发射参数；目标位置与预测序列使用同一参考系。 |
| 输出 | 位置模式 `AimSolution`：拦截方向的 `yaw_rad/pitch_rad`、`flight_time_s`、`fire_authorized`、目标和有效期。 |

<div class="equation">T_l = t_l + T<br>p_T(t) = 目标预测在时刻 t 的位置<br>p_proj(T) = 0.5 g T² + v₀ T d<br>F(T) = ‖p_T(t_l+T) − 0.5 g T²‖² − (v₀T)² = 0</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

发射延迟把目标查询时刻从 `T` 移到 `t_l+T`；初速决定 `F(T)` 的缩放，并决定同一距离下的飞行时间；重力项随 `T²` 进入，近距离时可以忽略它的视觉影响，但远距离和低弹速时必须保留。`max_flight_time_s` 决定搜索上限和预测请求时长；`valid_until_ns` 会进一步截断可用样本。`fire_tolerance_rad`、`max_target_age_s`、`max_feedback_age_s` 只影响发射许可，不改变云台指向角。

## 1. 相遇条件

设发射点在 base 系中的位置为

<div class="equation">m_B = gimbal_offset_m + muzzle_offset_m</div>

目标预测点先变换到 base 系并相对发射点平移：

<div class="equation">p_B(t) = R_BW (p_W(t) − t_WB) − m_B</div>

重力在 base 系中为 `g_B = R_BW (0, 0, −g)`；如果底盘有坡度，不能直接把世界系重力硬编码成 base 的 −z。弹丸在发射后的轨迹为

<div class="equation">p_proj(T) = 0.5 g_B T² + v₀ T d，‖d‖ = 1</div>

要求在发射延迟之后的目标时刻 `t_l + T` 与目标相遇：

<div class="equation">p_proj(T) = p_B(t_l + T)</div>

对固定 `T`，所需的初速度向量是

<div class="equation">w(T) = (p_B(t_l + T) − 0.5 g_B T²) / T</div>

它必须满足 `‖w(T)‖ = v₀`，于是得到一维的飞行时间方程 `F(T)=0`。如果目标位置由预测器给出离散样本，则 `p_B(·)` 在样本之间做线性插值；超出预测覆盖时不得外推。

## 2. 低弧根与数值求根

`F(T)` 在目标位于射程内时通常先正、后负、再变正，对应低弧和高弧两个根。本实现取从正到负的首个根，也就是低弧解；目标在射程外时没有根。扫描步长默认 2 ms，找到变号区间后用二分法求根，再从根处重建方向：

<div class="equation">d = w(T) / ‖w(T)‖，yaw=atan2(d_y,d_x)，pitch=atan2(d_z,√(d_x²+d_y²))</div>

根处再验证 `‖w(T)‖ = v₀` 和有限性。`T` 为零、发射点与目标几乎重合、水平距离为零、样本时间不递增或预测覆盖不足都会返回无效弹道解；这时产品可以回退到几何视线角度继续跟随，但不会授权发射。

这里的模型不含空气阻力、弹丸下坠系数、枪口速度随温度/电池变化、目标加速度超过预测器模型的部分，也没有补偿底盘在飞行时间内的运动。它是一阶拦截模型，不是命中率模型。

## 3. 发射许可

`fire_authorized` 是瞄准服务给出的**建议位**，不是扳机命令。只有在以下条件同时成立时才为真：

1. 目标处于跟踪/预测状态，且目标观测年龄不超过 `max_target_age_s`；
2. 云台反馈有效、处于 base 系、反馈年龄不超过 `max_feedback_age_s`；
3. 目标样本覆盖发射延迟加飞行时间，且命中时刻不越过预测有效期；
4. 目标不是雷达辅助保持状态（`lidar_assisted=false`）；
5. 将反馈角按反馈年龄外推到当前时刻后，与弹道 `yaw/pitch` 的环绕误差不超过 `fire_tolerance_rad`。

<div class="equation">|wrap(yaw_ref − yaw_fb(t_now))| ≤ tol<br>|pitch_ref − pitch_fb(t_now)| ≤ tol</div>

命中时刻还必须落在 `AimSolution.valid_until_ns` 内。设备执行端应检查 `status`、`valid_until_ns`、`control_mode` 和自身扳机/发射限制；本仓库不提供发射通道、弹膛状态、射频限制或连发调度。把“云台误差很小”当成“命中已保证”会掩盖目标机动、弹速误差、枪口偏移和延迟估计错误。

## 4. 与 PID/MPC 和底盘的关系

当前 `gimbal_ballistic` 是位置模式产品：它给出拦截方向，设备位置环负责跟踪；它不输出经过速度环模型的角速度指令。`gimbal_pid`/`gimbal_mpc` 继续只做几何预测跟随，没有在本轮启用弹道。若要把弹道送入速度环，需要：

- 让每个控制时刻的参考都对应“该时刻发射的拦截解”，而不是只把当前拦截角当作常量目标；
- 把预测请求扩展到发射延迟加飞行时间，并保持时域内目标样本完整；
- 用实测速度环响应和弹道解算时延重新验收 MPC 的预测模型。

当前发射点是 base 系中的固定平移（云台转轴加枪口附加偏移），不随 yaw/pitch 旋转；当枪口明显偏离转轴时，这一近似会带来随姿态变化的误差，必须用实车标定或后续把枪口随动加入模型。

## 5. 验证

- 静止靶与移动靶的数值测试用独立抛体公式回代，检查拦截点与 `p_proj(T)` 的误差小于 1e-6 m；
- 求解器测试检查位置模式状态、飞行时间、移动目标 yaw、预测覆盖不足时的几何回退，以及反馈过期、目标过期、对准误差和丢失状态对 `fire_authorized` 的影响；
- 配置测试拒绝非正初速、过大的最大飞行时间、超出 2 s 的延迟/飞行和过大的发射容差；
- 实车仍需要标定初速、枪口偏移、云台零位、发射延迟和速度环；目前没有用实弹或真实目标验证命中率。

## 公式与代码逐项对应

下表将弹道云台的预测采样、低弧相遇方程求根、发射方向重建、几何回退与五重发射许可逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 预测请求与发射系转换：<br>\(p_B(t)=R_{BW}(p_W(t)-t_{WB})-m_B\)，\(g_B=R_{BW}(0,0,-g)^T\) | \(m_B=\text{gimbal\_offset\_m}+\text{muzzle\_offset\_m}\) | `src/auto_aim/autoaim_common/solver/product.cpp` | `GimbalSolver::predictionRequest`, `GimbalSolver::solve`, `samples`, `gravity_base` | `options_.ballistic` 为真时请求步长 10 ms、最多 201 点覆盖 `launch_latency_s + max_flight_time_s`；过滤超出 `valid_until_ns` 的样本 |
| 样本分段线性插值：<br>\(p_B(t_l+T)=p_{\text{low}}+\alpha(p_{\text{high}}-p_{\text{low}})\) | \(t_l\) 为 `launch_latency_s`；\(T\) 为飞行时间 `flight_s` | `src/auto_aim/gimbal/ballistics.cpp` | `positionAt` | 使用 `std::lower_bound` 定位时间区间并线性插值；严格拒绝超出 `[samples.front().time_s, samples.back().time_s]` 的外推 |
| 相遇方程残差：<br>\(F(T)=\lVert p_B(t_l+T)-\frac{1}{2}g_B T^2\rVert_2^2-(v_0 T)^2\) | \(v_0\) 为 `initial_speed_mps`；\(g_B\) 为底盘系重力向量 | `src/auto_aim/gimbal/ballistics.cpp` | `residual` | 在 `solve` 前校验 `samples` 时间严格递增、`launch_latency_s <= samples.back().time_s` 且起始值 `start_value > 1e-12` |
| 低弧根扫描与 48 次二分求解：<br>\(F(T_{\text{low}})>0,\;F(T_{\text{up}})\le 0\) | 步长 `search_step_s`（默认 2 ms）截断到 `max_flight` | `src/auto_aim/gimbal/ballistics.cpp` | `gimbal::solve`（弹道重载） | 扫描首个从正到负的变号区间即停（取低弧解）；48 次二分后校验终值 `\lvert value\rvert <= 1e-8` |
| 发射方向重建与几何回退：<br>\(w(T)=\frac{p_B(t_l+T)-\frac{1}{2}g_B T^2}{T}\)，\(d=\frac{w(T)}{\lVert w(T)\rVert_2}\) | 方向 `direction` 送入 `gimbal::solve` 求拦截角 | `ballistics.cpp`, `product.cpp` | `gimbal::solve`, `BallisticSolution`, `GimbalSolver::solve` | 若弹道求解返回 `valid = false`（射程外/样本不足/奇异），接入层保留前序几何视线角且 `fire_authorized = false` |
| 发射许可五重门控：<br>\(\lvert \operatorname{wrap}(\psi_{\text{ref}}-\psi_{\text{fb}}(t_{\text{now}}))\rvert \le \text{tol}\) | 反馈按 `feedback_age` 线性外推；`tol` 为 `fire_tolerance_rad` | `src/auto_aim/autoaim_common/solver/product.cpp` | `GimbalSolver::solve`, `solution.fire_authorized`, `feedback_valid`, `target_valid` | 须同时满足反馈新鲜有效、目标新鲜（`<= max_target_age_s`）、`launch_latency_s + flight_time_s <= remaining_s`、`!target.lidar_assisted` 与双轴角度误差达标 |

## 仓库实现与配置

- [弹道内核](../../../src/auto_aim/gimbal/ballistics.hpp) / [ballistics.cpp](../../../src/auto_aim/gimbal/ballistics.cpp)
- [产品与发射许可](../../../src/auto_aim/autoaim_common/solver/product.cpp)
- 选择 `algorithms.gimbal: gimbal_ballistic`，配置见 [gimbal_ballistic/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_ballistic/config.yaml)。输出 `kPosition`，`AimSolution` 额外带 `flight_time_s` 和 `fire_authorized`。

本轮验证边界见[自瞄弹道拦截与发射许可接入记录](../research/AUTOAIM_BALLISTICS_20261217.md)。

返回[算法目录](../learning/ALGORITHMS.md)。
