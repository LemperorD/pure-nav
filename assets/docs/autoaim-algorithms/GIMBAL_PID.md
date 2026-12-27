# 云台 PID：角速度前馈与反馈阻尼

> **一句话看懂：** 如果只靠角度误差乘 \(k_p\) 追移动目标，云台永远会落后目标一截；云台 PID 在角度反馈基础上叠加**目标几何角速度前馈**，并用实测角速度做微分阻尼，输出平滑的云台角速度指令。

## 先读来源：论文与实现关系

- [K. J. Åström & T. Hägglund, The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)：PID 设计背景；本页双轴参考前馈和重置合同以代码为准。
- [S. Hutchinson, G. D. Hager & P. I. Corke, A Tutorial on Visual Servo Control (1996)](https://doi.org/10.1109/70.538972)：视觉参考到执行器闭环的背景。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 gimbal_pid 速度模式。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml` ](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `gimbal_pid` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `100` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `gimbal_offset_m` | `[0, 0, 0]` | 云台原点相对 base 的三维平移 m；应标定而不是为降低误差随意微调。 |
| `validity_s` | `0.03` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |
| `control.max_yaw_rate_rps` | `6.0` | yaw 速度指令上限 rad/s，应不超过设备能力。 |
| `control.max_pitch_rate_rps` | `4.0` | pitch 速度指令上限 rad/s，应不超过设备能力。 |
| `control.max_feedback_age_s` | `0.1` | 云台反馈最大年龄 s；超龄拒绝控制。 |
| `control.reset_interval_s` | `0.1` | 控制间隔超过该值时重置历史状态，单位 s，避免跨断流继续积分/热启动。 |
| `pid.yaw.kp` | `8.0` | 比例增益：将误差变成纠偏速度；单位取决于该轴输入/输出。 |
| `pid.yaw.ki` | `1.0` | 积分增益：将误差时间积分变成速度；过大会积累饱和误差。 |
| `pid.yaw.kd` | `0.1` | 微分增益：抑制误差快速变化；对采样抖动与噪声敏感。 |
| `pid.yaw.integral_limit_rps` | `1.0` | 积分项输出限幅 rad/s，限制积分贡献而非原始积分状态的角度。 |
| `pid.pitch.kp` | `10.0` | 比例增益：将误差变成纠偏速度；单位取决于该轴输入/输出。 |
| `pid.pitch.ki` | `1.0` | 积分增益：将误差时间积分变成速度；过大会积累饱和误差。 |
| `pid.pitch.kd` | `0.1` | 微分增益：抑制误差快速变化；对采样抖动与噪声敏感。 |
| `pid.pitch.integral_limit_rps` | `0.8` | 积分项输出限幅 rad/s，限制积分贡献而非原始积分状态的角度。 |

### 概括性的调参顺序

先标定反馈方向与最大速度，关闭积分调比例，再调微分/前馈，最后加入积分并测试饱和、换目标和反馈断流。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 固定参考系目标/预测序列、当前车体/云台状态、安装偏移；反馈时间须有效且与控制时刻相容。 |
| 输出 | 速度模式 AimSolution：目标角和有界 yaw/pitch 速度指令 rad/s；反馈或目标失效时不给有效控制。 |

<div class="equation">e=wrap(θ_ref−θ_meas)，u=θ̇_ref+kp·e+I+kd·(θ̇_ref−θ̇_meas)；积分贡献按 integral_limit_rps 限幅并处理饱和。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`pid.yaw.*` 与 `pid.pitch.*` 分别调轴。`integral_limit_rps` 限制积分输出，`control.reset_interval_s` 防止跨长间隔保留旧状态，`max_feedback_age_s` 是时效门控。不能把调大有效期当作解决延迟。

与几何位置参考相比，云台 PID 显式读取角度及角速度反馈，输出给设备速度环。目标模型产生参考，PID 不重新估计目标未来轨迹。

## 1. 角度与角速度参考

当前目标位置/速度先变换为相对几何；视线求导可得 yaw 参考角速度：

<div class="equation">yaẇ_ref=(xẏ−yẋ)/(x²+y²)<br>ρ̇=(xẋ+yẏ)/ρ<br>pitcḣ_ref=(ρż−zρ̇)/(ρ²+z²)</div>

推导依赖相对位置/速度处于同一坐标系；完整移动观察者还涉及底盘平移与旋转。当前产品短时固定底盘位姿，不能把这个近似当作完整相对运动补偿。

## 2. 控制律

<div class="equation">e=angle_ref−angle_feedback（yaw 取最短角）<br>u=rate_ref+kp·e+I+kd(rate_ref−rate_feedback)<br>I←I+ki·e·Δt</div>

速度前馈表达目标视线已经在怎样转；P 提供角度纠偏；速度差 D 提供阻尼，避免对角度阶跃直接差分的冲击；I 补偿持续偏差。

## 3. 时间对齐与饱和处理

反馈角度用反馈角速度短时对齐控制时刻，原始反馈年龄仍受限制。实际调用间隔参与积分，首次或重置用名义周期；重复/倒退控制时间拒绝。

积分有配置限幅；输出达到角速度上限时，仅允许积分朝解除饱和方向变化。初始化、目标 ID/会话/参考系改变或调用间隔过大都会清历史，防止旧目标积分带入新目标。

## 4. 计算过程与例子

请求预测器当前点 → 校验目标/观察者/反馈与期限 → 算视线和参考速度 → 对齐反馈 → 更新双轴 PID → 限速 → 输出有效期限内速度命令。

若角误差 0.1 rad、kp=2 s⁻¹、参考角速度 0.3 rad/s，忽略 I/D 时命令为 0.5 rad/s；限速后可能更小。若反馈已跟上前馈，角误差可接近零而命令仍非零，这是跟随运动目标所需。

## 5. 参数与验证

先验证设备速度环正方向和响应，再从 I=0 的小幅运动开始调 P/D。速度反馈噪声影响 D，延迟过大时增益越高未必越稳。配置频率不创建独立控制线程，当前进程按输入帧调用解算器。

记录角度误差、角速度误差、饱和时间、反馈年龄、实际周期与积分重置。测试静止/移动参考、yaw 环绕和目标切换。

## 公式与代码逐项对应

下表将云台速度环 PID 的输入与重置校验、视线角速度参考、反馈对齐及条件抗饱和控制律逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 输入时效校验与历史重置 | 目标与云台反馈年龄、会话和断流间隔门控 | `src/auto_aim/autoaim_common/solver/controller_product.cpp` | `validInput`, `GimbalController::solve`, `init` | 校验目标/观察者年龄 `<= max_feedback_age_s`、`feedback.header.frame == kBase`；时间倒退、目标/会话/参考系切换或间隔 `> reset_interval_s` 时调用 `init()` 清零积分 |
| 视线参考角与角速度导数：<br>\(\dot{\psi}=\frac{x\dot{y}-y\dot{x}}{x^2+y^2}\)，\(\dot{\theta}=\frac{\rho\dot{z}-z\dot{\rho}}{\rho^2+z^2}\) | \((x,y,z)\) 与 \((\dot{x},\dot{y},\dot{z})\) 为底盘系相对位置和速度 | `src/auto_aim/autoaim_common/solver/controller_product.cpp` | `pointReference`, `reference` | 取 `target.points.front()` 逆变换到底盘并扣 `gimbal_offset_m`；调用 `gimbal::solve` 得目标角，再求导得 `AxisReference::rate_rps` |
| 反馈时刻对齐与环绕误差：<br>\(\theta_{\text{fb}}(t_{\text{now}})=\theta_{\text{fb}}+\dot{\theta}_{\text{fb}}\cdot\text{age}\) | `age` 为控制时刻相对反馈戳的延迟秒数 | `src/auto_aim/autoaim_common/solver/controller_product.cpp` | `GimbalController::solve`, `age`, `error` | yaw 误差经 `std::remainder(current[0].angle_rad - angle[0], 2 * kPi)` 取最短路径；pitch 直接相减 |
| 前馈 PID 控制律：<br>\(u_{\text{base}}=\dot{\theta}_{\text{ref}}+k_p e+k_d(\dot{\theta}_{\text{ref}}-\dot{\theta}_{\text{meas}})\) | `integral_rps_` 为积分速度状态；\(k_p,k_i,k_d\) 在 `PidOptions` | `src/auto_aim/gimbal/pid_controller.cpp` | `PidController::step`, `base`, `increment` | 微分项使用参考与反馈角速度差（不微分阶跃角度）；任一输入或 `dt_s <= 0` 非法时调用 `reset()` 并返回 `NaN` |
| 积分限幅与条件抗饱和：<br>\(I_{\text{cand}}=\operatorname{clamp}(I+k_i e\Delta t,\pm I_{\max})\) | \(I_{\max}\) 为 `integral_limit_rps`；限幅 `max_rate_rps` | `src/auto_aim/gimbal/pid_controller.cpp` | `PidController::step`, `candidate`, `integral_rps_` | 仅当满足 `output <= max_rate_rps`（或 `increment < 0`）且 `output >= -max_rate_rps`（或 `increment > 0`）时提交 `integral_rps_`，防止饱和反向迟滞 |
| 速度模式输出与有效期截断 | 有效期同时受目标寿命和剩余反馈年龄限制 | `src/auto_aim/autoaim_common/solver/controller_product.cpp` | `GimbalController::solve`, `solution` | 输出 `kVelocity`、目标角 `yaw_rad/pitch_rad` 及限幅指令 `yaw_rate_rps/pitch_rate_rps`；`valid_until_ns <= now_ns` 时失败清状态 |

## 仓库实现与配置

- [src/auto_aim/gimbal/pid_controller.cpp](../../../src/auto_aim/gimbal/pid_controller.cpp)
- [src/auto_aim/autoaim_common/solver/controller_product.cpp](../../../src/auto_aim/autoaim_common/solver/controller_product.cpp)
- [assets/docs/guides/GIMBAL_CONTROL.md](../../../assets/docs/guides/GIMBAL_CONTROL.md)

选择 `algorithms.gimbal: gimbal_pid`，配置见 [gimbal_pid/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml)。设备必须按 `kVelocity` 执行。

返回[算法目录](../learning/ALGORITHMS.md)。
