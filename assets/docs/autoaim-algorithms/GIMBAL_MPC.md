# 云台 MPC：一阶速度环与盒约束 QP

> **一句话看懂：** 云台速度环响应有物理滞后（一阶时间常数 \(\tau\)），目标还在做曲线运动；云台 MPC 把电机滞后建进未来 0.2 s 的离散模型，结合预测器给出的整段未来轨迹求盒约束最优角速度，提前加速、提前收刹。

## 先读来源：论文与实现关系

- [D. Q. Mayne et al., Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)：有限时域约束控制背景；当前有限迭代、未收敛拒绝与模型假设需单独验证。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 gimbal_mpc 速度模式。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml` ](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `gimbal_mpc` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `100` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `gimbal_offset_m` | `[0, 0, 0]` | 云台原点相对 base 的三维平移 m；应标定而不是为降低误差随意微调。 |
| `validity_s` | `0.03` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |
| `control.max_yaw_rate_rps` | `6.0` | yaw 速度指令上限 rad/s，应不超过设备能力。 |
| `control.max_pitch_rate_rps` | `4.0` | pitch 速度指令上限 rad/s，应不超过设备能力。 |
| `control.max_feedback_age_s` | `0.1` | 云台反馈最大年龄 s；超龄拒绝控制。 |
| `control.reset_interval_s` | `0.1` | 控制间隔超过该值时重置历史状态，单位 s，避免跨断流继续积分/热启动。 |
| `mpc.horizon` | `20` | 预测步数 N；总时域 N·step_s，增加会扩大优化规模。 |
| `mpc.iterations` | `300` | 求解最大迭代数；增加计算预算，不保证模型正确或任意问题可解。 |
| `mpc.step_s` | `0.01` | 预测模型离散步长 s；与真实执行周期可不同，参考采样必须使用相同步长。 |
| `mpc.response_time_s` | `0.04` | 速度执行环一阶时间常数 s；应由阶跃响应辨识，不能当作自由优化权重。 |
| `mpc.angle_weight` | `100.0` | 角度跟踪误差平方权重；增大追随更强，也更依赖反馈与模型准确性。 |
| `mpc.rate_weight` | `1.0` | 角速度参考误差权重；需与角度权重和设备响应共同调整。 |
| `mpc.effort_weight` | `0.05` | 速度命令幅值平方权重；严格正值帮助保证优化目标严格凸。 |
| `mpc.slew_weight` | `0.2` | 相邻指令变化的二次惩罚，增大更平滑；不是硬加速度约束。 |
| `mpc.terminal_weight` | `3.0` | 终端跟踪项相对倍率；改善末端偏好，不自动给出稳定性保证。 |
| `mpc.tolerance` | `1e-05` | 对角缩放投影梯度无穷范数门限 rad/s；未收敛拒绝输出。 |

### 概括性的调参顺序

先辨识 response_time_s，确认预测器覆盖时域，再设 horizon/step_s；随后调跟踪与控制权重，最后通过残差和耗时选择 iterations/tolerance。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | 固定参考系目标/预测序列、当前车体/云台状态、安装偏移；反馈时间须有效且与控制时刻相容。，预测器须提供覆盖 horizon·step_s 的同一目标序列。 |
| 输出 | 每轴首步有界速度指令、求解有效性/残差，再形成 AimSolution；不收敛拒绝输出。 |

<div class="equation">x=[相对角,实际角速度]ᵀ，θ̇=ω，ω̇=(u−ω)/response_time_s。</div>
<div class="equation">离散模型 xₖ₊₁=A_d xₖ+B_d uₖ；以角度/角速度跟踪、effort 与 slew 组成有限时域二次目标。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`mpc.response_time_s` 进入 A_d/B_d，改它是在改设备模型；`effort_weight` 和 `slew_weight` 分别约束幅值偏好与变化。`tolerance` 是对角缩放投影梯度残差阈值（rad/s），不同于底盘 MPC 的终止量；参数同名不意味着语义完全相同。

云台 MPC 使用预测器提供的未来目标序列，结合实际角速度响应选择后续指令。它优化执行器动作，不重新拟合整车或符的运动。

## 1. 每轴执行器模型

状态 x=[q,v]ᵀ，q 是相对当前反馈角的角度，v 是实际角速度，输入 u 为设备速度指令。时间常数 τ 描述速度环追随指令的滞后：

<div class="equation">q̇=v，v̇=(u−v)/τ<br>a=exp(−Δt/τ)<br>A=[[1,τ(1−a)],[0,a]]<br>B=[Δt−τ(1−a),1−a]ᵀ<br>xₖ₊₁=Axₖ+Buₖ</div>

这是零阶保持下精确离散化。τ→很小时近似快速速度环，但不能把未辨识的默认值当实际设备响应。yaw/pitch 当前分轴，未建耦合、机械行程与载荷变化模型。

## 2. 未来参考从哪里来

控制器请求当前点和 N 个未来点，预测器按自身整车、前哨或符模型生成位置及速度。控制器只把它们转换为角度与参考角速度；yaw 沿相邻点连续展开。

MPC 必须检查网格首点对齐、步长、完整覆盖、身份和期限。缺少点时拒绝输出，不拿当前速度在控制器内部临时补出另一套目标模型。

## 3. 目标函数与约束

<div class="equation">J=Σ[wq(qₖ₊₁−qref,ₖ₊₁)²+wv(vₖ₊₁−vref,ₖ₊₁)²<br>　　+wu uₖ²+ws(uₖ−uₖ₋₁)²]<br>subject to |uₖ|≤u_max</div>

终端跟踪权重额外放大；u₋₁ 为上次首步指令。正 effort 权重保证当前二次目标严格凸。slew 权重软惩罚变化，不等于硬角加速度限制。

## 4. 求解与失败策略

预计算代价矩阵 → 移位上一控制序列热启动 → 盒约束坐标下降 → 用对角缩放投影梯度无穷范数检查收敛 → 仅执行首步。

未在迭代预算内达到容差或出现异常时，当前云台后端返回无效零速并清历史；底盘 MPC 的可行近似解策略不同。初始化、目标/会话改变及长间隔也清热启动。

## 5. 时间常数与周期例子

τ=0.04 s 时，阶跃速度响应在 0.04 s 左右达到约 63.2% 的目标变化；这是辨识时间常数的直观方法。默认 step=0.01 s、N=20，预测 0.2 s；配置 step 要匹配名义频率，实际调用节奏仍须测量。

当前按图像输入帧调用，不是独立定时电机控制线程。帧率变化大时，离散模型与实际执行时间失配，不能只调权重解决。

## 6. 验证方法

先对合成一阶对象验证离散响应及小规模 QP，再比较首点相同、未来相反的参考：MPC 应改变动作，而只读取首点的 PID 不应因后续点变化而改变。测未收敛、缺点、乱序、过期、限速及目标切换；实机再辨识 τ 并验收跟随误差。

## 公式与代码逐项对应

下表将云台 MPC 的时域参考展开、一阶速度环 ZOH 离散化、二次规划构建与盒约束坐标下降求解逐项映射到源码实现：

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 未来时域请求与连续参考展开：<br>\(\psi_k^{\text{rel}}=\psi_{k-1}+\operatorname{rem}(\psi_k-\psi_{k-1},2\pi)-\psi_{\text{fb}}\) | 请求 `horizon + 1` 点、步长 `step_s` | `src/auto_aim/autoaim_common/solver/controller_product.cpp` | `GimbalController::predictionRequest`, `predictiveReferences` | 逐点校验严格时间步长且未越过 `target.valid_until_ns`；禁止在控制层自造轨迹，缺失即失败回无效 |
| 一阶速度环精确离散化：<br>\(A=\begin{bmatrix}1&\tau(1-a)\\0&a\end{bmatrix}\)，\(B=\begin{bmatrix}\Delta t-\tau(1-a)\\1-a\end{bmatrix}\) | \(a=e^{-\Delta t/\tau}\)；\(\Delta t\) 为 `step_s`，\(\tau\) 为 `response_time_s` | `src/auto_aim/gimbal/mpc_controller.cpp` | `MpcController::MpcController`, `transition_`, `angles_`, `rates_`, `free_angles_`, `free_rates_` | 构造时递推填充 \(N\times N\) 控制灵敏度矩阵 `angles_`、`rates_` 及零输入自由响应向量 `free_angles_`、`free_rates_` |
| 严格凸 Hessian 预计算：<br>\(H=w_q A_u^T W A_u + w_v V_u^T W V_u + w_u I + w_s D^T D\) | \(W=\operatorname{diag}(1,\dots,1,w_{\text{term}})\)；\(D\) 为一阶差分阵 | `src/auto_aim/gimbal/mpc_controller.cpp` | `MpcController::MpcController`, `hessian_`, `weights`, `difference` | `effort_weight > 0` 保证 `hessian_` 严格正定；`slew_weight` 通过 `difference` 矩阵软惩罚相邻控制跳变 |
| 梯度常数项与热启动裁剪：<br>\(g_0=w_q A_u^T e_q + w_v V_u^T e_v - w_s [u_{-1},0,\dots]^T\) | \(u_{-1}\) 为 `previous_rate_`；`warm_` 为上步移位控制序列 | `src/auto_aim/gimbal/mpc_controller.cpp` | `MpcController::step`, `gradient_constant`, `controls`, `warm_` | 将 `warm_` 裁剪至 `[-max_rate_rps, max_rate_rps]` 作为初值，计算初始梯度 `hessian_ * controls + gradient_constant` |
| 盒约束坐标下降与增量梯度：<br>\(u_k \leftarrow \operatorname{clamp}(u_k - \frac{g_k}{H_{kk}}, \pm u_{\max})\) | 每次更新单坐标后增量更新 `gradient` | `src/auto_aim/gimbal/mpc_controller.cpp` | `MpcController::step` 内坐标循环 | 最多迭代 `options_.iterations` 轮，逐坐标解析最小化不破坏盒约束 |
| 投影梯度 KKT 判定与失败重置：<br>\(\max_k \lvert u_k - \operatorname{clamp}(u_k - g_k/H_{kk}, \pm u_{\max})\rvert \le \text{tol}\) | `result.residual` 为对角缩放投影梯度无穷范数 | `src/auto_aim/gimbal/mpc_controller.cpp` | `MpcController::step`, `MpcResult`, `reset` | 未收敛或非有限时调用 `reset()` 返回 `valid = false`（接入层 `fail()` 清历史输出无效解）；收敛则输出 `controls[0]` 并左移 `warm_` |

## 仓库实现与配置

- [src/auto_aim/gimbal/mpc_controller.cpp](../../../src/auto_aim/gimbal/mpc_controller.cpp)
- [src/auto_aim/autoaim_common/solver/controller_product.cpp](../../../src/auto_aim/autoaim_common/solver/controller_product.cpp)
- [assets/docs/guides/GIMBAL_CONTROL.md](../../../assets/docs/guides/GIMBAL_CONTROL.md)

选择 `algorithms.gimbal: gimbal_mpc`，配置见 [gimbal_mpc/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml)。输出 `kVelocity`，没有弹道和发射控制。

返回[算法目录](../learning/ALGORITHMS.md)。
