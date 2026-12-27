# 底盘 MPC：有限时域轨迹跟踪

> **一句话看懂：** 底盘 MPC 不只看眼前这一刻的偏差，而是每 20 ms 往前**预演未来 1 秒（20 步）**的轨迹，在速度圆盘上限内用 acados/HPIPM 求解一条兼顾贴线、朝向和平顺度（不猛加减速）的最优速度序列，但**只执行第一步**，下一周期再拿最新定位重算。

## 先读来源：论文与实现关系

- [D. Q. Mayne et al., Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)：约束 MPC 的理论背景；递归可行性与稳定性需要额外假设，当前产品未因此宣称满足全部条件。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 mpc 产品。** 先读[底盘控制算法总览](../navigation/MOTION_CONTROL.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。


当前配置：[ `src/navigation/nav_common/controller/backends/mpc/config.yaml` ](../../../src/navigation/nav_common/controller/backends/mpc/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `mpc` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `50` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `validity_s` | `0.1` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |
| `max_cell_age_s` | `1.0` | 地形单格证据最大年龄 s；调大可减少拒绝，但会允许更旧的障碍信息。 |
| `lookahead_m` | `0.3` | 跟踪目标的前视距离 m；大值平滑但可能切角，小值对局部噪声更敏感。 |
| `position_tolerance_m` | `0.1` | 终点位置误差容差 m；不能小于定位噪声导致反复调整。 |
| `horizon` | `20` | 预测步数 N；总时域 N·step_s，增加会扩大优化规模。 |
| `iterations` | `120` | 求解最大迭代数；增加计算预算，不保证模型正确或任意问题可解。 |
| `step_s` | `0.05` | 预测模型离散步长 s；与真实执行周期可不同，参考采样必须使用相同步长。 |
| `position_weight` | `15` | 位置跟踪二次项权重；与米制误差平方相乘，增大加强位置跟踪。 |
| `heading_weight` | `4` | 航向跟踪二次项权重；与 rad² 误差相乘，不与位置权重直接比较数值。 |
| `velocity_weight` | `0.2` | 参考速度偏差权重；抑制偏离给定速度的解。 |
| `slew_weight` | `0.5` | 相邻指令变化的二次惩罚，增大更平滑；不是硬加速度约束。 |
| `terminal_weight` | `3` | 终端跟踪项相对倍率；改善末端偏好，不自动给出稳定性保证。 |
| `tolerance` | `1e-05` | HPIPM 的 KKT 残差容差上限。实现将求解器容差限制到不超过 10⁻⁸。 |

### 概括性的调参顺序

先用实测速度验证积分器近似，再选 horizon·step_s 覆盖主要跟踪时域，之后调位置/航向/速度权重，最后调变化惩罚与求解预算。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | `ControlInput`：T_WB、带时间轨迹、now_ns/dt_s、地形与车辆速度/通行能力。 |
| 输出 | `ChassisCommand`：车体系 (vx,vy,0) m/s、yaw_rate_rps rad/s、状态与期限；失败返回无效零速。 内核同时输出预测状态序列与残差。 |

<div class="equation">x=[x_W,y_W,ψ]ᵀ∈R³，u=[vx_W,vy_W,ω]ᵀ∈R³；xₖ₊₁=xₖ+step_s·uₖ。</div>
<div class="equation">min Σ‖x−r‖²_Q+‖u−u_ref‖²_R+‖u−u_prev‖²_S；约束 ‖u_xy‖≤vmax, |ω|≤ωmax。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

`position_weight/heading_weight` 构成 Q，`velocity_weight` 构成 R，`slew_weight` 构成 S。`terminal_weight` 放大末端状态项；`tolerance` 约束 KKT 残差容差。当前模型无轮胎动力学，碰撞是优化后的独立复核。

MPC 把“接下来怎样运动”写成有限长度优化，每次只执行首个输入。当前底盘模型是一阶速度运动学，与云台的角速度滞后模型不同。

## 在完整导航链路中的位置

本算法处于“\(\mathcal S(t_n),\mathcal R_k,\mathcal T_k,\boldsymbol\rho\) → \(\mathbf u_n^B\)”的控制环节。地图系反馈 / 优化速度必须变换成底盘系再执行；角速度保持 rad/s，设备端还负责速度内环与期限检查。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 状态、输入与离散模型

与总链路一致，用 \(\mathbf q=[x,y,\psi]^\mathsf T\) 表示地图系平面位姿，\(\boldsymbol\nu=[v_x^W,v_y^W,\omega]^\mathsf T\) 表示优化的地图系速度。它与最终设备输入 \(\mathbf u^B\) 的差别是平移速度的参考系。采用积分器模型：


$$
\mathbf q_{j+1}=\mathbf q_j+\Delta t\boldsymbol\nu_j,\qquad
\mathbf X=\bar{\mathbf A}\mathbf q_0+\bar{\mathbf B}\mathbf U.
$$


将未来 N 步状态堆叠为 \(\mathbf X\)，世界系优化速度序列堆叠为 \(\mathbf U\)。yaw 参考连续展开，避免跨 ±π 的人为跳跃。设备输出再转换到车体系。模型没有轮胎滑移、电机惯性或硬加速度状态。

## 2. 目标函数与约束


$$
\begin{aligned}
J=&\sum_{j=0}^{N-1}\left[
\|\mathbf q_j-\mathbf q_j^\star\|_{\mathbf Q}^2+
\|\boldsymbol\nu_j-\boldsymbol\nu_j^\star\|_{\mathbf R}^2+
\|\boldsymbol\nu_j-\boldsymbol\nu_{j-1}\|_{\mathbf S}^2\right]+J_f,\\
\text{满足}\quad&\sqrt{(v_{x,j}^W)^2+(v_{y,j}^W)^2}\le v_{\max},\qquad|\omega_j|\le\omega_{\max}.
\end{aligned}
$$


Q 约束跟踪偏好，R 使速度靠近参考，S 抑制突变。代入堆叠模型可得到关于 U 的凸二次目标。acados 用速度圆盘内接正 32 边形的线性不等式实施平移约束。各轴方向可达速度上限，方向间最大的保守余量约为 0.49%。

## 普通跟随与小陀螺怎样使用 MPC

普通模式的未来航向来自路径法线，小陀螺模式的未来航向来自持续旋转策略；两者可以共用位置参考与积分器，但预测窗口内的 yaw 和角速度必须与实际模式一致。对恒定自转角速度，一个相位参考示例为：

$$
\psi_j^\star=\psi_0+\Omega_{\mathrm{spin}}j\Delta t,\qquad
\nu_{j,\psi}^\star=\Omega_{\mathrm{spin}}.
$$

若策略只约束角速度、不约束绝对旋转相位，应重新定义航向代价，例如使用角速度跟踪项，而不是让固定 yaw 目标与自转互相竞争。模式切换清除角速度变化项的历史，平移历史继续用于变化代价。角加速度由控制接入层限幅。

当前后端在普通模式下插值路径左法线并连续展开预测航向。小陀螺模式将本周期经过限幅的角速度作为整个预测窗口的旋转输入，从实测 yaw 积分得到预测航向。模式切换清除上一条角速度历史，平移仍按同一套目标和限速求解。接口与到达策略见[底盘两种模式](../navigation/MOTION_CONTROL.md)。

## 3. 求解与闭环流程

预测参考由轨迹时间插值得到。acados 的状态增广为 `[x, y, ψ, vx_prev, vy_prev, ω_prev]`，每步的离散矩阵同时更新位姿和上一次输入。这让相邻命令变化量直接成为阶段二次项。普通模式优化三维速度，小陀螺模式将指定转速纳入状态方程的仿射项，仅优化平移速度。

acados 调用部分凝聚 HPIPM 求解器。仅在成功且输出有限时执行首步，保存该输入供下次的变化代价使用。求解失败或输入非法时清除历史并返回无效零速。输入和动力学的 KKT 残差供离线验证。

## 4. 碰撞放在哪里

当前优化中没有直接求解完整地形非凸约束，而是对预测轨迹与命令期限内扫掠足迹做独立复核。若预测碰撞，返回无效零速。不能把“预测检查过”说成求解器会自动寻找任何复杂绕障解。

例如未来参考穿过墙，增大位置权重会更想穿墙；真正处理应在规划或适合的约束优化模型中改变参考/可行域。

## 5. 时间尺度与参数

默认 N=20、step=0.05 s，预测长 1 s；控制线程默认 50 Hz，每 0.02 s 重算。执行周期与预测网格可不同，但建模与参考插值须一致。增加 N 提高远期预见也增加计算；slew 权重只软抑制变化，不保证硬加速度边界。

## 6. 验证

先用已知积分器检查常值与斜坡参考，再加入速度饱和、角度环绕、目标切换和地形拒绝。记录跟踪误差、约束违反、迭代预算、长尾求解时间及近似解质量；有限迭代控制不能直接继承任意 MPC 论文的稳定性结论。

## 公式与代码逐项对应

下表将底盘线性 MPC 的增广离散模型、参考展开、QP 二次代价构造、速度圆盘线性化约束及 HPIPM 求解与安全复核对应到仓库 C++ 源码。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 增广状态与离散模型：\(s_k=\begin{bmatrix}q_k\\u_{k-1}\end{bmatrix}\in\mathbb R^6\)，\(s_{k+1}=\begin{bmatrix}I_3&0\\0&0\end{bmatrix}s_k+\begin{bmatrix}\Delta t\,I_{3\times m}\\I_{3\times m}\end{bmatrix}u_k+b\) | \(q_k=[x_k,y_k,\psi_k]^\top\)；普通模式 \(m=3\)，小陀螺 \(m=2\) | [mpc.cpp](../../../src/navigation/controller/mpc_controller/mpc.cpp)、[mpc.hpp](../../../src/navigation/controller/mpc_controller/mpc.hpp) | `Solver::Problem`、`Problem::configureModel`、`Problem::solve`、`kStateSize` | 将上一步指令放入状态使相邻变化惩罚变为单步阶段代价；`k = 0` 通过 `lbx = ubx = [initial, previous]` 固定初值；小陀螺固定角速度时用仿射项 `bias = [0, 0, step_s * ω, 0, 0, ω]` 推进航向；按 `fixed_yaw_rate` 分别缓存两套 acados 问题。 |
| 轨迹时间采样与航向展开：\(t_k=t_{\mathrm{elapsed}}+(k+1)\Delta t\)，\(\psi_k^\star=\psi_{k-1}^\star+\operatorname{remainder}(\theta_k-\psi_{k-1}^\star,2\pi)\) | \(\theta_k\) 为插值路径左法线角或终点航向；小陀螺按 \(\omega_{\mathrm{spin}}\Delta t\) 积分 | [factory.cpp](../../../src/navigation/nav_common/controller/factory.cpp) | `Controller::control`、`pathNormalHeadings`、`mpc::Reference` | 按时间而非路点序号采样；普通模式取 `r.velocity.z() = turn / step_s`（`k > 0`）；`kTimedVelocity` 模式下将参考 XY 固定为当前位置 `pose.position`，仅用 MPC 求解航向通道。 |
| 二次代价与交叉项构造：\(Q_{k,0:3}=2\alpha\,\mathrm{diag}(w_p,w_p,w_h)\)，\(Q_{k,3:3+m}=2w_s I\)，\(R=2(w_v+w_s)I\)，\(S_{:,3:3+m}=-2w_s I\) | \(w_p,w_h,w_v,w_s\) 对应四项权重；\(\alpha\) 在终端 `k = horizon` 取 `terminal_weight` | [mpc.cpp](../../../src/navigation/controller/mpc_controller/mpc.cpp) | `Problem::configureModel`、`Problem::solve`、`trackingWeights`、`Options` | 系数 `2` 抵消 acados 标准目标中的 \(\tfrac12\)；线性梯度 `q[k] = -2 * scale * W * reference[k - 1].pose`（`k > 0`）、`r[k] = -2 * velocity_weight * reference[k].velocity`；`Options` 参数构造时校验正值与范围。 |
| 内接 32 边形速度圆盘与角速度盒约束：\(\lvert d_i^\top u_{xy,k}\rvert\le v_{\max}\cos(\pi/32)\)，\(\lvert\omega_k\rvert\le\omega_{\max}\) | \(d_i=(\cos\theta_i,\sin\theta_i)^\top\)，\(\theta_i=\frac{i+0.5}{16}\pi\)（\(i=0,\dots,15\)） | [mpc.cpp](../../../src/navigation/controller/mpc_controller/mpc.cpp) | `kSpeedNormals`、`Problem::configureModel`、`Problem::solve` | 16 对对称半空间构成内接正 32 边形，最坏方向保守余量约 0.49%；平移约束通过 `d_ocp_qp_set_D`/`lg`/`ug` 注入，普通模式角速度通过 `idxbu`/`lbu`/`ubu` 约束。 |
| HPIPM 求解、残差检验与输出夹紧：\(\text{tol}=\min(\mathrm{tolerance},10^{-8})\)，若 \(\lVert u_{xy}\rVert>v_{\max}\) 则按 \(v_{\max}/\lVert u_{xy}\rVert\) 缩放 | 使用 `PARTIAL_CONDENSING_HPIPM` 求解；`Solution::residual` 取 KKT 无穷范数最大值 | [mpc.cpp](../../../src/navigation/controller/mpc_controller/mpc.cpp)、[mpc.hpp](../../../src/navigation/controller/mpc_controller/mpc.hpp) | `Problem::solve`、`Solver::solve`、`Solver::previous_`、`Solution` | 仅在 `ocp_qp_solve == ACADOS_SUCCESS`、残差与全部输入有限时才提交并更新 `previous_ = solution.velocity`；对输出执行径向限速和角速度钳位后前向积分得到 `predicted`，消除微弱数值越界；失败时 `reset()` 清零历史。 |
| 车体系旋转、角加速度限幅与地形后验：\(v^B_{xy}=R_z(-\psi)v^W_{xy}\)，\(\lvert\omega-\omega_{\mathrm{prev}}\rvert\le 4\Delta t\) | \(4\ \mathrm{rad/s}^2\) 为 `kYawAccelerationRps2`；\(h=\max(\Delta t,\mathrm{validity\_s},0.3)\) | [factory.cpp](../../../src/navigation/nav_common/controller/factory.cpp) | `Controller::control`、`Controller::limitedYawRate`、`TerrainGuard::segment` | 求解器不含避障约束，由访问层逐段复核 `solution.predicted` 轨迹及寿命扫掠段 `pose.position + world * horizon`；若预测碰撞、超时或存在间隙则调用 `invalid()` 重置求解器并输出无效零速。 |

## 仓库实现与配置

- [src/navigation/controller/mpc_controller/mpc.cpp](../../../src/navigation/controller/mpc_controller/mpc.cpp)
- [src/navigation/controller/mpc_controller/README.md](../../../src/navigation/controller/mpc_controller/README.md)
- [src/navigation/nav_common/controller/README.md](../../../src/navigation/nav_common/controller/README.md)

选择 `algorithms.controller: mpc`，参数见 [mpc/config.yaml](../../../src/navigation/nav_common/controller/backends/mpc/config.yaml)。构建脚本安装并静态链接仓库第三方依赖中的 acados、HPIPM 和 BLASFEO。

返回[算法目录](../learning/ALGORITHMS.md)。
