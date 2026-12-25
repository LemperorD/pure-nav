# 云台控制：视线、执行器与拦截边界

> **一句话看懂这一层在干什么：** 前面已经猜出了目标未来每一毫秒在哪，这一层负责把“三维坐标点”变成云台听得懂的动作——要么直接算一个目标角度发给电控位置环（`gimbal` / `gimbal_ballistic`），要么结合云台电机自己的惯性滞后算出角速度指令发给电控速度环（`gimbal_pid` / `gimbal_mpc`）。

## 本模块的输入、输出与数学边界

输入目标状态/预测序列、当前车体位姿、云台角度与角速度反馈以及安装偏移。先将目标位置变换到底盘/云台基准系并扣除转轴偏移 \(\mathbf d_B = \mathbf R_{BW}(\mathbf p_{\mathrm{target}}^W - \mathbf p_{\mathrm{base}}^W) - \mathbf o_B\)，输出 `AimSolution`（含 `yaw/pitch`、角速度、`control_mode`、`track_id`、`flight_time_s`、`fire_authorized` 与有效期限）。

$$
\begin{aligned}
\rho &= \sqrt{d_x^2 + d_y^2}, & \psi &= \operatorname{atan2}(d_y, d_x), & \theta &= \operatorname{atan2}(d_z, \rho),\\
\dot\psi &= \frac{d_x v_y - d_y v_x}{\rho^2}, & \dot\rho &= \frac{d_x v_x + d_y v_y}{\rho}, & \dot\theta &= \frac{\rho v_z - d_z \dot\rho}{\rho^2 + d_z^2}.
\end{aligned}
$$

- **工作模式分工**：`gimbal` 与 `gimbal_ballistic` 输出**位置模式**，`gimbal_pid` 与 `gimbal_mpc` 输出**速度模式**；设备驱动必须按 `control_mode` 解析字段，绝不能把速度值当角度执行。
- **弹道边界**：`gimbal_ballistic` 求解无空气阻力恒定重力拦截方程 \(F(T)=0\) 的最小低弧根，输出拦截方向、飞行时间和 `fire_authorized` 建议位；它不直接扣扳机、不含空气阻力与目标突加速，PID/MPC 速度环目前仍做几何跟随。

详细实现见 [几何云台](../autoaim-algorithms/GEOMETRIC_GIMBAL.md)、[云台 PID](../autoaim-algorithms/GIMBAL_PID.md)、[云台 MPC](../autoaim-algorithms/GIMBAL_MPC.md)、[弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md) 与[模块输入输出总表](../architecture/MODULE_CONTRACTS.md)。

## 1. 从三维相对位置求视线角与前馈角速度

取基准系 \(x\) 向前、\(y\) 向左、\(z\) 向上（几何仰角向上为正），目标相对云台中心的位置为 \([x,y,z]^\mathsf T\)、相对速度为 \([\dot x,\dot y,\dot z]^\mathsf T\)，则期望视线角与角速度前馈由球坐标微分直接给出：

$$
\begin{aligned}
\rho &= \sqrt{x^2+y^2}, & \psi_{\mathrm{ref}} &= \operatorname{atan2}(y,x), & \theta_{\mathrm{ref}} &= \operatorname{atan2}(z,\rho),\\
\dot\psi_{\mathrm{ref}} &= \frac{x\dot y - y\dot x}{\rho^2}, & \dot\rho &= \frac{x\dot x + y\dot y}{\rho}, & \dot\theta_{\mathrm{ref}} &= \frac{\rho\dot z - z\dot\rho}{\rho^2+z^2}.
\end{aligned}
$$

> **两个常见几何陷阱：**
> 1. **头顶奇异区（\(\rho \approx 0\)）**：目标几乎在云台正上方时，水平距离 \(\rho\) 趋近于 0，公式分母 \(\rho^2\) 会把微小抖动放大成无穷大 yaw 角速度，代码必须保护并拒绝硬除；
> 2. **轴向与零位**：相机光学系（\(y\) 向下）绝不能直接代进这套公式；实际机械 pitch 抬头是正是负，必须以实车电机编码器正方向为准。另外当前短时窗内近似视底盘位姿固定，尚未补偿飞行时间内的底盘未来运动。

## 2. 云台 PID：为什么“前馈 + 反馈”比纯反馈跟得紧？

纯靠角度误差乘 \(k_p\) 去追移动目标，云台永远会落后目标一小段（因为误差为零时输出速度就为零了）。加入**目标几何角速度前馈 \(\dot q_{\mathrm{ref}}\)** 后，即使此刻已经完全对准目标，云台也会自动按目标移动速度同步匀速转下去，反馈项只需专心消除微小扰动和滞后：

$$
\begin{aligned}
u &= \dot q_{\mathrm{ref}} + k_p\,e + I + k_d\,(\dot q_{\mathrm{ref}} - \dot q_{\mathrm{fb}}),\\
I &\leftarrow I + k_i\,e\,\Delta t.
\end{aligned}
$$

- **yaw 走最短路径**：yaw 误差先经周期环绕（wrap）到 \([-\pi,\pi)\)，防止从 \(+179^\circ\) 转到 \(-179^\circ\) 时傻傻绕一整圈；pitch 是非周期轴，直接相减。
- **微分用速度反馈**：直接拿角度误差差分会剧烈放大传感器噪点，所以微分项写成“参考角速度 − 实测角速度”，既平滑又有明确阻尼物理意义。
- **状态重置**：积分限幅抗饱和；切换目标、会话、参考系或输入失效时立刻清零积分。

## 3. 云台 MPC：把电机滞后建进未来 0.2 秒的盘算里

电机不是理想的“发 \(3\text{ rad/s}\) 就零毫秒变成 \(3\text{ rad/s}\)”，速度环总有响应滞后。云台 MPC 对 yaw/pitch 分轴建模，状态为 \(\mathbf x=[q,v]^\mathsf T\)（相对角、实际角速度），输入 \(u\) 是发给速度环的目标角速度，用一阶惯性时间常数 \(\tau\) 描述滞后：

$$
\begin{aligned}
\dot q &= v,\qquad \dot v = \frac{u - v}{\tau},\\
a &= e^{-\Delta t/\tau},\\
v_{k+1} &= a\,v_k + (1-a)\,u_k,\\
q_{k+1} &= q_k + \tau(1-a)\,v_k + \bigl(\Delta t - \tau(1-a)\bigr)\,u_k.
\end{aligned}
$$

> **怎么直观理解时间常数 \(\tau\)，又怎么在实车上测出来？**
> 给云台发一个速度阶跃指令（比如从 \(0\) 突然给到 \(2\text{ rad/s}\)），从发指令到实际角速度爬到目标值 **63.2%**（约 \(1.26\text{ rad/s}\)）所花的时间，就是 \(\tau\)！上面离散公式是零阶保持下的精确解。默认 \(\tau=0.04\text{ s}\) 只是初始配置，上实车必须先测阶跃响应再填。

在预测时域 \(N\) 步内（默认 \(20\times 0.01\text{ s}=0.2\text{ s}\)），MPC 求解带角速度限幅的凸二次规划（盒约束 QP）：

$$
\begin{aligned}
\min_{\{u_k\}} J &= \sum_{k=0}^{N-1}\left[w_q(q_{k+1}-q_{\mathrm{ref},k+1})^2 + w_v(v_{k+1}-v_{\mathrm{ref},k+1})^2 + w_u u_k^2 + w_s(u_k-u_{k-1})^2\right] + J_{\mathrm{term}},\\
\text{满足}\quad &|u_k| \le u_{\max}.
\end{aligned}
$$

代码用热启动坐标下降求解，只执行第一步 \(u_0\)；如果未在容差内收敛或出现数值异常，严格返回无效零速。注意：目标未来序列完全来自预测器，MPC 只管优化执行器动作；同时当前进程按图像帧触发调用，帧率剧烈波动时会与固定离散步长 \(\Delta t\) 失配。

## 4. 弹道拦截：把飞行时间、目标移动和重力下坠一起解出来

> **为什么不能只算“当前距离 ÷ 弹速”就完事？**
> 子弹飞过去需要时间 \(T\)，但在这 \(T\) 秒里，**敌人又往前跑了一段，目标距离变了，导致所需飞行时间 \(T\) 也变了**；同时重力还会把子弹往下拽 \(\frac{1}{2}gT^2\)，抬高枪口又会改变水平分速度。因此飞行时间 \(T\) 和发射方向 \(\mathbf d\) 是相互耦合的。

在无空气阻力、恒定重力模型下，弹丸从枪口 \(\mathbf p_{\mathrm{muzzle}}\) 以初速 \(v_0\)、单位方向 \(\mathbf d\) 射出后，要在发射延迟 \(t_l\) 加飞行时间 \(T\) 时恰好与目标相遇：

$$
\begin{aligned}
\mathbf p_{\mathrm{projectile}}(T) &= \mathbf p_{\mathrm{muzzle}} + v_0 T\,\mathbf d + \frac{1}{2}\mathbf g\,T^2,\\
\mathbf p_{\mathrm{projectile}}(T) &= \mathbf p_{\mathrm{target}}(t_{\mathrm{fire}} + T).
\end{aligned}
$$

移项并对 \(\|\mathbf d\|=1\) 取模，就把三维拦截问题化成了一个漂亮的一维求根方程：

$$
F(T) = \left\|\mathbf p_{\mathrm{target}}(t_l+T) - \mathbf p_{\mathrm{muzzle}} - \frac{1}{2}\mathbf g\,T^2\right\|^2 - (v_0 T)^2 = 0.
$$

`gimbal_ballistic` 数值搜索该方程的**最小低弧根** \(T\)（高弧抛物线飞太久不适合实战），再反解出拦截方向 `yaw/pitch`。注意重力向量必须按当前底盘姿态转到 base 系（上坡时重力不沿底盘 \(-z\)），且预测窗口必须覆盖 \(t_l + T\)，超期绝不外推。

**发射许可位 `fire_authorized` 只是安全建议，不是扳机命令**——它要求目标观测新鲜、云台反馈新鲜、预测覆盖命中时刻、非雷达辅助保持（`lidar_assisted=false`）且外推后的云台角误差在 `fire_tolerance_rad` 以内，五条同时满足才置真。

## 5. 当前验证边界与实车必做项

单元测试已覆盖静/动目标闭环、跨 ±π 环绕、限速、独立抛体公式回代（误差 \(<10^{-6}\text{ m}\)）以及各类过期/异常拒绝。但实车上仍需独立完成：速度环时间常数 \(\tau\) 辨识、弹丸初速与枪口偏移标定、发射总延迟测量、机械零位/限位核对与实弹验收。

继续阅读：[云台接入与调试](../guides/GIMBAL_CONTROL.md) · [建模验证](../learning/VALIDATION.md) · [自瞄 API 参考](../reference/AUTO_AIM_API.md)。

## 逐个算法深入阅读

- [几何云台解算：三维位置到视线角度](../autoaim-algorithms/GEOMETRIC_GIMBAL.md)：位置模式 `gimbal`。
- [云台 PID：角速度前馈与反馈阻尼](../autoaim-algorithms/GIMBAL_PID.md)：速度模式 `gimbal_pid`。
- [云台 MPC：一阶速度环与盒约束 QP](../autoaim-algorithms/GIMBAL_MPC.md)：速度模式 `gimbal_mpc`。
- [弹道云台：拦截时间、发射方向与发射许可](../autoaim-algorithms/GIMBAL_BALLISTIC.md)：位置模式 `gimbal_ballistic`。
