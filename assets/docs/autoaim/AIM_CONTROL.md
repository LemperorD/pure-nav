# 云台控制：视线、执行器与拦截边界

## 本模块的输入、输出与数学边界

输入目标/预测序列、当前车体与云台反馈和安装偏移。令 d_B=R_BW(p_target,W−p_base,W)−offset_B，
输出 `AimSolution` 的 yaw/pitch、角速度、control_mode、track_id、
flight_time_s、fire_authorized 和有效期限。

<div class="equation">ρ=√(d_x²+d_y²)，yaw=atan2(d_y,d_x)，pitch=atan2(d_z,ρ)<br>yaw_dot=(d_x·v_y−d_y·v_x)/ρ²<br>pitch_dot=(ρ·v_z−d_z·ρ_dot)/(ρ²+d_z²)</div>

速度公式用于解释角速度前馈，须先正确计算相对速度并处理观察者运动；ρ≈0 时几何奇异，不能硬除。
几何产品输出位置模式；PID/MPC 输出速度模式，设备按 control_mode 解释字段。
当前 `gimbal_ballistic` 进一步求解无阻力拦截：用目标预测样本和重力项
`F(T)=0` 求最小低弧飞行时间，输出拦截方向、飞行时间和 `fire_authorized`
建议位；它仍不控制扳机，也不包含空气阻力、目标突加速或 PID/MPC 的
速度环弹道跟踪。
详见 [几何云台](../autoaim-algorithms/GEOMETRIC_GIMBAL.md)、[PID](../autoaim-algorithms/GIMBAL_PID.md)、
[MPC](../autoaim-algorithms/GIMBAL_MPC.md)、[弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md)。

统一符号、模块上下游与失效条件见[模块输入输出总表](../architecture/MODULE_CONTRACTS.md)。

云台控制把目标预测转换成角度参考，再利用反馈驱动执行器。必须区分几何参考、设备位置环指令与设备速度环指令。

## 1. 从相对位置求视线

先把目标变换到底盘/云台安装参考系，并扣除安装平移。教学中取 x 前、y 左、z 上，以几何仰角向上为正：

<div class="equation">ρ = √(x²+y²)<br>yaw_ref = atan2(y,x)<br>elevation_ref = atan2(z,ρ)</div>

几何仰角到实际 pitch 指令还需核对旋转顺序、机械零位与符号。相机 y 向下的坐标不能直接代入这个式子。目标接近旋转轴时方向导数可能退化，需要拒绝或另行处理。

若相对位置速度为 [ẋ,ẏ,ż]：

<div class="equation">yaẇ_ref = (xẏ−yẋ)/ρ²<br>ρ̇ = (xẋ+yẏ)/ρ<br>elevatioṅ_ref = (ρż−zρ̇)/(ρ²+z²)</div>

完整相对速度需要目标与观察者平移、旋转及杆臂贡献。当前云台产品在短时窗内视底盘位姿固定，没有底盘未来运动补偿。不要把这个工程近似当作完整移动射击模型。

## 2. PID 的反馈与前馈

当前 yaw/pitch 分轴速度控制，参考角速度来自目标模型的几何导数：

<div class="equation">u = rate_ref + kp · angle_error + integral<br>　　+ kd · (rate_ref − rate_feedback)<br>integral ← integral + ki · angle_error · Δt</div>

yaw 使用最短周期误差，pitch 用非周期误差。微分项使用速度反馈而非直接差分阶跃角误差。积分限幅与输出饱和处理抑制累积；任务、会话、参考系变化与输入无效需要重置。

`gimbal` 只输出位置模式几何参考；`gimbal_pid` 输出设备角速度指令。下游若把速度模式仍当作位置模式执行，算法公式正确也不会得到预期闭环。

## 3. MPC 的执行器模型

当前云台 MPC 每轴采用角度 q、实际角速度 v，输入 u 为设备速度环指令。一阶速度响应时间常数为 τ：

<div class="equation">q̇ = v，v̇ = (u−v)/τ<br>a = exp(−Δt/τ)<br>vₖ₊₁ = a vₖ + (1−a)uₖ<br>qₖ₊₁ = qₖ + τ(1−a)vₖ + [Δt−τ(1−a)]uₖ</div>

这是零阶保持下的精确离散化。τ 应通过实机阶跃响应辨识；过慢/过快的假设会改变预测和控制效果。当前默认 τ=0.04 s 只是初始配置，不代表已标定本车。

<div class="equation">J = Σ[ wq(qₖ₊₁−qref,ₖ₊₁)² + wv(vₖ₊₁−vref,ₖ₊₁)²<br>　　+ wu uₖ² + ws(uₖ−uₖ₋₁)² ] + 终端加权<br>subject to |uₖ| ≤ max_rate</div>

当前盒约束 QP 用坐标下降求解，热启动复用上次序列。未按容差收敛或数值异常返回无效零速。输入变化是软惩罚，不保证硬加速度限幅；机械行程和轴间动力学耦合未加入。

目标未来参考来自预测器。控制器只做几何变换，不重建整车/符运动。当前进程仍按输入帧调用云台解算，配置频率不会创建独立控制线程；实际调用节奏需与离散模型匹配。

## 4. 时延预测与弹道拦截

几何跟随先把目标从观测时刻预测到控制时刻。弹道拦截进一步求解发射后飞行时间 T 与相遇位置。一个无阻力模型为：

<div class="equation">p_projectile(T) = p_muzzle + v₀ d · T + ½g T²<br>p_projectile(T) = p_target(t_fire + T)</div>

d 是发射方向单位向量，v₀ 为相应参考系中的初速。当前 `gimbal_ballistic` 使用
发射延迟、枪口附加偏移、目标预测样本和 base 系重力向量求解该方程的低弧根；
飞行时间和拦截方向因此相互耦合。模型不包含空气阻力、移动底盘未来运动、
枪口随动或初速随发射状态变化，仍需要实车标定。

预测窗口必须覆盖发射延迟和可能的飞行时间；不能越过数据有效期任意外推。
发射许可要求云台反馈、目标观测年龄、预测覆盖、命中时刻和反馈角误差同时
满足条件，并且拒绝 `lidar_assisted=true` 的视觉丢失保持状态，但
`fire_authorized=true` 仍不是命中保证，也不是扳机命令。

## 5. 当前验证边界

现有测试覆盖静止与移动目标闭环、角度环绕、限速、反馈、预测时域与输入拒绝；
弹道测试用独立抛体公式回代拦截点，并检查发射许可对目标年龄、反馈年龄、
对准误差、预测覆盖和丢失状态的拒绝。实机仍需辨识速度环、初速、枪口偏移
与发射延迟，检查零位和符号、验收机械边界与跟随误差。

继续读[云台配置与实现](../guides/GIMBAL_CONTROL.md)和[建模验证](../learning/VALIDATION.md)，最后再查 [API](../reference/AUTO_AIM_API.md)。

## 逐个算法深入阅读

- [几何云台解算：三维位置到视线角度](../autoaim-algorithms/GEOMETRIC_GIMBAL.md)：已接入 gimbal 位置模式。
- [云台 PID：角速度前馈与反馈阻尼](../autoaim-algorithms/GIMBAL_PID.md)：已接入 gimbal_pid 速度模式。
- [云台 MPC：一阶速度环与盒约束 QP](../autoaim-algorithms/GIMBAL_MPC.md)：已接入 gimbal_mpc 速度模式。
- [弹道云台：拦截时间、发射方向与发射许可](../autoaim-algorithms/GIMBAL_BALLISTIC.md)：已接入 gimbal_ballistic 位置模式。

每篇独立说明数学模型、计算步骤、参数、验证与论文引用关系。也可从[完整算法目录](../learning/ALGORITHMS.md)选择。
