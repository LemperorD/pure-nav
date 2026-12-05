# 全向底盘 PID：轨迹误差到车体系速度

> **实现状态：已接入 omni_pid 产品。** 先读[底盘控制算法总览](../navigation/MOTION_CONTROL.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

全向底盘可以独立控制平面平移与航向。PID 根据参考误差纠偏，控制输出的物理意义取决于设备接受位置、速度还是力矩；当前产品输出速度。

## 在完整导航链路中的位置

本算法处于“\(\mathcal S(t_n),\mathcal R_k,\mathcal T_k,\boldsymbol\rho\) → \(\mathbf u_n^B\)”的控制环节。地图系反馈 / 优化速度必须变换成底盘系再执行；角速度保持 rad/s，设备端还负责速度内环与期限检查。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 先明确误差与控制量

位置参考 p_ref 与位姿估计在同一世界参考系，平面误差 e=p_ref−p，航向误差选最短角；速度命令在输出前变换到车体系。


$$
\begin{aligned}
e_{\psi,n}&=\operatorname{atan2}(\sin(\psi_n^\star-\psi_n),\cos(\psi_n^\star-\psi_n)),\\
\mathbf I_n&=\mathbf I_{n-1}+\mathbf e_n\Delta t_n,\\
\mathbf D_n&=\frac{\mathbf e_n-\mathbf e_{n-1}}{\Delta t_n},\\
\boldsymbol\nu_n^{\mathrm{fb}}&=\mathbf K_p\mathbf e_n+\mathbf K_i\mathbf I_n+\mathbf K_d\mathbf D_n.
\end{aligned}
$$


这是离散 PID 核心的基本表达；产品还负责轨迹目标选择、限速与有效性检查。世界系 x/y 与车体系前/侧速度不是同一个向量，必须使用正确姿态旋转。

## 普通跟随与小陀螺怎样使用 PID

平移位置环可以共用；变化的是旋转参考与旋转环。普通模式按路径法线生成 \(\psi^\star=\theta_{\mathrm{path}}\pm\pi/2\)，小陀螺则由 \(\Omega_{\mathrm{spin}}\) 生成连续相位，或明确切换到角速度模式。完整定义见[哨兵底盘的两种策略](../navigation/MOTION_CONTROL.md)。

若选择相位跟踪，模型可写为：

$$
\omega_n^{\mathrm{cmd}}=\Omega_{\mathrm{spin}}(t_n)
+k_{p\psi}e_{\psi,n}+k_{i\psi}I_{\psi,n}+k_{d\psi}D_{\psi,n}.
$$

这里的航向误差针对连续自转参考，不是原先的固定朝向。若只要求角速度跟踪，则应取消旧航向误差目标，由速度执行合同保证自转；两种方式不能无说明混用。无论哪种策略，平移输出都要用当前实际 yaw 每周期旋转到 B 系。

**当前 PID 产品尚未接入以上模式切换与自转前馈。** 它使用轨迹点 yaw 的角度误差产生 wz，不直接读取 `yaw_rate_rps` 作为小陀螺前馈。仅在设备端叠加恒定 wz 会与旧航向环冲突，并使预测运动和实际执行不一致；需要同时修改参考合同、旋转控制、状态重置和到达行为。

## 2. 三项分别提供什么

P 大通常响应快，但延迟和惯性下易振荡；I 抵消持续偏差，但饱和或不可达时会累积；D 利用误差变化增加阻尼，同时放大测量噪声和采样抖动。控制模型若假设设备内环准确执行速度，实际设备速度响应也必须先验证。

角度用 rad 时增益单位不能沿用 degree 配置。Δt 必须来自实际调度，不能把名义频率倒数用于任意抖动的实际间隔。

## 3. 当前产品的计算过程

1. 校验定位、地形、任务关联、轨迹时序和车体能力。
2. 根据轨迹与前视设置选取近期跟踪参考，处理到达状态。
3. 更新平移及旋转 PID，将速度转为车体系并限制幅值。
4. 复核当前足迹与短时预测运动；生成不超过输入有效期的命令。
5. 初始化、任务切换或输入拒绝时清除 PID 历史。

## 4. 例子与局限

若平面误差 0.2 m、kp=1 s⁻¹、其余项为零，比例速度贡献为 0.2 m/s；不是立刻移动到目标。若目标被墙隔开，积分只会增加饱和，不能代替重新规划。

现有地形检查采用保守外接圆包围方形与最严格坡角。窄道被拒绝可能来自碰撞模型，而非 PID 增益不够。PID 没有未来多步优化，也没有轮胎或电机动力学状态。

## 5. 参数整定与验证

先以低速、I=0 检查符号与坐标，再调整 P，观察超调后加入适量 D；持续偏差的根因明确后再考虑 I。记录位置/航向误差、输出饱和、实际 Δt、设备速度误差及地形拒绝原因。

## 仓库实现与配置

- [src/navigation/controller/omni_pid/src/core/pid.cpp](../../../src/navigation/controller/omni_pid/src/core/pid.cpp)
- [src/navigation/nav_common/controller/README.md](../../../src/navigation/nav_common/controller/README.md)

选择 `algorithms.controller: omni_pid`，参数见 [omni_pid/config.yaml](../../../src/navigation/nav_common/controller/backends/omni_pid/config.yaml)。控制线程独立于规划周期。

## 论文与进一步阅读

- [K. J. Åström & T. Hägglund, The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)：PID 设计与局限的理论背景；当前产品不是论文完整控制系统的复现。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
