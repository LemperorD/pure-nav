# 底盘 MPC：有限时域轨迹跟踪

> **实现状态：已接入 mpc 产品。** 先读[底盘控制算法总览](../navigation/MOTION_CONTROL.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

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


Q 约束跟踪偏好，R 使速度靠近参考，S 抑制突变。代入堆叠模型可得到关于 U 的凸二次目标。平移速度约束为圆盘，不是分别对 vx/vy 限幅，否则对角速度可能超标。

## 普通跟随与小陀螺怎样使用 MPC

普通模式的未来航向来自路径法线，小陀螺模式的未来航向来自持续旋转策略；两者可以共用位置参考与积分器，但预测窗口内的 yaw 和角速度必须与实际模式一致。对恒定自转角速度，一个相位参考示例为：

$$
\psi_j^\star=\psi_0+\Omega_{\mathrm{spin}}j\Delta t,\qquad
\nu_{j,\psi}^\star=\Omega_{\mathrm{spin}}.
$$

若策略只约束角速度、不约束绝对旋转相位，应重新定义航向代价，例如使用角速度跟踪项，而不是让固定 yaw 目标与自转互相竞争。模式变化还需处理热启动、角加速度和联合平移 / 旋转执行约束。

当前后端会插值 `yaw_rate_rps`，但已有字段不等于具备完整小陀螺功能：规划器当前给固定 yaw，相邻姿态按最短角展开，尚无显式模式与持续旋转相位合同，`Arrived` 也会停止。简单将 yaw 权重调成零或加大角速度上限，不能补齐参考生成、模式切换及设备约束。完整需求见[底盘两种模式](../navigation/MOTION_CONTROL.md)。

## 3. 求解与闭环流程

预测参考由轨迹时间插值得到；从上次解移位热启动；沿目标梯度更新 U；每步投影到速度约束；输出首步并保存序列。投影梯度步长根据 Hessian 范数上界设置。

本后端迭代预算用尽可返回有限可行近似解，不承诺达到最优；与云台 MPC 未收敛拒绝输出的策略不同。输入失效和任务切换需要清除热启动。

## 4. 碰撞放在哪里

当前优化中没有直接求解完整地形非凸约束，而是对预测轨迹与命令期限内扫掠足迹做独立复核。若预测碰撞，返回无效零速。不能把“预测检查过”说成求解器会自动寻找任何复杂绕障解。

例如未来参考穿过墙，增大位置权重会更想穿墙；真正处理应在规划或适合的约束优化模型中改变参考/可行域。

## 5. 时间尺度与参数

默认 N=20、step=0.05 s，预测长 1 s；控制线程默认 50 Hz，每 0.02 s 重算。执行周期与预测网格可不同，但建模与参考插值须一致。增加 N 提高远期预见也增加计算；slew 权重只软抑制变化，不保证硬加速度边界。

## 6. 验证

先用已知积分器检查常值与斜坡参考，再加入速度饱和、角度环绕、目标切换和地形拒绝。记录跟踪误差、约束违反、迭代预算、长尾求解时间及近似解质量；有限迭代控制不能直接继承任意 MPC 论文的稳定性结论。

## 仓库实现与配置

- [src/navigation/controller/mpc_controller/mpc.cpp](../../../src/navigation/controller/mpc_controller/mpc.cpp)
- [src/navigation/controller/mpc_controller/README.md](../../../src/navigation/controller/mpc_controller/README.md)
- [src/navigation/nav_common/controller/README.md](../../../src/navigation/nav_common/controller/README.md)

选择 `algorithms.controller: mpc`，参数见 [mpc/config.yaml](../../../src/navigation/nav_common/controller/backends/mpc/config.yaml)。使用原生凸二次优化，不需要 acados。

## 论文与进一步阅读

- [D. Q. Mayne et al., Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)：约束 MPC 的理论背景；递归可行性与稳定性需要额外假设，当前产品未因此宣称满足全部条件。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
