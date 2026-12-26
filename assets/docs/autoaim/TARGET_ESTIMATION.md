# 目标状态估计：关联、滤波与运动模型

> **模块职责概要：** 单帧 PnP 仅提供含像素噪声的瞬时装甲板位姿，缺乏速度信息且无法处理小陀螺换面与短时遮挡。状态估计模块通过数据关联、运动学建模与贝叶斯滤波，在连续多帧中恢复目标三维运动状态（位置、速度、自转角速度与几何参数），并按需输出有限预测窗口（通常 \(0.1\)–\(0.5\,\text{s}\)）内的未来轨迹。

## 本模块的输入、输出与数学边界

输入世界系三维量测与同步观察者状态，输出 `TargetState`（图像时刻估计）与按需采样的 `TargetPrediction`（未来序列）。仓库按目标物理特性提供四类模型：**恒速模型（6 维）**、**整车 EKF（11 维）**、**前哨站 EKF（7 维）**、**大小符圆周相位模型**——不同模型的状态向量维度和含义不同，绝不可混用。

标准扩展卡尔曼滤波（EKF）的预测与修正递推为：

$$
\begin{aligned}
\mathbf x^- &= f(\mathbf x,\Delta t), & \mathbf P^- &= \mathbf F\mathbf P\mathbf F^\mathsf T + \mathbf Q,\\
\mathbf r &= \mathbf z - h(\mathbf x^-), & \mathbf S &= \mathbf H\mathbf P^-\mathbf H^\mathsf T + \mathbf R,\\
\mathbf K &= \mathbf P^-\mathbf H^\mathsf T\mathbf S^{-1}, & d^2 &= \mathbf r^\mathsf T\mathbf S^{-1}\mathbf r,\\
\mathbf x^+ &= \mathbf x^- + \mathbf K\mathbf r, & \mathbf P^+ &= (\mathbf I-\mathbf K\mathbf H)\mathbf P^-(\mathbf I-\mathbf K\mathbf H)^\mathsf T + \mathbf K\mathbf R\mathbf K^\mathsf T.
\end{aligned}
$$

其中角度创新（残差 \(\mathbf r\) 的角度分量）必须先 wrap 到 \([-\pi,\pi)\)。`TargetPredictionRequest` 请求时刻 \(t_k = t_{\mathrm{start}} + k\cdot\Delta t_{\mathrm{step}}\) 的共 `count` 个样本；预测有效期永远锚定在**最后一次真实有效观测**，超过期限则截断，控制器不得用线性外推伪造缺失样本。完整接口约束见[模块输入输出总表](../architecture/MODULE_CONTRACTS.md)。

## 1. 从最简单的“恒速模型”看懂卡尔曼滤波

先看一维直线运动：状态 \(\mathbf x=[p,v]^\mathsf T\)，只观测位置 \(\mathbf H=[1,0]\)，经过 \(\Delta t\) 后的状态转移矩阵为 \(\mathbf F=\begin{bmatrix}1&\Delta t\\0&1\end{bmatrix}\)：

$$
\begin{aligned}
\text{预测：}\quad &\mathbf x^- = \mathbf F\mathbf x,\qquad \mathbf P^- = \mathbf F\mathbf P\mathbf F^\mathsf T + \mathbf Q,\\
\text{创新：}\quad &\mathbf r = \mathbf z - \mathbf H\mathbf x^-,\qquad \mathbf S = \mathbf H\mathbf P^-\mathbf H^\mathsf T + \mathbf R,\\
\text{修正：}\quad &\mathbf K = \mathbf P^-\mathbf H^\mathsf T\mathbf S^{-1},\qquad \mathbf x^+ = \mathbf x^- + \mathbf K\mathbf r.
\end{aligned}
$$

> **卡尔曼增益的统计意义：** 增益 \(\mathbf K = \mathbf P^-\mathbf H^\mathsf T(\mathbf H\mathbf P^-\mathbf H^\mathsf T + \mathbf R)^{-1}\) 是在最小均方误差准则下对先验预测与当前量测的最优协方差加权。过程噪声 \(\mathbf Q\) 增大（对应更高机动不确定度）或量测噪声 \(\mathbf R\) 减小（对应更高传感器精度）时，增益增大、估计更偏向新观测；反之则更依赖动力学预测以抑制测量噪声。

连续白噪声加速度模型（加速度谱密度为 \(q\)）对应的一维离散过程噪声为：

$$
\mathbf Q = q\begin{bmatrix}\frac{\Delta t^3}{3} & \frac{\Delta t^2}{2}\\\frac{\Delta t^2}{2} & \Delta t\end{bmatrix}.
$$

这与“每个周期抽一个恒定加速度”的离散噪声模型在 \(\Delta t\) 次幂和物理单位上都不同，调参时切勿混用。

## 2. 旋转目标为什么要建 11 维整车模型？

> **单板恒速模型的失效机理：** 当敌方以小陀螺模式高速自旋时，四块装甲板交替进入视野。若采用单板恒速模型跟踪“当前可见板”，在相邻装甲板切换瞬间，观测位置将发生与车身直径同量级（数十厘米）的阶跃跳变，从而引入虚假高加速度与速度脉冲，导致云台剧烈超调。

**整车模型的破局思路：** 不再把四块装甲板当成四个孤立目标，而是把它们统一建模成**“一个在平移的车心 + 绕车心匀速旋转的十字骨架”**。本仓库 11 维状态顺序定义为：

$$
\mathbf x = [c_x,\ v_x,\ c_y,\ v_y,\ z_A,\ v_z,\ \theta,\ \omega,\ r_A,\ r_B,\ \Delta h]^\mathsf T.
$$

- \((c_x, c_y, z_A)\) 和 \((v_x, v_y, v_z)\)：车心水平位置、A 组板高度以及三轴平移速度；
- \((\theta, \omega)\)：0 号板指向车心的内向法向相位角及车体自转角速度；
- \((r_A, r_B, \Delta h)\)：对向两组装甲板各自到车心的半径（很多步兵前后板与左右板半径不同、高度也有高差 \(\Delta h\)）。

编号为 \(i\in\{0,1,2,3\}\) 的装甲板，其相位 \(\theta_i = \theta + i\frac{\pi}{2}\)，半径在偶面取 \(r_A\)、奇面取 \(r_B\)，于是它对应的观测方程为：

$$
h_i(\mathbf x) = \begin{bmatrix}c_x - r_i\cos\theta_i\\ c_y - r_i\sin\theta_i\\ z_A + (i\bmod 2)\Delta h\\ \theta_i\end{bmatrix}.
$$

因为 \(\theta_i\) 是从装甲板指向车心的内向法向，所以车心往回退一个半径（用减号）正好落在装甲板中心。换面时，只是观测方程从 \(h_i\) 切成了 \(h_{i+1}\)，车心、转速和半径依然平滑连续！

而且**单块装甲板的瞬时线速度并不等于车心速度**，还叠加了旋转切向速度：

$$
v_{x,\mathrm{plate}} = v_x + r_i\omega\sin\theta_i,\qquad
v_{y,\mathrm{plate}} = v_y - r_i\omega\cos\theta_i.
$$

所以预测未来某块板在哪时，必须**按旋转模型推进车心和相位 \(\theta(t+\tau)=\theta+\omega\tau\) 再重建几何**，绝不能拿当前瞬时板速度画直线外推（直线外推会把绕圆周转的板甩飞到切线外面去）。

## 3. EKF 怎么把非线性观测拉直，以及“单板不可观”陷阱

整车观测方程里带有 \(\cos\theta_i\) 和 \(\sin\theta_i\)，是非线性的。EKF 在当前预测点处求一阶偏导（雅可比矩阵 \(\mathbf H=\partial h/\partial\mathbf x\)）：

$$
\frac{\partial p_x}{\partial\theta} = r_i\sin\theta_i,\qquad
\frac{\partial p_y}{\partial\theta} = -r_i\cos\theta_i,\qquad
\frac{\partial p_x}{\partial r_i} = -\cos\theta_i,\qquad
\frac{\partial p_y}{\partial r_i} = -\sin\theta_i.
$$

这几项偏导把“相位误差、半径误差”和“装甲板位置误差”耦合起来，让单帧板位姿观测能够按交叉协方差同时修正车心、相位和半径。

> **为什么一直看静止单板时不能宣称“整车几何已收敛”？**
> 只要敌人静止不动、你只看到正面一块板，那么“车心往后退 5 cm + 半径加大 5 cm”产生的这块板的位置完全一模一样！算法分不清谁对谁错。因此本仓库会分别统计 A/B 两组面的**真实观测次数**以及半径/高差的标准差，只有满足几何就绪门限才算真正摸清整车尺寸；模型推理出来的背面遮挡板绝不计入真实观测次数。

## 4. 数据关联与异常值剔除

画面里同时出现多块装甲板时，怎么判断新检测属于哪辆车、哪一面？系统按三道闸门筛选：

1. **硬属性筛查**：颜色、类别与物理距离范围先筛一遍；
2. **几何硬门限**：位置距离与相位差（整车相位门限必须小于 \(\pi/2\)，防止和相邻 90° 的面串门）；
3. **马氏距离门限 \(d^2 = \mathbf r^\mathsf T\mathbf S^{-1}\mathbf r\)**：按当前不确定度归一化后的“意外程度”——不确定度大时容许稍大偏差，已经锁稳时对跳变高度警惕。

另外，一次预测序列必须锁定同一个面编号，不能在预测时域中途突然切面造成云台参考角度跳变；短暂丢失目标时只做预测，绝不能把自己的预测结果回灌成新观测去“骗”滤波器。

## 5. 前哨站与能量机关的专用运动模型

不同赛场目标的物理结构差异极大，用对应几何先验能把追踪稳度提一个量级：

| 目标类型 | 物理假设 | 模型核心公式与特点 |
|---|---|---|
| **前哨站** | 车心固定、半径已知、3 块板相隔 \(120^\circ\)（\(2\pi/3\)） | 5 维 EKF；已知半径大幅提升稳健性，但半径标定误差不会自动进入协方差 |
| **小符** | 固定三维圆平面、近似恒速旋转 | 线性相位 \(\theta(t)=a+bt\)；处理击打换叶与跨 \(2\pi\) 解缠 |
| **大符** | 固定三维圆平面、转速按正弦周期变化 | 积分正弦相位 \(\theta(t)=c+bt+C\cos(\omega t)+D\sin(\omega t)\) |

大符相位对时间求导即得瞬时角速度：

$$
\dot\theta(t) = b - C\omega\sin(\omega t) + D\omega\cos(\omega t).
$$

注意这里的 \(\omega\) 是**转速波动的调制频率**，不是能量机关的恒定旋转角速度。代码通过候选频率网格搜索配合稳健最小二乘（IRLS）在线拟合，不把某赛季的经验常数写死。圆平面上任意时刻目标点由正交基 \(\mathbf e_1,\mathbf e_2\) 重建：

$$
\mathbf p(t) = \mathbf c_0 + r\bigl(\mathbf e_1\cos\theta(t) + \mathbf e_2\sin\theta(t)\bigr).
$$

## 6. 预测接口与可选雷达辅助保持

`TargetState` 是图像曝光时刻的状态估计，`TargetPrediction` 是按控制器请求网格生成的只读未来序列：PID 读取当前控制时刻首点，MPC 和弹道拦截读取覆盖整个预测/飞行时域的序列。预测绝不推进内部滤波历史，也不刷新观测有效期。

视觉短时丢失时，`constant_velocity` 产品支持选用同参考系的雷达动态航迹做速度伪量测辅助保持，但会明确置 `lidar_assisted=true`，**不更新最后视觉观测时刻，不把雷达聚类中心当装甲板位置，也绝不用于授权发射**（详见[恒速卡尔曼](../autoaim-algorithms/CONSTANT_VELOCITY.md)）。

下一章：[云台控制：视线、执行器与拦截边界](AIM_CONTROL.md)。

## 逐个算法深入阅读

- [恒速卡尔曼：位置、速度与短期预测](../autoaim-algorithms/CONSTANT_VELOCITY.md)：原型 `constant_velocity`（含雷达辅助说明）。
- [整车 EKF：双半径四装甲板模型](../autoaim-algorithms/VEHICLE_EKF.md)：产品 `vehicle_ekf`。
- [前哨站 EKF：固定中心三板旋转](../autoaim-algorithms/OUTPOST_EKF.md)：产品 `outpost`。
- [小符预测：三维圆平面与线性相位](../autoaim-algorithms/RUNE_SMALL.md)：产品 `rune_small`。
- [大符预测：积分正弦相位与频率搜索](../autoaim-algorithms/RUNE_LARGE.md)：产品 `rune_large`。
