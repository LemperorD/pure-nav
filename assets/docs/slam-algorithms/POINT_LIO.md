# Point-LIO：逐点时序与惯性融合

> **实现状态：已接入 24 维 input-state 内核。** 先读[定位算法总览](../navigation/LOCALIZATION.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

Point-LIO 的学习重点是：雷达一帧并非同一时刻采样，估计可以沿点的采样时间推进。高带宽来自处理与更新的组织方式，不能仅把发布线程频率调高。

## 在完整导航链路中的位置

本算法处于“\(\mathcal Z_k\) → \(\hat{\mathbf x}_k\)”的定位环节。接入层再恢复底盘状态 \(\mathcal S_k\)，生成 \(\mathcal P_k^W\) 与扫描原点，供后续环境更新；滤波状态本身不是通行地图。

共同坐标、变量和输入输出见[导航数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。本篇推导中的局部变量仅在相应算法范围内使用。

## 1. 未知量与观测是什么

用 R、p、v 表示 IMU 在世界系的旋转、位置和速度，b_g/b_a 表示偏置，g 表示重力；外参描述雷达到 IMU 的刚性变换。本文先用这些物理量解释共同运动学，不把简化符号表当作完整 24 维内存布局。

IMU 提供角速度与比力，雷达提供 pᵢᴸ 和采样时刻 tᵢ。原生桥接读取 Point-LIO 的状态定义与传播/Jacobian 方程，采用 input-state 路径；论文与上游还包含其他状态及 IMU 处理设计。


$$
\begin{aligned}
\mathbf p_{k,i}^W&=\mathbf R_{WI}(t_{k,i})(\mathbf R_{IL}\mathbf p_{k,i}^L+\mathbf t_{IL})+\mathbf p_{WI}(t_{k,i}),\\
r_{k,i}&=\mathbf n_i^\mathsf T(\mathbf p_{k,i}^W-\mathbf a_i^W).
\end{aligned}
$$


\(\mathbf a_i^W\)、\(\mathbf n_i\) 是局部地图平面上的点与单位法向，\(r_{k,i}\) 为米制点面残差。外参错误、时间错配、假平面都会进入残差，滤波器未必能区分它们与真正运动。

### 原生状态的具体组成

`state_input` 的局部自由度按 [p, R, R_IL, t_IL, v, b_g, b_a, g] 共八个三维块排列，因此为 24 维误差状态；旋转块实际用 SO(3) 保存，不能解释成 24 个彼此无约束的普通标量。状态中有外参块不等于原生产品已开放在线外参估计。


$$
\begin{aligned}
\dot{\mathbf p}&=\mathbf v,\qquad \dot{\mathbf R}=\mathbf R[\boldsymbol\omega_m-\mathbf b_g]_\times,\\
\dot{\mathbf v}&=\mathbf R(\mathbf a_m-\mathbf b_a)+\mathbf g,\\
\frac{\partial\dot{\mathbf v}}{\partial\delta\boldsymbol\theta}&=-\mathbf R[\mathbf a_m-\mathbf b_a]_\times,\qquad
\frac{\partial\dot{\mathbf v}}{\partial\mathbf b_a}=-\mathbf R.
\end{aligned}
$$


[a]× 是叉乘矩阵，满足 [a]×b=a×b。最后两项解释姿态与加速度偏置为何能影响速度预测，也说明重力与姿态初值错误会被积分成位置漂移。

## 2. 为什么更新必须尊重逐点时间

传统“所有点贴扫描末时刻”会把扫描期间运动误差写进地图。点级方法按时间传播状态并利用几何约束修正；本仓库把**相同逐点时间的点分组**，按不同时间组推进传播与观测，不保证每个输入点都触发一次对外状态发布。

在局部误差状态 δx 中，r≈r₀+Hδx。滤波把残差与先验协方差组合，修正姿态、位置等耦合量；姿态更新在流形上完成，不能直接把旋转矩阵元素当普通状态相加。

## 3. 一次扫描的计算流程

1. 校验扫描身份、点时间范围和 IMU 覆盖，初始化重力、状态及外参。
2. 沿采样时序用惯性信息传播，建立运动补偿和状态预测。
3. 查询邻域，检查邻域是否能可靠拟合平面，构造残差/Jacobian。
4. 在有效几何证据下更新滤波，按统一地图策略融合点。
5. 导出状态及当前帧配准扫描，保留真实雷达原点、扫描身份与健康状态。

## 4. 一个时间误差的例子

机器人以 1 rad/s 旋转，10 m 处的点错配 10 ms，横向误差量级约为 10×1×0.01=0.10 m。这不是距离传感器本身的噪声，而是时序误差；调大点面量测噪声只能弱化影响，无法修好同步。

## 5. 参数与失败条件

逐点时间是否可靠优先于迭代次数；匹配半径过小会失配，过大可能关联错误表面；平面判定太松会接受角点/薄物体；地图体素过大损失细节，过小增加查询成本。

静止数据难以充分识别所有偏置与外参；长走廊、稀疏场景和快速振动仍可能退化。原生产品**没有接入上游 30 维 output-state、饱和 IMU 模型和在线外参估计**，不能照搬论文的极端运动保证与输出频率。

## 6. 怎样验证

记录点时间分布、IMU 最大间隔、有效匹配数、点面残差和状态。分别测试静止、原地转动与平移，再故意注入时间偏移；用相同输入与共享地图策略比较三个原生产品。

## 仓库实现与配置

- [src/navigation/slam/Point-LIO/include/state_types.h](../../../src/navigation/slam/Point-LIO/include/state_types.h)
- [src/navigation/nav_common/slam/backends/pointlio](../../../src/navigation/nav_common/slam/backends/pointlio)
- [src/navigation/nav_common/slam/README.md](../../../src/navigation/nav_common/slam/README.md)

选择 `algorithms.slam: pointlio`，实际参数见 [config/slam/pointlio.yaml](../../../config/slam/pointlio.yaml)。三种原生产品统一使用项目的体素去重地图、PCL KD-tree 和点面残差，初始化猜测由配置给定；安装先验只提供局部匹配，不是全局重定位。定位降级时不得用旧状态续期。

## 论文与进一步阅读

- [D. He et al., Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry (2023)](https://doi.org/10.1002/aisy.202200459)：原始算法论文；先读状态设计与时间组织，再读实验。
- [Point-LIO 作者预印本](https://github.com/hku-mars/Point-LIO/files/10989136/Point-LIO_preprint.pdf)：作者公开版本。
- [Point-LIO 本地 PDF](../research/papers/point-lio.pdf)：离线阅读。
- [Kalman Filters on Differentiable Manifolds](https://arxiv.org/abs/2102.03804)：理解 IKFoM 的流形滤波背景。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
