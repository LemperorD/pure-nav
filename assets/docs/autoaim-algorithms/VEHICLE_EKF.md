# 整车 EKF：双半径四装甲板模型

> **实现状态：已接入 vehicle_ekf 产品。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

整车模型把可见装甲板视为同一车体几何的局部观测。这样换面时可以继续估计车心和相位，而不是把装甲板位置跳变误当巨大平移速度。

## 1. 状态、先验与物理假设

<div class="equation">x=[cx,vx,cy,vy,zA,vz,θ,ω,rA,rB,Δh]ᵀ</div>

cx/cy 是水平车心，zA 是 A 组板高；θ 为面 0 指向车心的内向法向相位，ω 为旋转角速度；rA/rB 是对向两组半径，Δh 是 B−A 高差。目标假设直立，四面法向相隔 π/2，面号在一次 track_id 内固定而非裁判系统编号。

只看到一块板时，初始化车心 c=p+r n 需要半径先验。当前初始化保留车心与半径、相位之间的交叉协方差，避免把一个不确定假设伪装成已知几何。

## 2. 运动方程与过程噪声

cx、cy、zA 分别按当前速度传播，θ←θ+ωΔt；半径与高差用小随机游走。位置-速度块采用连续白噪声加速度离散 Q，几何随机游走方差按时间增长。

<div class="equation">F[p,v]=[[1,Δt],[0,1]]<br>Q[p,v]=σa²[[Δt³/3,Δt²/2],[Δt²/2,Δt]]<br>Q_geometry=σg²Δt</div>

这些是短时统计假设；车体突然变速、侧倾或尺寸先验错误会造成模型失配。把几何过程噪声设大不能替代正确物理模型。

## 3. 非线性观测与雅可比

面 i 的相位 φᵢ=θ+iπ/2，半径由奇偶组选择，高度奇面加 Δh：

<div class="equation">hᵢ(x)=[cx−rᵢcosφᵢ, cy−rᵢsinφᵢ, zA+(i mod 2)Δh, φᵢ]ᵀ<br>∂px/∂θ=rᵢsinφᵢ，∂py/∂θ=−rᵢcosφᵢ<br>∂px/∂rᵢ=−cosφᵢ，∂py/∂rᵢ=−sinφᵢ</div>

量测为 PnP 变换后的 [px,py,pz,yaw]，角度创新需要 wrap。H=∂h/∂x 把相位与半径误差传播到量测，EKF 在当前预测附近线性化后修正。

## 4. 关联、门控与更新

先检查颜色/类别及物理范围，再比较候选面的位置、角度与马氏创新 d²=rᵀS⁻¹r。相位门限必须避免任意邻面互换。通过关联后更新对应真实面观测计数与状态；未见面仅由模型生成，不作为新量测回灌。

一条预测序列固定被选面，逐点传播车心和相位再重建几何。板速度为 [vx+rωsinφ,vy−rωcosφ,vz]，因此当前板速度直线外推不等于整车非线性预测。

## 5. 可观测性与几何就绪

静止单板常只约束 c−rn，车心与半径难以独立确定。看到多组面或有足够旋转激励后信息才改善。当前分别检查每组真实量测次数、半径/高差标准差和就绪标志；总帧数多不能替代几何观测充分。

例如 θ=0、板位置 x=2.0 m、半径先验 0.25 m，则车心初值 2.25 m；真实半径若为 0.30 m，单次板观测无法自己确认车心误差。

## 6. 参数与验收

先校准尺寸、相机与 PnP，再调位置/角度噪声和关联门限，最后调运动扰动与几何就绪阈值。统计车心/板位置、相位、半径误差、面关联、协方差与未来预测；专测遮挡、换面、停止、反转与长时单面。

本模型是仓库自有建模，引用通用 EKF/PnP 理论，不把它归因于某篇未核实的战队方案。

## 仓库实现与配置

- [src/auto_aim/predictor/vehicle_ekf.cpp](../../../src/auto_aim/predictor/vehicle_ekf.cpp)
- [src/auto_aim/autoaim_common/tracker/vehicle_product.cpp](../../../src/auto_aim/autoaim_common/tracker/vehicle_product.cpp)
- [src/core/data/autoaim_ds.hpp](../../../src/core/data/autoaim_ds.hpp)

选择 `algorithms.predictor: vehicle_ekf`，参数见 [vehicle_ekf/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml)。要求四关键点检测合同。

## 论文与进一步阅读

- [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)：EKF 的通用理论与推导背景，不是此 11 维车模的原始论文。
- [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)：当前板位姿观测的几何算法来源。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
