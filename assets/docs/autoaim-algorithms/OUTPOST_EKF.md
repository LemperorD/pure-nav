# 前哨站 EKF：固定中心三板旋转

> **实现状态：已接入 outpost 产品。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

前哨站模型利用固定中心、已知半径与三块板的结构先验。它减少未知量，但固定半径与固定中心假设错误时也会产生系统误差。

## 1. 状态与观测模型

<div class="equation">x=[cx,cy,z,θ,ω]ᵀ<br>φᵢ=θ+i·2π/3，i=0,1,2<br>hᵢ(x)=[cx−r cosφᵢ,cy−r sinφᵢ,z,φᵢ]ᵀ</div>

r 为配置半径，不是滤波估计状态。旋转法向约定沿用板的内向方向。中心用小过程扰动，θ 按 ωΔt 传播，角速度扰动允许变速。

## 2. 为什么不用整车双半径

三板前哨不需要四面、两组半径与高差状态。正确先验可让有限观测更稳定，但若把四板车观测送入此模型，会强行用错误几何解释数据。工作模式应显式选择。

当前 5×5 状态协方差不含固定半径标定误差，因此输出方差不能被解释成涵盖全部几何误差。半径若误差 δr，即使相位正确也会造成板位置的径向偏差。

## 3. 计算步骤

板四点 PnP → 同时刻观察者变换 → 类别/颜色与候选面关联 → 距离和角度门控 → EKF 预测更新 → 生成三面模型状态 → 在固定被选面上按请求网格预测。

三板相邻相位间隔为 120°，不能沿用四板的 90°换面规则。没有量测时仅在预测期限内外推；反向旋转或停止依赖实际量测更新 ω，不能假定永远以某赛季固定速度旋转。

## 4. 参数与例子

若 ω=2 rad/s，预测 0.1 s 相位前进 0.2 rad；r=0.2765 m 时板沿圆弧位移约 0.0553 m。直接线性位置外推会逐渐偏离圆，长预测应重建相位几何。

`radius_m` 需按实际目标核对；`angular_acceleration_std` 太小会跟不上变速，太大则未来相位抖动；`gate_yaw_rad` 与空间门限共同避免换错面。

## 5. 验收

测试正转、反转、停止、速度阶跃、单面遮挡与长间隔；分别统计中心稳定性、相位误差、面切换与预测板误差。模型生成三块板不表示每块都已被检测。

## 仓库实现与配置

- [src/auto_aim/predictor/outpost.cpp](../../../src/auto_aim/predictor/outpost.cpp)
- [src/auto_aim/autoaim_common/tracker/special_product.cpp](../../../src/auto_aim/autoaim_common/tracker/special_product.cpp)

单路可选择 `outpost`；默认专用目标分发按设备模式选输出，配置见 [outpost/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml)。

## 论文与进一步阅读

- [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)：通用 EKF 方法背景；三板几何是本仓库模型。
- [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)：板位姿观测来源。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
