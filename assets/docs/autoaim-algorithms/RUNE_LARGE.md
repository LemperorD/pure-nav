# 大符预测：积分正弦相位与频率搜索

> **实现状态：已接入 rune_large 产品，真实回放仍需验收。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

大符使用变化角速度模型。直接对噪声角度做差分再拟合速度会放大噪声，因此当前实现直接拟合积分后的连续相位。

## 1. 从角速度到相位

若角速度有常值与周期分量，积分后可写为：

<div class="equation">θ(t)=c+bτ+C cos(ωτ)+D sin(ωτ)，τ=t−t₀<br>θ̇(t)=b−Cωsin(ωτ)+Dωcos(ωτ)<br>速度调制幅值 = ω√(C²+D²)</div>

ω 是调制频率，b 是平均角速度，二者不能混用。C/D 表达幅值与相位组合，可避免直接同时优化幅值和相位产生的部分非线性耦合。

## 2. 固定频率后为什么容易求解

给定 ω，设计矩阵每行 [1,τᵢ,cos(ωτᵢ),sin(ωτᵢ)] 对 β=[c,b,C,D] 线性。于是可以外层搜索 ω，内层求加权最小二乘：

<div class="equation">β*(ω)=argminβ ‖W(A(ω)β−θ)‖²<br>ω*=在合法候选中选择残差较小且满足物理门限者</div>

当前使用候选网格，不是声称实现了所有可分离最小二乘优化理论。拟合通过 QR 检查秩，并做少量 Huber IRLS 降权。

## 3. 当前流程

先处理三维圆平面与按 2π/5 换叶解缠；维护滚动相位窗口；样本数及时间跨度不足时只用线性阶段；满足条件后扫描频率网格，拟合并检查 RMS、秩与最大速度。

内核当前频率网格用 48 个区间、含端点 49 个候选；保存窗口端点并在密集内部删样，避免高帧率下样本上限导致时间跨度永远不足。参数与实现可演进，应按源码核对。

## 4. 可辨识性与错误就绪

短时间内正弦曲线很像直线，多组频率都可能拟合同一小段。低残差不足以证明正确频率，必须有足够时间跨度和运动激励。把 `min_span_s` 一味调小会更早输出，但未来误差可能更大。

例如拟合窗口不到一个明显弯曲区间，b 与周期项可以相互抵消；继续外推时它们迅速分离。应评价预测误差随 τ 变化，而非只看当前拟合 RMS。

## 5. 输出与验收边界

把 θ(t)、θ̇(t) 代入固定圆平面，生成位置和切向速度。预测序列固定被选扇叶，不在未来网格中换叶；窗口读取不能更新真实观测年龄。

频率和尺寸必须按实际目标核对。当前真实大符回放尚未达到持续拟合就绪，不能宣称完成实战预测。先测合成数据的已知频率恢复，再分开验收检测、解缠、平面几何和未来误差。

## 仓库实现与配置

- [src/auto_aim/predictor/rune_motion.cpp](../../../src/auto_aim/predictor/rune_motion.cpp)
- [src/auto_aim/autoaim_common/tracker/special_product.cpp](../../../src/auto_aim/autoaim_common/tracker/special_product.cpp)

配置见 [rune_large/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml)，重点是窗口、跨度、频率范围、残差与最大速度。

## 论文与进一步阅读

- [G. H. Golub & V. Pereyra, The Differentiation of Pseudo-Inverses and Nonlinear Least Squares Problems Whose Variables Separate (1973)](https://doi.org/10.1137/0710036)：可分离非线性最小二乘的理论背景；本文网格搜索与 IRLS 是当前实现策略。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
