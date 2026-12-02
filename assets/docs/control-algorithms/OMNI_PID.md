# 全向底盘 PID：轨迹误差到车体系速度

> **实现状态：已接入 omni_pid 产品。** 先读[底盘控制算法总览](../navigation/MOTION_CONTROL.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

全向底盘可以独立控制平面平移与航向。PID 根据参考误差纠偏，控制输出的物理意义取决于设备接受位置、速度还是力矩；当前产品输出速度。

## 1. 先明确误差与控制量

位置参考 p_ref 与位姿估计在同一世界参考系，平面误差 e=p_ref−p，航向误差选最短角；速度命令在输出前变换到车体系。

<div class="equation">eψ=atan2(sin(ψ_ref−ψ),cos(ψ_ref−ψ))<br>Iₖ=Iₖ₋₁+eₖΔt<br>Dₖ=(eₖ−eₖ₋₁)/Δt<br>u=Kp e+Ki I+Kd D</div>

这是离散 PID 核心的基本表达；产品还负责轨迹目标选择、限速与有效性检查。世界系 x/y 与车体系前/侧速度不是同一个向量，必须使用正确姿态旋转。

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
