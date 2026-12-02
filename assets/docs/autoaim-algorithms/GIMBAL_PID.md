# 云台 PID：角速度前馈与反馈阻尼

> **实现状态：已接入 gimbal_pid 速度模式。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

与几何位置参考相比，云台 PID 显式读取角度及角速度反馈，输出给设备速度环。目标模型产生参考，PID 不重新估计目标未来轨迹。

## 1. 角度与角速度参考

当前目标位置/速度先变换为相对几何；视线求导可得 yaw 参考角速度：

<div class="equation">yaẇ_ref=(xẏ−yẋ)/(x²+y²)<br>ρ̇=(xẋ+yẏ)/ρ<br>pitcḣ_ref=(ρż−zρ̇)/(ρ²+z²)</div>

推导依赖相对位置/速度处于同一坐标系；完整移动观察者还涉及底盘平移与旋转。当前产品短时固定底盘位姿，不能把这个近似当作完整相对运动补偿。

## 2. 控制律

<div class="equation">e=angle_ref−angle_feedback（yaw 取最短角）<br>u=rate_ref+kp·e+I+kd(rate_ref−rate_feedback)<br>I←I+ki·e·Δt</div>

速度前馈表达目标视线已经在怎样转；P 提供角度纠偏；速度差 D 提供阻尼，避免对角度阶跃直接差分的冲击；I 补偿持续偏差。

## 3. 时间对齐与饱和处理

反馈角度用反馈角速度短时对齐控制时刻，原始反馈年龄仍受限制。实际调用间隔参与积分，首次或重置用名义周期；重复/倒退控制时间拒绝。

积分有配置限幅；输出达到角速度上限时，仅允许积分朝解除饱和方向变化。初始化、目标 ID/会话/参考系改变或调用间隔过大都会清历史，防止旧目标积分带入新目标。

## 4. 计算过程与例子

请求预测器当前点 → 校验目标/观察者/反馈与期限 → 算视线和参考速度 → 对齐反馈 → 更新双轴 PID → 限速 → 输出有效期限内速度命令。

若角误差 0.1 rad、kp=2 s⁻¹、参考角速度 0.3 rad/s，忽略 I/D 时命令为 0.5 rad/s；限速后可能更小。若反馈已跟上前馈，角误差可接近零而命令仍非零，这是跟随运动目标所需。

## 5. 参数与验证

先验证设备速度环正方向和响应，再从 I=0 的小幅运动开始调 P/D。速度反馈噪声影响 D，延迟过大时增益越高未必越稳。配置频率不创建独立控制线程，当前进程按输入帧调用解算器。

记录角度误差、角速度误差、饱和时间、反馈年龄、实际周期与积分重置。测试静止/移动参考、yaw 环绕和目标切换。

## 仓库实现与配置

- [src/auto_aim/gimbal/pid_controller.cpp](../../../src/auto_aim/gimbal/pid_controller.cpp)
- [src/auto_aim/autoaim_common/solver/controller_product.cpp](../../../src/auto_aim/autoaim_common/solver/controller_product.cpp)
- [assets/docs/guides/GIMBAL_CONTROL.md](../../../assets/docs/guides/GIMBAL_CONTROL.md)

选择 `algorithms.gimbal: gimbal_pid`，配置见 [gimbal_pid/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml)。设备必须按 `kVelocity` 执行。

## 论文与进一步阅读

- [K. J. Åström & T. Hägglund, The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)：PID 设计背景；本页双轴参考前馈和重置合同以代码为准。
- [S. Hutchinson, G. D. Hager & P. I. Corke, A Tutorial on Visual Servo Control (1996)](https://doi.org/10.1109/70.538972)：视觉参考到执行器闭环的背景。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
