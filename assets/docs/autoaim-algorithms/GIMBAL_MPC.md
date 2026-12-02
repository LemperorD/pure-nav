# 云台 MPC：一阶速度环与盒约束 QP

> **实现状态：已接入 gimbal_mpc 速度模式。** 先读[自瞄算法总览](../autoaim/AUTOAIM_OVERVIEW.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

云台 MPC 使用预测器提供的未来目标序列，结合实际角速度响应选择后续指令。它优化执行器动作，不重新拟合整车或符的运动。

## 1. 每轴执行器模型

状态 x=[q,v]ᵀ，q 是相对当前反馈角的角度，v 是实际角速度，输入 u 为设备速度指令。时间常数 τ 描述速度环追随指令的滞后：

<div class="equation">q̇=v，v̇=(u−v)/τ<br>a=exp(−Δt/τ)<br>A=[[1,τ(1−a)],[0,a]]<br>B=[Δt−τ(1−a),1−a]ᵀ<br>xₖ₊₁=Axₖ+Buₖ</div>

这是零阶保持下精确离散化。τ→很小时近似快速速度环，但不能把未辨识的默认值当实际设备响应。yaw/pitch 当前分轴，未建耦合、机械行程与载荷变化模型。

## 2. 未来参考从哪里来

控制器请求当前点和 N 个未来点，预测器按自身整车、前哨或符模型生成位置及速度。控制器只把它们转换为角度与参考角速度；yaw 沿相邻点连续展开。

MPC 必须检查网格首点对齐、步长、完整覆盖、身份和期限。缺少点时拒绝输出，不拿当前速度在控制器内部临时补出另一套目标模型。

## 3. 目标函数与约束

<div class="equation">J=Σ[wq(qₖ₊₁−qref,ₖ₊₁)²+wv(vₖ₊₁−vref,ₖ₊₁)²<br>　　+wu uₖ²+ws(uₖ−uₖ₋₁)²]<br>subject to |uₖ|≤u_max</div>

终端跟踪权重额外放大；u₋₁ 为上次首步指令。正 effort 权重保证当前二次目标严格凸。slew 权重软惩罚变化，不等于硬角加速度限制。

## 4. 求解与失败策略

预计算代价矩阵 → 移位上一控制序列热启动 → 盒约束坐标下降 → 用对角缩放投影梯度无穷范数检查收敛 → 仅执行首步。

未在迭代预算内达到容差或出现异常时，当前云台后端返回无效零速并清历史；底盘 MPC 的可行近似解策略不同。初始化、目标/会话改变及长间隔也清热启动。

## 5. 时间常数与周期例子

τ=0.04 s 时，阶跃速度响应在 0.04 s 左右达到约 63.2% 的目标变化；这是辨识时间常数的直观方法。默认 step=0.01 s、N=20，预测 0.2 s；配置 step 要匹配名义频率，实际调用节奏仍须测量。

当前按图像输入帧调用，不是独立定时电机控制线程。帧率变化大时，离散模型与实际执行时间失配，不能只调权重解决。

## 6. 验证方法

先对合成一阶对象验证离散响应及小规模 QP，再比较首点相同、未来相反的参考：MPC 应改变动作，而只读取首点的 PID 不应因后续点变化而改变。测未收敛、缺点、乱序、过期、限速及目标切换；实机再辨识 τ 并验收跟随误差。

## 仓库实现与配置

- [src/auto_aim/gimbal/mpc_controller.cpp](../../../src/auto_aim/gimbal/mpc_controller.cpp)
- [src/auto_aim/autoaim_common/solver/controller_product.cpp](../../../src/auto_aim/autoaim_common/solver/controller_product.cpp)
- [assets/docs/guides/GIMBAL_CONTROL.md](../../../assets/docs/guides/GIMBAL_CONTROL.md)

选择 `algorithms.gimbal: gimbal_mpc`，配置见 [gimbal_mpc/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml)。输出 `kVelocity`，没有弹道和发射控制。

## 论文与进一步阅读

- [D. Q. Mayne et al., Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)：有限时域约束控制背景；当前有限迭代、未收敛拒绝与模型假设需单独验证。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

返回[算法目录](../learning/ALGORITHMS.md)。
