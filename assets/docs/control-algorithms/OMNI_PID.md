# 全向底盘 PID：轨迹误差到车体系速度

> **核心原理概要：** 全向底盘 PID 控制器在世界参考系中计算位置与航向跟踪误差，经比例、抗饱和积分与微分项合成世界系期望速度，再按当前实测底盘航向角 \(\psi\) 经旋转矩阵 \(\mathbf R_z(-\psi)\) 变换至底盘 FLU 坐标系速度指令 \((v_x, v_y, \omega)\) 输出。

## 先读来源：论文与实现关系

- [K. J. Åström & T. Hägglund, The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)：PID 设计与局限的理论背景；当前产品不是论文完整控制系统的复现。

论文链接是在线资源，离线正文仍可阅读；标注“本地 PDF”的链接可直接打开仓库已有文件。理论背景不等于本仓库复现了对应论文的完整系统或结论。

> **实现状态：已接入 omni_pid 产品。** 先读[底盘控制算法总览](../navigation/MOTION_CONTROL.md)，再跟随本页推导。数学符号约定见[建模基础](../learning/MODELING.md)。

## 参数概要：先确定哪些量能调

参数名按随附代码/配置核对。表中的数学符号只用于推导；上游原字段、本仓库适配键和未接入项分开说明，不为追求统一而改名。

### 复用代码原名

[PID 构造/计算代码](../../../src/navigation/controller/pid_controller/src/core/pid.cpp) 使用
`dt,max,min,kp,kd,ki,min_max_sum_error`；成员相应为 `dt_,max_,min_,kp_,kd_,ki_,min_max_sum_error_`。
项目配置 `translation_kp/ki/kd` 与 `rotation_kp/ki/kd` 是适配层分轴命名，分别传入原参数。
当前平移控制先算标量距离误差，再沿目标方向形成世界系速度，不是对 x/y 各运行一个独立 PID。
PID 论文是理论背景，不能将这组工程参数归为论文作者原始软件接口。

当前配置：[ `src/navigation/nav_common/controller/backends/omni_pid/config.yaml` ](../../../src/navigation/nav_common/controller/backends/omni_pid/config.yaml)。下表保留配置键的大小写与层级；默认值是仓库示例，不是跨设备推荐值。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
| --- | --- | --- |
| `version` | `1` | 配置格式版本，不是滤波状态或物理参数。 |
| `algorithm` | `omni_pid` | 工厂选择标识；必须与加载器支持的算法一致。 |
| `frequency_hz` | `50` | 产品期望更新频率 Hz；实际 dt 仍来自时间戳/调用周期，提高此值不会创造新观测。 |
| `validity_s` | `0.1` | 输出有效时长 s；应小于系统可容忍的失联延迟，不是模型预测精度保证。 |
| `max_cell_age_s` | `1.0` | 地形单格证据最大年龄 s；调大可减少拒绝，但会允许更旧的障碍信息。 |
| `lookahead_m` | `0.3` | 跟踪目标的前视距离 m；大值平滑但可能切角，小值对局部噪声更敏感。 |
| `position_tolerance_m` | `0.1` | 终点位置误差容差 m；不能小于定位噪声导致反复调整。 |
| `translation_kp` | `1.0` | 平移 PID 比例增益；速度/位置量纲为 s⁻¹。 |
| `translation_ki` | `0.0` | 平移积分增益，速度命令场景单位 s⁻²。 |
| `translation_kd` | `0.05` | 平移微分增益，在位置误差到速度命令模型中为无量纲。 |
| `rotation_kp` | `2.0` | 航向 PID 比例增益；(rad/s)/rad=s⁻¹。 |
| `rotation_ki` | `0.0` | 航向积分增益，速度命令场景单位 s⁻²。 |
| `rotation_kd` | `0.1` | 航向微分增益，在角度误差到角速度命令模型中为无量纲。 |

### 概括性的调参顺序

先确认轴向、单位和限速，令 ki=kd=0 调 kp，再加 kd 抑制振荡，最后仅用少量 ki 抵消持续偏差；测试停启和饱和恢复。

## 输入输出的数学合同

| 边界 | 数据与语义 |
| --- | --- |
| 输入 | `ControlInput`：T_WB、带时间轨迹、now_ns/dt_s、地形与车辆速度/通行能力。 |
| 输出 | `ChassisCommand`：车体系 (vx,vy,0) m/s、yaw_rate_rps rad/s、状态与期限；失败返回无效零速。 |

<div class="equation">e=set_point−pv；integral←clip(integral+e·dt,±min_max_sum_error)；u=clip(kp·e+ki·integral+kd·(e−pre_error)/dt,min,max)。</div>

坐标变换、时间与失效语义详见[模块输入输出与数学模型](../architecture/MODULE_CONTRACTS.md)。下文在这些输入输出前提下解释算法，不能把无效数据当作零误差。

### 参数怎样进入计算

上游 PID 构造参数顺序为 `dt,max,min,kp,kd,ki,min_max_sum_error`，不是常见的 kp,ki,kd 顺序。项目 `translation_*` 和 `rotation_*` 分别传入相应控制器；前视距离决定误差输入，积分限幅决定长期误差累积范围。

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

当前 PID 产品在普通模式下跟踪路径左法线，进入目标位置容差后对齐任务航向。小陀螺模式直接向底盘发送经过角速度限幅和变化率限制的自转指令。切换时重置旋转 PID，保留平移 PID 的历史。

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

## 公式与代码逐项对应

下表将全向底盘 PID 跟踪的误差构建、离散抗饱和 PID 律、旋转坐标系转换及运行期安全约束对应到具体 C++ 代码。

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 轨迹前视选取与到达判定：\(i_{\mathrm{near}}=\arg\min_i\lVert p_i-p\rVert^2\)，推进至 \(\lVert p_{\mathrm{target},xy}-p_{xy}\rVert\ge\mathrm{lookahead\_m}\)，\(\Delta_{xy}=p_{\mathrm{target},xy}-p_{xy}\) | \(p\) 为当前世界系位置；\(d_{\mathrm{goal}}=\lVert p_{\mathrm{goal},xy}-p_{xy}\rVert\) | [factory.cpp](../../../src/navigation/nav_common/controller/factory.cpp) | `Controller::control`、`velocityInterval` | 仅 `kTrackTrajectory` 模式使用前视点与平移 PID；`kTimedVelocity` 直接按纳秒时间窗读取 `waypoints[interval->index].linear_velocity`；到达容差 `distance <= tolerance` 或 `kArrived` 时停止平移。 |
| 标量平移 PID 与世界系速度合成：\(v^W_{xy}=\frac{\Delta_{xy}}{\lVert\Delta_{xy}\rVert}\min\big(v_{\max},\,\mathrm{PID}(\min(d_{\mathrm{goal}},\lVert\Delta_{xy}\rVert),0,\Delta t)\big)\) | \(v_{\max}\) 为 `robot.max_speed_mps`；\(\Delta t\) 为 `in.dt_s` | [tracking.cpp](../../../src/navigation/controller/pid_controller/tracking.cpp)、[tracking.hpp](../../../src/navigation/controller/pid_controller/tracking.hpp) | `pid::Tracking::linear`、`Tracking::translation_` | 不是对世界系 x/y 独立跑两路 PID；`translation_` 构造限幅 `[0, 1e6]` 输出非负标量速率，方向由 \(\Delta_{xy}/\lVert\Delta_{xy}\rVert\) 给出；\(\lVert\Delta_{xy}\rVert\le 10^{-9}\) 时返回零向量。 |
| 航向角参考与误差：\(\psi^\star=\operatorname{atan2}(\Delta y_i,\Delta x_i)+\pi/2\)（普通跟随），\(e_\psi=\operatorname{remainder}(\psi^\star-\psi,2\pi)\) | \(\psi\) 为当前实测 yaw；小陀螺取限幅自转角速度 `spin_rate` | [factory.cpp](../../../src/navigation/nav_common/controller/factory.cpp)、[tracking.cpp](../../../src/navigation/controller/pid_controller/tracking.cpp) | `pathNormalHeadings`、`Controller::control`、`pid::Tracking::yawRate` | 普通模式接近终点（`at_goal`）切回终点朝向 `yaw(destination)`；`rotation_` 上下限 `[-1e6, 1e6]`；小陀螺模式不走 `yawRate`；切换航向模式仅调 `resetHeading()` 保留平移历史。 |
| 离散 PID 核心律与抗饱和：\(e_k=\mathrm{set\_point}-\mathrm{pv}\)，\(I_k=\operatorname{clip}(I_{k-1}+e_k\Delta t,\pm I_{\max})\)，\(u_k=\operatorname{clip}(k_p e_k+k_i I_k+k_d\frac{e_k-e_{k-1}}{\Delta t},u_{\min},u_{\max})\) | \(I_{\max}\) 为 `min_max_sum_error_`；\(u_{\min},u_{\max}\) 为 `min_,max_` | [pid.cpp](../../../src/navigation/controller/pid_controller/src/core/pid.cpp)、[pid.hpp](../../../src/navigation/controller/pid_controller/include/pb_omni_pid_pursuit_controller/core/pid.hpp) | `pb_omni_pid_pursuit_controller::PID`、`PID::calculate`、`PID::reset` | 构造参数顺序为 `(dt, max, min, kp, kd, ki, min_max_sum_error)`，默认积分限幅 `1.0`；跟踪时调用 3 参数 `calculate(..., dt_s)` 使用实际周期；`dt <= 0` 或非有限值抛异常。 |
| 世界系到车体系旋转变换：\(\begin{bmatrix}v_x^B\\v_y^B\end{bmatrix}=\begin{bmatrix}\cos\psi&\sin\psi\\-\sin\psi&\cos\psi\end{bmatrix}\begin{bmatrix}v_x^W\\v_y^W\end{bmatrix}\)，\(v_z^B=0\) | \(\psi=\mathrm{yaw}(T_{WB})\) 为当周期车体航向 | [factory.cpp](../../../src/navigation/nav_common/controller/factory.cpp) | `Controller::control` | 正常跟踪与脱困恢复分支均在输出前按当前实测 `heading` 完成到车体 FLU 系的旋转。 |
| 角加速度限幅、地形复核与状态复位：\(\lvert\omega-\omega_{\mathrm{prev}}\rvert\le 4\Delta t\)，\(\lvert\omega\rvert\le\omega_{\max}\) | \(4\ \mathrm{rad/s}^2\) 为 `kYawAccelerationRps2`；\(h=\max(\Delta t,\mathrm{validity\_s},0.3)\) | [factory.cpp](../../../src/navigation/nav_common/controller/factory.cpp) | `Controller::limitedYawRate`、`TerrainGuard::point`、`TerrainGuard::segment` | 对轨迹全段、当前点到前视点、以及寿命扫掠段 `pose.position + world * horizon` 做地形检测；任一校验失败、存在调用间隙或碰撞风险均调 `invalid()` 清空 PID 历史并输出零速无效指令。 |

## 仓库实现与配置

- [src/navigation/controller/pid_controller/src/core/pid.cpp](../../../src/navigation/controller/pid_controller/src/core/pid.cpp)
- [src/navigation/nav_common/controller/README.md](../../../src/navigation/nav_common/controller/README.md)

选择 `algorithms.controller: omni_pid`，参数见 [omni_pid/config.yaml](../../../src/navigation/nav_common/controller/backends/omni_pid/config.yaml)。控制线程独立于规划周期。

返回[算法目录](../learning/ALGORITHMS.md)。
