# 控制建模：轨迹参考到当前底盘命令

> **一句话看懂控制层在干什么：** 规划给的是“接下来 1~2 秒该怎么走”的蓝图，控制负责在**此刻**把蓝图翻译成底盘听得懂的三轴速度指令 \((v_x^B, v_y^B, \omega)\)——而且既要支持车头乖乖顺着路线走的**普通模式**，也要支持一边原地狂转躲子弹、一边照样沿路线前进的**小陀螺模式**。

控制是整条链路的最后一个计算环节。它在 \(t_n\) 读取有效的底盘状态与 \(\mathcal R_k\)，取出当前参考，计算 \(\mathbf u_n^B\)，再由设备执行并反馈。参考、反馈和输出属于不同坐标与时刻，先理清这三者再调 PID 或 MPC。

![普通模式的车头法线、小陀螺的自转以及独立的平移方向](../media/navigation-chassis-modes.svg)

## 1. 明确控制输入与物理输出

| 量 | 来自哪里 | 单位 / 坐标 |
|---|---|---|
| \(\mathbf q_n=[x_n,y_n,\psi_n]^\mathsf T\) | \(\mathcal S(t_n)\) 的平面分量 | m、rad；W 系位置与航向 |
| \(\mathbf q_n^\star,\dot{\mathbf q}_n^\star\) | 按 \(t_n\) 采样 \(\mathcal R_k\) | 同一 W 系；m/s、rad/s |
| \(\mathbf u_n^B=[v_{x,n}^B,v_{y,n}^B,\omega_n]^\mathsf T\) | 本层控制结果 | B 系线速度，m/s；角速度 rad/s |
| \(\mathcal T_k,\boldsymbol\rho\) | 感知与车体配置 | 短时扫掠复核与运动边界 |

控制频率独立于规划频率，不能每次执行轨迹都从第一个点重来。最新状态也需要时效检查，不能把一个旧位姿简单标记为当前时刻。

## 2. 同一运动学连接参考与命令

令平面旋转矩阵 \(\mathbf R_2(\psi)\) 将底盘系平移速度变到地图系：

$$
\begin{aligned}
\dot{\mathbf p}_{xy}^W&=\mathbf R_2(\psi)\mathbf v_{xy}^B,\\
\mathbf R_2(\psi)&=\begin{bmatrix}\cos\psi&-\sin\psi\\\sin\psi&\cos\psi\end{bmatrix},\\
\dot\psi&=\omega.
\end{aligned}
$$

这是速度接口全向底盘模型。若车辆有 \(v_y^B=0\) 等非完整约束，或设备接收轮速，就需要相应规划和执行模型。轮胎滑移、电机速度环延迟及悬挂不在这组三变量运动学中。

## 3. 哨兵底盘的两种朝向策略

本项目面向哨兵的控制需求，不只是在某个固定车头方向下跟随路径。需要同时支持**普通路径跟随**与**小陀螺移动**：两者共用位置路径，但底盘航向参考的生成方式不同。导航目标由人还是裁判决策产生，与底盘是否小陀螺是两个独立选择；半自主调试也需要分别验收这两种运动方式。

### 3.1 先区分路径切线、路径法线与车头方向

用几何路径 \(\boldsymbol\gamma(s)=[x(s),y(s)]^\mathsf T\) 定义单位切线与左法线：

$$
\begin{aligned}
\boldsymbol\tau(s)&=\frac{\boldsymbol\gamma'(s)}{\|\boldsymbol\gamma'(s)\|},\\
\mathbf n_{\mathrm{path}}(s)&=
\begin{bmatrix}0&-1\\1&0\end{bmatrix}\boldsymbol\tau(s),\\
\theta_{\mathrm{path}}(s)&=\operatorname{atan2}(\tau_y(s),\tau_x(s)).
\end{aligned}
$$

这里的法线是平面路径的左侧垂线，**不是地形表面的三维法向**。右法线取反。路径向前运动的参考速度沿切线，车头方向由 \(\psi^\star\) 单独描述；全向底盘允许二者不同。

例如直路向地图 x 正方向延伸，切线朝东，左法线朝北。车头朝北而沿路向东时，执行的是相对底盘的侧向移动。若车头朝东，那叫“沿切线朝向”；不能把这两种朝向混写成同一个模型。

路径导数为零、折线尖角或静止时，不能直接除以导数模长。需要平滑路径或使用有效前视方向，并约定保留、过渡或终点朝向；瞬间跳变的法线不能直接变成可执行角速度。

### 3.2 普通模式：车头按路径法线，位置沿路径推进

按本项目这里提出的普通模式要求，车头跟随路径法线。将路径方向和车头之间的偏角记为 \(\delta\)：

$$
\begin{aligned}
\mathbf p_{xy}^\star(t)&=\boldsymbol\gamma(s(t)),\\
\mathbf v_{xy}^{W,\star}(t)&=\boldsymbol\gamma'(s(t))\dot s(t),\\
\psi_{\mathrm{normal}}^\star(t)&=\operatorname{unwrap}\!\left(\theta_{\mathrm{path}}(s(t))+\delta\right),\\
\delta&=+\frac{\pi}{2}\quad\text{左法线朝向},\qquad
\delta=-\frac{\pi}{2}\quad\text{右法线朝向}.
\end{aligned}
$$

如果另行选择切线朝向，同一公式中 \(\delta=0\)；这是不同的朝向策略，不改变平移路径。法线选哪一侧、终点是否另有指定朝向，都应作为明确的任务或参考生成规则。

路径按弧长参数化时，设有符号曲率为 \(\kappa(s)\)、沿路速度为 \(v_s\)。固定偏角对应的航向角速度为：

$$
\omega_{\mathrm{normal}}^\star(t)=\kappa(s(t))v_s(t).
$$

因此普通模式并不意味着角速度始终为零：拐弯时车头也要转，直线时才保持固定法线朝向。曲率过大时要减速或平滑，否则所需角速度会超限。

### 3.3 小陀螺模式：同一位置路径，加独立连续旋转

小陀螺需要底盘在平移时保持持续自转。它不是围着地图上的目标转圈，也不是每次把目标朝向增加一个小角度后再重新规划位置路径。平移参考仍来自 \(\boldsymbol\gamma(s(t))\)，航向由独立旋转策略提供：

$$
\begin{aligned}
\psi_{\mathrm{spin}}^\star(t)
 &=\psi_0+\int_{t_0}^{t}\Omega_{\mathrm{spin}}(\xi)\,d\xi,\\
\omega_{\mathrm{spin}}^\star(t)&=\Omega_{\mathrm{spin}}(t),\\
\mathbf q_{\mathrm{spin}}^\star(t)
 &=\begin{bmatrix}\boldsymbol\gamma(s(t))\\\psi_{\mathrm{spin}}^\star(t)\end{bmatrix}.
\end{aligned}
$$

\(\Omega_{\mathrm{spin}}\) 是有符号的期望自转角速度，单位 rad/s；起始相位 \(\psi_0\) 和切换时刻 \(t_0\) 由模式管理确定。符号、数值与加减速过程要由实车辨识和任务策略指定，不能在文档中随意给出一个比赛通用转速。

内部航向参考应连续展开，保留累计转角和旋转方向。四元数或限制在 ±π 内的 yaw 只能表示当前方向，本身不保存“已经转了几圈”。若控制只追踪某个固定 yaw，航向环会试图制动自转，与小陀螺目标冲突。

也可以采用纯角速度跟踪而不要求固定旋转相位；此时策略与控制要明确取消原有的固定航向误差项，由设备速度环执行 \(\Omega_{\mathrm{spin}}\)。如果需要额外角速度反馈，应单独设计，不能把一个未经验证的外环直接叠加在设备速度环上。

### 3.4 两种模式共用的输出：每周期用实际底盘 yaw 变换

在 W 系计算平移参考和反馈后，使用**当前实测底盘角度**做变换：

$$
\mathbf u_n^B=
\begin{bmatrix}
\mathbf R_2(\psi_n)^\mathsf T\mathbf v_{xy,n}^{W,\mathrm{cmd}}\\
\omega_n^{\mathrm{cmd}}
\end{bmatrix}.
$$

不能用期望 yaw 替代实测 yaw，也不能只在进入小陀螺时变换一次。假设想保持地图系 \(\mathbf v^W=[v,0]^\mathsf T\)，则：

$$
\begin{array}{c|c}
\text{实际底盘朝向}&\text{底盘系平移指令}\\\hline
\psi=0&[v,0]^\mathsf T\\
\psi=\pi/2&[0,-v]^\mathsf T\\
\psi=\pi&[-v,0]^\mathsf T\\
\psi=3\pi/2&[0,v]^\mathsf T
\end{array}
$$

旋转一周中，底盘前向 / 侧向速度持续变化，但地图上的移动方向保持不变。**一个秒懂的生活类比：** 想象你站在一台旋转木马上，但你想一直往正北方走——当你的脸朝北时要向前迈步（\([v,0]\)），转 90° 朝西时就得往右边横着迈步（\([0,-v]\)），朝南时得倒着走（\([-v,0]\)）。小陀螺移动完全同理：必须每个控制周期用**实测底盘朝向 \(\psi_n\)** 把世界系期望速度反向旋转回底盘系；如果傻傻一直发同一个底盘系 \((v_x,v_y)\)，车就会在原地画圆圈，根本走不直！

### 3.5 平移与自转可独立给参考，能力限制仍然耦合

全向运动学允许三维速度参考独立，但电机速度、加速度、轮胎附着和功率预算共享。对具体机械结构，轮速约束可写成：

$$
\dot{\boldsymbol\phi}=\mathbf J_{\mathrm{wheel}}\mathbf u^B,
\qquad |\dot\phi_i|\le\dot\phi_{i,\max}.
$$

\(\mathbf J_{\mathrm{wheel}}\) 必须由本车轮型、布局、轮半径和轴距确定；它不是当前控制产品已接入的轮速分配器。仅分别检查平移速度和角速度上限，不能保证两者叠加后所有轮子都可执行。

即使地图系平移速度恒定，旋转也会使底盘系速度快速变化。令 \(\mathbf J_2=\left[\begin{smallmatrix}0&-1\\1&0\end{smallmatrix}\right]\)，则：

$$
\dot{\mathbf v}_{xy}^B=
\mathbf R_2(\psi)^\mathsf T\mathbf a_{xy}^W
-\omega\mathbf J_2\mathbf v_{xy}^B.
$$

因此转速越高，对时间同步、航向反馈、控制延迟和速度内环带宽的要求越高。模式切换要限制角加速度并连续衔接参考，必要时降低平移速度；不能只把 yaw 误差权重调小，就宣称高转速移动已经稳定。

## 4. 参考生成、到达与模式切换的职责

在原有链路中增加明确的**底盘朝向策略**：

**位置路径 / 时间分配 + 普通或小陀螺策略 → 完整位置、航向与角速度参考 → 控制器 → 底盘系速度命令。**

| 约定 | 普通模式 | 小陀螺模式 |
|---|---|---|
| 位置目标 | 跟随同一条可行位置路径 | 跟随同一条可行位置路径 |
| 航向参考 | 路径法线，或明确选择的其他偏角 | 连续自转相位或独立角速度 |
| PID 旋转部分 | 航向误差反馈，可有角速度前馈 | 相位跟踪加前馈，或明确切为角速度模式 |
| MPC 未来参考 | 未来路径航向及转弯角速度 | 未来持续旋转相位及自转角速度 |
| 终点 | 按任务决定最终朝向与停车 | 区分平移到达后继续自转还是减速停转 |

进入小陀螺时，从当前有效 yaw 初始化相位并平滑升速；退出时，先减速，再连续衔接普通模式朝向。重置或转换 PID 积分和 MPC 热启动，避免旧航向目标产生瞬时大角速度。模式及旋转参考要随任务 / 参考版本传播，不能只在设备端私自覆盖 wz，让规划与控制仍以为车头固定。

“小陀螺”本身不表示平移到达后必须停转；这取决于任务策略。但丢定位、过期反馈、无效地形或失效任务时，停止约定仍优先，不能因自转模式而绕过有效性检查。

旋转中的非圆车体需要检查整段旋转扫掠；当前外接圆包围方形的地形检查覆盖的是配置的保守包络，不能替代真实外伸机构、线缆和旋转执行能力的验收。云台与雷达若安装在运动机构上，还要同步更新观察者姿态和安装链，避免把底盘自转错误解释为目标或环境运动。

<a id="运行时切换-api"></a>

### 运行时切换 API

自主导航默认使用路径左法线。进入目标位置容差后，普通模式停止平移并对齐任务的终点朝向；小陀螺模式停止平移并继续自转，直到切换模式、任务失效或进入 `Hold`。失定位、轨迹或地形失效时，两种模式都输出零速。脱困阶段沿用限速退出策略，角速度为零。

```cpp
using pure::core::ChassisMotionMode;
runtime.setChassisMotion({ChassisMotionMode::kSpin, 1.0});
runtime.setChassisMotion({ChassisMotionMode::kPathNormal});
```

`NavigationRuntime::setChassisMotion` 可从其他线程调用，下一控制快照采用最新请求。`chassisMotion()` 返回已接受的请求。正角速度表示逆时针，负值表示顺时针，单位为 rad/s。控制器按车体的 `max_yaw_rate_rps` 限幅，正常控制时角速度变化率限制为 4 rad/s²。切换时更新航向环状态，位置轨迹继续使用。

在独立使用 `IControl` 时，通过 `ControlInput::motion` 传入同样的请求，并在保持或取消任务时撤掉活动轨迹。设备后端可选导出 `extern "C" bool pure_nav_read_chassis_motion(pure::app::NavigationBackend*, pure::core::ChassisMotion*)`。导航进程在控制线程调用该函数。函数须非阻塞，有新请求时写入第二个参数并返回 `true`。返回 `false` 时维持上次模式。

两个控制后端都从路径几何生成普通模式航向，每周期用实测 yaw 将地图系平移转换为底盘速度。
[NeuPAN](NEUPAN.md) 和 [MPPI](../planning-algorithms/MPPI.md) 将 `Trajectory::translation` 设为 `kTimedVelocity`，控制器执行当前时间段的地图系平移指令。普通模式由 PID 或 MPC 计算航向，自转模式使用受限角速度。控制器用真实任务终点判断到达，局部预测末点只表示预测范围。

对于默认的 `kTrackTrajectory`，PID 小陀螺模式直接使用限幅后的角速度。MPC 在预测窗口内使用当前限幅角速度，基于实测 yaw 积分预测自转，同时优化平移。轮速、功率和执行机构的约束仍由设备层负责。

## 5. PID：误差、前馈、反馈与坐标变换

> **通俗对比 PID 和 MPC：**
> - **PID** 像一位凭当前偏差立刻打方向的司机：顺着参考速度先给一个“前馈底速”，再看此刻偏了多少（P）、一直偏没消掉多少（I）、偏得有多快（D）去修偏；算得极快、逻辑直白，但不会提前“看下一秒的弯道”。
> - **MPC** 像一位边看前方 1 秒路况边盘算的棋手：每一步都一口气算清未来 20 步的最优速度序列（同时满足限速和尽量平顺），但**只执行第一步**，下一周期再拿最新位姿重新盘算。

先在 W 系计算位置误差。下面的航向误差式用于普通朝向跟踪，或用于已明确连续相位参考的小陀螺相位跟踪；纯角速度模式应使用其独立策略，不能继续追踪旧固定 yaw：

$$
\begin{aligned}
\mathbf e_{p,n}^W&=\mathbf p_{xy,n}^{W,\star}-\mathbf p_{xy,n}^W,\\
e_{\psi,n}&=\operatorname{atan2}\!\left(
\sin(\psi_n^\star-\psi_n),\cos(\psi_n^\star-\psi_n)\right),\\
\mathbf I_n&=\mathbf I_{n-1}+\mathbf e_n\Delta t_n,\qquad
\mathbf D_n=\frac{\mathbf e_n-\mathbf e_{n-1}}{\Delta t_n}.
\end{aligned}
$$

一种便于解释的前馈加反馈形式为：

$$
\begin{aligned}
\mathbf v_{xy,n}^{W,\mathrm{cmd}}
 &=\mathbf v_{xy,n}^{W,\star}
  +\mathbf K_p\mathbf e_{p,n}^W
  +\mathbf K_i\mathbf I_{p,n}
  +\mathbf K_d\mathbf D_{p,n},\\
\omega_n^{\mathrm{cmd}}
 &=\omega_n^\star+k_{p\psi}e_{\psi,n}
   +k_{i\psi}I_{\psi,n}+k_{d\psi}D_{\psi,n},\\
\mathbf u_n^B
 &=\operatorname{Limit}_{\boldsymbol\rho}\!\left(
 \begin{bmatrix}
 \mathbf R_2(\psi_n)^\mathsf T\mathbf v_{xy,n}^{W,\mathrm{cmd}}\\
 \omega_n^{\mathrm{cmd}}
 \end{bmatrix}\right).
\end{aligned}
$$

这样明确了“参考速度和位置来自轨迹、测量来自定位、执行量在底盘系”三条连接。此式是理解控制结构的模型；具体产品的前馈、微分与限幅顺序以实现为准。

实际积分使用 \(\Delta t_n\)，并处理饱和、限幅、失效和任务切换。当前 `omni_pid` 沿轨迹跟踪，读取真实控制间隔，初始化、任务切换和输入拒绝会清除历史。先验证执行正方向和速度内环，再测试超调、振荡、稳态误差与扰动恢复。

## 6. MPC：世界系预测，底盘系执行

为避免把优化变量与设备输入混为一谈，这里用 \(\boldsymbol\nu_j\) 表示预测的地图系速度：

$$
\boldsymbol\nu_j=[v_{x,j}^W,v_{y,j}^W,\omega_j]^\mathsf T,\qquad
\mathbf q_{j+1}=\mathbf q_j+\Delta t_{\mathrm{pred}}\boldsymbol\nu_j.
$$

在当前反馈初始化的有限窗口中，求跟踪、速度偏差与输入变化的折中：

$$
\begin{aligned}
\min_{\boldsymbol\nu_0,\ldots,\boldsymbol\nu_{N-1}} J
 =&\sum_{j=0}^{N-1}\left[
 \|\mathbf q_j-\mathbf q_j^\star\|_{\mathbf Q}^2
 +\|\boldsymbol\nu_j-\boldsymbol\nu_j^\star\|_{\mathbf R}^2
 +\|\boldsymbol\nu_j-\boldsymbol\nu_{j-1}\|_{\mathbf S}^2
 \right]
 +\|\mathbf q_N-\mathbf q_N^\star\|_{\mathbf Q_f}^2,\\
\text{满足}\quad
&\mathbf q_0=\mathbf q_n,\quad
 \sqrt{(v_{x,j}^W)^2+(v_{y,j}^W)^2}\le v_{\max},\quad
 |\omega_j|\le\omega_{\max}.
\end{aligned}
$$

\(\|\mathbf e\|_{\mathbf Q}^2=\mathbf e^\mathsf T\mathbf Q\mathbf e\)；\(\boldsymbol\nu_{-1}\) 代表上一执行输入按适当坐标解释后的值。参考取自同一轨迹的未来窗口；普通 yaw 需要连续展开，不能在 ±π 边界出现虚假大误差。小陀螺模式还要在整个预测窗口提供持续旋转的相位与角速度，不能让末端固定航向代价把自转制动。

只执行第一个优化速度，并变换为设备需要的 B 系输入：

$$
\mathbf u_n^B=
\begin{bmatrix}
\mathbf R_2(\psi_n)^\mathsf T\boldsymbol\nu_{0,xy}^*\\
\nu_{0,\psi}^*
\end{bmatrix}.
$$

当前底盘 MPC 把一阶积分器和输入变化代价建成 acados 多阶段二次规划，通过 HPIPM 求解。默认预测窗口为 20 × 0.05 s，控制线程默认 50 Hz。输入变化代价用于软平滑，模式切换的角加速度限制由控制接入层处理。求解失败时返回无效零速。终端权重、约束与残差见[独立 MPC 文档](../control-algorithms/BASE_MPC.md)。

碰撞与地形由预测 / 命令扫掠复核，不能把上述限速优化说成已内含完整的非凸地形避障。底盘近似解策略也不同于自瞄云台 MPC 的未收敛拒绝策略。

## 7. 为何控制仍读取地形与身份

定位、地图、目标和轨迹可能在两次控制间改变。控制需要检查参考系、会话、任务与地形版本、有效期，并用最新可用证据复核短时扫掠。失效返回无效零速；正常到达返回有效零速；设备端按期限和看门狗执行停止。

半自主与自主共用这一行为，目标来源不能绕过相同检查。调试先固定一条轨迹测横向误差、终点误差、限速与失效停车；再接入规划闭环，最后接入裁判策略。完整实验顺序见[模式说明](NAVIGATION_OVERVIEW.md#navigation-modes)和[建模验证](../learning/VALIDATION.md)。

### 两种模式分别怎样验收

以下是模式接入后的实验要求，不能把当前通用控制器测试当作这些功能已完成的证明：

1. **普通直线与弯道**：检查位置沿切线前进、车头按指定法线侧跟随；分别记录横向误差与朝向误差。
2. **原地小陀螺**：平移参考为零，检查中心漂移、实际转速、方向及多圈相位连续性。
3. **带平移的小陀螺**：保持地图系直线参考，检查四个典型 yaw 下底盘系速度符号，以及转一周后地图系速度方向是否稳定。
4. **模式切换与到达**：检查升降转速、积分 / 热启动重置、终点继续旋转或停止策略，避免参考突变。
5. **执行能力**：在不同平移速度与转速组合下记录轮速饱和、跟踪误差、实际延迟与功率限制；标定可用的联合速度范围。
6. **旋转中的环境与故障**：检查足迹扫掠、雷达安装链、相机观察姿态、定位丢失及反馈过期，确认停止策略优先。

实现见[控制产品](../../../src/navigation/nav_common/controller/README.md)。


## 逐个算法深入阅读

- [全向底盘 PID：轨迹误差到车体系速度](../control-algorithms/OMNI_PID.md)：已接入 omni_pid 产品。
- [底盘 MPC：有限时域轨迹跟踪](../control-algorithms/BASE_MPC.md)：已接入 mpc 产品。

每篇独立说明数学模型、计算步骤、参数、验证与论文引用关系。也可从[完整算法目录](../learning/ALGORITHMS.md)选择。
