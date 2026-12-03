# 导航框架：工作模式与完整输入输出链路

导航在统一地图坐标系中，将传感器观测、机器人能力与任务目标转成可执行运动。先理解建图与导航、半自主与自主的关系，再用一套坐标、时间和变量连接定位、感知、规划与控制。

**场地准备：** 雷达 / IMU → 位姿估计与几何建图 → 地图验收与保存 → 先验地图。

**任务执行：** 先验与实时观测 → 定位与配准 → 局部环境 Map → 任务与规划 → 底盘控制 → 新反馈。

本节统一介绍工作模式和数学链路；定位、感知、规划及控制的内部模型在后续模块分别展开。

## 1. 导航工作方式与调试顺序 {#navigation-modes}

导航调试要先回答两个独立问题：**有没有可用的先验环境地图？谁负责生成目标点？** 前者决定地图与定位的工作方式，后者决定任务的来源。人工给目标之后，机器人仍应自己完成感知、规划和控制。

### 按先验地图区分建图与导航

#### 建图模式：把未知环境变成后续任务的先验

进入陌生场地，没有可用先验地图时，先控制机器人采集雷达与 IMU 数据。LIO 同时估计运动并累积地图；操作者通常遥控底盘覆盖场地，最后保存地图。这个阶段重点是时间同步、外参、定位稳定性、覆盖范围与地图质量。

记第 k 帧传感器数据为 \(\mathcal Z_k\)，估计状态为 \(\hat{\mathbf x}_k\)，累计几何地图为 \(\mathcal M_k\)：

$$
\begin{aligned}
(\hat{\mathbf x}_k,\mathcal M_k)
 &= F_{\mathrm{map}}(\hat{\mathbf x}_{k-1},\mathcal M_{k-1},\mathcal Z_k),\\
\mathcal M_0^{\mathrm{prior}}&\leftarrow\operatorname{Save}(\mathcal M_K).
\end{aligned}
$$

第二行的 K 是建图结束帧；保存结果在下一次运行中成为先验。下文把它简记为 \(\mathcal M_0\)。新地图的世界坐标系由初始化和建图过程确定，需要记录其原点、方向和单位。它不会自动等同裁判系统或场地标注使用的坐标系。

**完成标志：** 静止与运动时估计稳定；墙面、坡面及重复区域没有明显错层；返回已走区域时误差在实验允许范围内；地图保存后可重新加载，并在已知初始位姿下继续定位。回环修正与全局重定位属于独立问题，应分别明确所选方案的能力与初始位姿要求。

#### 导航模式：利用先验定位，同时更新局部环境

已有 \(\mathcal M_0\) 后，先在该地图坐标系中定位，再把实时扫描写入局部环境模型 \(\mathcal M_k^{\mathrm{loc}}\)。先验提供历史结构，局部观测反映临时障碍和现场变化；新观测仍需更新占据、支撑与地形证据。

$$
\begin{aligned}
\hat{\mathbf x}_k
 &= F_{\mathrm{loc}}(\hat{\mathbf x}_{k-1},\mathcal Z_k;\mathcal M_0),\\
\mathcal M_k^{\mathrm{loc}}
 &= F_{\mathrm{local}}(\mathcal M_{k-1}^{\mathrm{loc}},\mathcal P_k^W,\mathbf o_k^W).
\end{aligned}
$$

\(\mathcal P_k^W\) 是当前扫描在地图系中的点云，\(\mathbf o_k^W\) 是对应扫描的雷达原点。这里的局部地图不是“重新生成并覆盖先验文件”；也不是把所有历史点从当前雷达位置重新做射线更新。两行分别对应定位和环境感知。

**调试重点：** 先验与初始位姿对齐；局部障碍出现后地图更新；旧证据过期；全局目标与局部绕行兼容；定位失效时停止。局部障碍消失后，只有获得新的清除证据才应恢复通行，不能把暂时无回波直接当成已空闲。

### 按目标点来源区分半自主与自主

#### 半自主：人给目标，机器人完成导航

操作者通过 Web、调试工具或其他人工入口给出地图中的目标点；导航系统负责规划、跟踪、避障与停车。这是调试定位、感知、规划和控制时最常用的方式，因为目标可控、实验可重复，能把算法问题与上层策略问题分开。

$$
\mathbf g_k=\operatorname{HumanGoal}(\mathbf p_g^W,\psi_g,\varepsilon_p,\varepsilon_\psi).
$$

\(\mathbf g_k\) 不只有坐标，还包含目标航向、到达容差、任务身份和有效期。操作者发布一个导航点之后，不需要逐时刻遥控底盘速度。**遥控行驶**是人给速度；**半自主导航**是人给目标点，二者应分别验收。

推荐先测近距离直线，再测转向、绕障、取消目标、目标不可达与过期。沿用同一目标和参数，逐次替换一个算法，才能比较误差、耗时和失败原因。

#### 自主：裁判信息进入决策，哨兵生成导航目标

上场时，上层决策读取裁判系统数据，结合机器人自身状态、环境和策略，决定目标位置及任务。例如根据允许使用的比赛信息决定移动、保持或返回补给；具体规则由赛季与任务策略确定，本文不预设规则数值。

$$
\mathbf g_k=\pi_{\mathrm{task}}(\mathbf r_k,\mathcal S_k,\mathcal T_k,\boldsymbol\eta_k).
$$

\(\mathbf r_k\) 是带时间的裁判数据，\(\mathcal S_k\) 是机器人状态，\(\mathcal T_k\) 是地形快照，\(\boldsymbol\eta_k\) 是策略内部状态。决策生成的目标与半自主目标进入同一导航接口，下游不需要再实现一套规划器。

裁判坐标若不同于地图坐标，必须先标定场地到地图的变换。裁判数据陈旧、任务撤销或策略没有可执行目标时，应输出明确的保持任务，而不是继续使用旧目标。

### 两个维度怎样组合

| 场景 | 地图工作方式 | 目标来源 | 首要验收对象 |
|---|---|---|---|
| 首次场地准备 | 无先验，遥控建图 | 人给底盘速度，无导航目标 | 雷达 / IMU、外参、LIO、地图保存 |
| 日常算法调试 | 有先验，定位并更新局部地图 | 人给导航点：半自主 | 环境感知、规划、控制与失效停车 |
| 上场任务运行 | 有先验，定位并更新局部地图 | 裁判信息与策略生成：自主 | 决策正确性及完整闭环 |
| 需要更新地图的专项实验 | 载入先验并继续累积地图 | 可由人工或策略给目标 | 先验与新地图隔离、地图质量 |

“有先验 / 无先验”是初次调试的常用划分。工程上的建图开关更精确地控制**是否继续维护并保存累计几何地图**，因此也允许有先验的增量建图；不要把这项高级组合当作初学者必须同时调通的起点。

### 推荐调试顺序

1. **遥控建图**：完成安装与时间核对，生成并保存先验地图。
2. **先验定位**：核对初始位姿与坐标轴，测试静止、直线、旋转和重启。
3. **半自主导航**：先给一个明确目标，逐层检查局部地图、可通行区域、路径、轨迹、底盘命令和反馈。
4. **故障实验**：验证目标取消、局部障碍、反馈超时与定位丢失后的输出行为。
5. **自主任务**：接入裁判数据和策略，比较“策略生成的目标是否正确”与“导航是否正确执行目标”。

## 2. 完整数学链路与模块输入输出 {#navigation-model}

这一章给整条导航链规定共同的符号。后面的定位、感知、规划与控制都使用这里的量：**每个模块的输出，必须能在下一个模块的输入中找到。** 数学式描述要计算什么；状态、时间和版本检查描述这些量在什么时候可用。

### 统一坐标与时间

W 表示本次任务统一使用的地图坐标系，I 表示 LIO 跟踪的 IMU，L 表示雷达，B 表示底盘控制参考点。W 的竖直方向按重力对齐；若设备使用其他轴定义，应在适配层明确变换。\(\mathbf T_{AB}\) 将 B 系点变到 A 系，包含旋转 \(\mathbf R_{AB}\) 和平移 \(\mathbf t_{AB}\)。

$$
\mathbf p^A=\mathbf R_{AB}\mathbf p^B+\mathbf t_{AB},\qquad
\mathbf T_{AC}=\mathbf T_{AB}\mathbf T_{BC}.
$$

k 是扫描帧编号，\(t_k\) 是该帧末时刻；i 是帧内点编号，\(t_{k,i}\) 是点的真实采样时刻；n 是控制周期编号，\(t_n\) 是控制时刻。规划预测窗口内部再用 j 编号。扫描、规划和控制频率不同，不要求编号一一对应，但必须使用同一个单调时间基准。

### 完整变量表

| 变量 | 含义及单位 | 谁产生 → 谁使用 |
|---|---|---|
| \(\mathcal Z_k\) | 扫描点、逐点时间及覆盖该扫描的 IMU 序列 | 驱动与同步 → LIO |
| \(\mathcal M_0\) | 已保存的先验几何地图，坐标单位 m | 建图与文件加载 → 定位；构造全局环境的原始资料 |
| \(\hat{\mathbf x}_k\) | IMU 位姿、速度、偏置等估计状态 | LIO → 坐标恢复与点云配准 |
| \(\mathcal S_k\) | 底盘完整位姿、速度、健康状态、时刻与有效期 | 安装变换适配 → 感知、决策、规划、控制 |
| \(\mathcal P_k^W,\mathbf o_k^W\) | 同一扫描的地图系点集与雷达原点，m | 去畸变 / 配准 → 局部地图更新 |
| \(\mathcal M_k^{\mathrm{loc}}\) | 在线局部占据与观测证据 | 占据更新 → 地形与环境查询 |
| \(\mathcal T_k\) | 支撑、高程、坡度、净空、占据及其时效的地形快照 | 地形分析与占据组合 → 规划与控制复核 |
| \(\boldsymbol\rho\) | 车体足迹、高度、坡度 / 台阶能力、速度等参数 | 标定与能力配置 → 通行判定、规划、控制 |
| \(\chi_k(\mathbf q;\boldsymbol\rho)\) | 给定位姿下的可通行判定，0 或 1 | 地形查询与车体模型 → 搜索与轨迹复核 |
| \(\mathbf r_k,\boldsymbol\eta_k\) | 裁判数据及策略内部状态，保留各自时间 / 身份 | 裁判接入与策略 → 自主任务生成 |
| \(\mathbf g_k\) | 含目标、容差、身份和期限的任务 | 人工入口或裁判决策 → 规划 |
| \(\boldsymbol\Gamma_k\) | 无时间参数的全局几何路径 | 全局规划 → 局部规划 |
| \(\mathcal R_k\) | 带绝对起始时刻、位姿与速度的局部轨迹 | 局部规划与时间分配 → 控制 |
| \(m_n,\Omega_{\mathrm{spin}}\) | 普通 / 小陀螺朝向策略及自转角速度，rad/s | 任务与底盘策略 → 航向参考生成、控制 |
| \(\mathbf u_n^B\) | 当前底盘速度指令，m/s、rad/s | 控制 → 设备后端 / 底盘速度环 |

\(\hat{\mathbf x}_k\) 与 \(\mathcal S_k\) 不同：前者跟踪 IMU，后者要表达底盘中心。\(\mathcal M_0\)、\(\mathcal M_k^{\mathrm{loc}}\) 与 \(\mathcal T_k\) 也不同：几何先验、实时观测和地面车通行信息分别承担不同职责。

### 第一步：同步输入，估计 IMU 状态

把一帧观测写成：

$$
\mathcal Z_k=\left\{
 (\mathbf p_{k,i}^L,t_{k,i})_{i=1}^{N_k},\;
 (\mathbf a_m(t),\boldsymbol\omega_m(t))_{t\in[t_{k-1},t_k]}
\right\}.
$$

\(\mathbf a_m\) 是加速度计比力，单位 m/s²；\(\boldsymbol\omega_m\) 是角速度，单位 rad/s。实际同步还要覆盖扫描开始、前次积分边界等实现所需区间。LIO 用 IMU 传播，再用几何残差修正：

$$
\hat{\mathbf x}_k=
 F_{\mathrm{LIO}}(\hat{\mathbf x}_{k-1},\mathcal Z_k;\mathcal M_0),\qquad
\hat{\mathbf x}_k=(\mathbf R_{WI},\mathbf p_{WI},\mathbf v_{WI},\mathbf b_g,\mathbf b_a,\mathbf g^W)_k.
$$

这是下游所需的简化状态说明；具体滤波内核还可能包含固定外参等状态槽。无先验建图时，几何匹配依据来自不断累积的地图，而不是假设 \(\mathcal M_0\) 已存在。详见[定位](LOCALIZATION.md)。

### 第二步：同一估计生成底盘状态和配准扫描

$$
\begin{aligned}
\mathbf T_{WB}(t_k)&=\mathbf T_{WI}(t_k)\mathbf T_{IB}(t_k),\\
\mathbf p_{k,i}^W&=\mathbf T_{WI}(t_{k,i})\mathbf T_{IL}\,\bar{\mathbf p}_{k,i}^L,\\
\mathbf o_k^W&=\operatorname{translation}\!\left(\mathbf T_{WI}(t_k)\mathbf T_{IL}\right).
\end{aligned}
$$

第二行使用齐次点 \(\bar{\mathbf p}=[\mathbf p^\mathsf T,1]^\mathsf T\)，取变换结果的前三维。\(\mathbf T_{IL}\) 是固定雷达到 IMU 外参；\(\mathbf T_{IB}(t)\) 在底盘安装时固定，在云台安装时依赖同步关节反馈。底盘速度还要加上杆臂和关节相对运动项，不能只替换位置。

由此得到供后续共同使用的 \(\mathcal S_k\) 和 \((\mathcal P_k^W,\mathbf o_k^W)\)。常见帧级占据模型使用扫描末原点；逐点运动与去畸变已在配准阶段处理。累计历史地图不具备同一个射线原点，不能代替当前扫描输入。

### 第三步：更新环境，并结合本车能力判断通行

$$
\begin{aligned}
\mathcal M_k^{\mathrm{loc}}
 &=U(\mathcal M_{k-1}^{\mathrm{loc}},\mathcal P_k^W,\mathbf o_k^W),\\
\mathcal T_k
 &=H(\mathcal P_k^W,\mathcal S_k,\mathcal M_k^{\mathrm{loc}};\boldsymbol\rho),\\
\chi_k(\mathbf q;\boldsymbol\rho)
 &=\operatorname{Traversable}(\mathbf q,\mathcal T_k,\boldsymbol\rho).
\end{aligned}
$$

U 表示射线占据更新，H 表示地形建模与证据组合；它们是任务分工，不要求代码顺序一定逐项串行。\(\mathbf q=[x,y,\psi]^\mathsf T\) 是平面搜索位姿；高度、roll/pitch 由有效地表与车体接触假设补全。

\(\chi_k\) 同时检查观测是否有效、支撑是否存在、包络是否碰撞，以及坡度、台阶、落差和净高是否符合 \(\boldsymbol\rho\)。这样，规划不必从原始点云重新猜测通行条件。见[地图表示](MAP_REPRESENTATIONS.md)与[感知](PERCEPTION.md)。

### 第四步：统一目标接口，生成全局路径与局部轨迹

$$
\begin{aligned}
\mathbf g_k&=\begin{cases}
\pi_{\mathrm{human}}(\text{人工导航点}),&\text{半自主},\\
\pi_{\mathrm{task}}(\mathbf r_k,\mathcal S_k,\mathcal T_k,\boldsymbol\eta_k),&\text{自主},
\end{cases}\\
\boldsymbol\Gamma_k
 &=G(\mathcal S_k,\mathbf g_k,\mathcal T_k,\boldsymbol\rho),\\
\mathcal R_k
 &=L(\mathcal S_k,\mathbf g_k,\boldsymbol\Gamma_k,\mathcal T_k,\boldsymbol\rho).
\end{aligned}
$$

\(\mathbf r_k\) 是裁判数据，\(\boldsymbol\eta_k\) 是策略内部状态；任务生成器读取它们并输出统一的 \(\mathbf g_k\)。人工和自主只改变第一行，后续规划控制相同。G 选择远期通路，L 按最新局部证据重新检查近期路径，并生成位姿、速度与时间参考。全局环境与在线局部环境应分别明确覆盖范围，并在共同坐标、任务与通行语义下提供查询。

目标超出局部地图窗口时，全局路径提供远期通路，局部层逐段验证近期运动；地图的任务类型与覆盖关系在[感知](PERCEPTION.md)中说明。

#### 底盘航向还需要独立的运动策略

位置路径不能唯一决定哨兵底盘朝向。普通模式按本项目需求让车头跟随路径法线；小陀螺模式在沿同一路径移动的同时持续自转。二者都要生成与平移参考一致的航向 / 角速度，但生成规则不同。

$$
\begin{aligned}
\psi^\star(t)&=\begin{cases}
\operatorname{unwrap}(\theta_{\mathrm{path}}(s(t))+\delta),&m=\mathrm{normal},\\
\psi_0+\int_{t_0}^{t}\Omega_{\mathrm{spin}}(\xi)\,d\xi,&m=\mathrm{spin},
\end{cases}\\
\delta&=\pm\frac{\pi}{2}\quad\text{路径法线朝向}.
\end{aligned}
$$

模式输入决定航向参考的生成规则。它不等于“半自主 / 自主”目标来源。切线与法线及模式切换见[底盘控制](MOTION_CONTROL.md)。

### 第五步：按控制时刻取参考，生成底盘系命令

在控制时刻 \(t_n\)，从最新有效状态与轨迹取得当前测量和参考，计算：

$$
\begin{aligned}
\mathbf q_n&=[x_n,y_n,\psi_n]^\mathsf T,\\
(\mathbf q_n^\star,\dot{\mathbf q}_n^\star)&=\operatorname{Sample}(\mathcal R_k,t_n),\\
\mathbf u_n^B&=C(\mathcal S(t_n),\mathcal R_k,\mathcal T_k,\boldsymbol\rho)
 =[v_{x,n}^B,v_{y,n}^B,\omega_n]^\mathsf T.
\end{aligned}
$$

\(\mathcal S(t_n)\) 表示控制器在该周期读取并通过时效检查的状态，对齐到控制时刻的预测应使用明确的运动假设，并保留观测年龄。若需要延迟补偿，应显式建模。\(\mathbf u_n^B\) 是速度环输入，不是轮电流或四轮转速；设备端负责相应内环与看门狗。

平面全向运动学把输入与下一时刻的运动联系起来：

$$
\dot{\mathbf q}=
\underbrace{\begin{bmatrix}
\cos\psi&-\sin\psi&0\\
\sin\psi&\cos\psi&0\\
0&0&1
\end{bmatrix}}_{\mathbf A(\psi)}\mathbf u^B.
$$

实际设备反馈再进入下一轮 \(\mathcal Z\) 或状态观测，闭环由此闭合。\(\mathbf A(\psi)\) 只表达坐标与运动学，不包含轮胎滑移、速度环延迟和悬挂。详见[底盘控制](MOTION_CONTROL.md)。

### 闭环数据的一致性与有效性

定义共同的有效性条件 \(V_n\)：参考系与会话一致，状态、任务、地图、轨迹均有效，任务与地图版本匹配，当前时刻没有超过任何适用期限。则执行策略为：

$$
\mathbf u_{n,\mathrm{exec}}^B=
\begin{cases}
\mathbf u_n^B,&V_n=1,\\
\mathbf 0,&V_n=0.
\end{cases}
$$

无效输入要同时带无效状态输出零速；正常到达或保持可以是有效零速。停止意图还要由设备的制动与看门狗实际执行，发出零速并不表示物理速度瞬间为零。

### 用一个调试例子逐层验收

假设人工发布地图系目标 \((4,2)\) m，当前底盘在 \((1,2)\) m、航向 0。先验显示前方通路，但实时扫描在 \((2.5,2)\) m 附近观测到临时障碍。

1. 定位输出 \(\mathbf T_{WB}\)，并使当前扫描与目标处于同一个 W 系。
2. 局部占据写入新命中；地形层确认附近支撑与净空，构造 \(\chi_k\)。先验中的历史空闲不能直接抹掉新障碍。
3. 人工目标形成 \(\mathbf g_k\)；规划按车体尺寸绕行，生成路径 \(\boldsymbol\Gamma_k\) 和轨迹 \(\mathcal R_k\)。
4. 控制器在 \(t_n\) 采样参考、结合反馈误差输出 \(\mathbf u_n^B\)。机器人转向后，地图系 x 方向不再总等于底盘系 x 方向。
5. 新反馈更新状态；障碍变化触发后续地图与轨迹更新。任一必要数据失效时，命令进入无效零速分支。

调试界面应能依次检查这些中间结果；只看最后“到没到”无法区分坐标、感知、规划和控制的问题。


#### 一个控制周期的数值核对

从上述绕行过程中单独取一个无碰撞、数据有效的周期。此时机器人已转到 \(\psi_n=\pi/2\)，地图系位置为 \((1,2)\) m；轨迹在当前控制时刻给出参考位置 \((1.1,2.2)\) m、参考速度 \((0.3,0)\) m/s。令平移比例增益为 \(1\ \mathrm{s}^{-1}\)，忽略积分和微分，限速尚未触发：

$$
\begin{aligned}
\mathbf e_{p,n}^W&=[0.1,0.2]^\mathsf T\ \mathrm m,\\
\mathbf v_n^{W,\mathrm{cmd}}&=[0.3,0]^\mathsf T+[0.1,0.2]^\mathsf T
 =[0.4,0.2]^\mathsf T\ \mathrm{m/s},\\
\mathbf v_n^{B,\mathrm{cmd}}&=
\begin{bmatrix}0&1\\-1&0\end{bmatrix}
\begin{bmatrix}0.4\\0.2\end{bmatrix}
=\begin{bmatrix}0.2\\-0.4\end{bmatrix}\ \mathrm{m/s}.
\end{aligned}
$$

若此时航向参考相同且参考角速度为零，得到 \(\mathbf u_n^B=[0.2,-0.4,0]^\mathsf T\)。这里输入误差来自状态与轨迹，输出是设备真正执行的前向 / 侧向速度；它不是“在地图上向 x 方向走 0.4”这类没有坐标转换的指令。设备反馈到下一周期后，才有条件判断该模型和控制是否有效。

## 3. 继续学习各模块

导航相关模块、独立算法与运行说明都归在左侧“导航”目录下。先理解模块的数据模型，再进入各算法的推导与论文。

| 模块 | 概念入口 | 独立算法与实践 |
|---|---|---|
| 定位 / LIO | [定位输出与边界](LOCALIZATION.md) | [Point-LIO](../slam-algorithms/POINT_LIO.md)、[Faster-LIO](../slam-algorithms/FASTER_LIO.md)、[Super-LIO](../slam-algorithms/SUPER_LIO.md) |
| 地图与环境感知 | [地图表示](MAP_REPRESENTATIONS.md)、[环境感知](PERCEPTION.md) | [历史体素](../perception-algorithms/PERSISTENT_VOXEL.md)、[高程图](../perception-algorithms/HEIGHT_MAP.md)、[ROG-Map](../perception-algorithms/ROG_MAP.md)、[M-detector](../perception-algorithms/M_DETECTOR.md)、[ESDF](../perception-algorithms/ESDF.md) |
| 路径与轨迹规划 | [规划模型与感知要求](PLANNING.md) | [Dijkstra](../planning-algorithms/DIJKSTRA.md)、[A*](../planning-algorithms/A_STAR.md)、[JPS](../planning-algorithms/JPS.md)、[B 样条](../planning-algorithms/BSPLINE.md)、[Hybrid A*](../planning-algorithms/HYBRID_A_STAR.md)、[RRT](../planning-algorithms/RRT.md)、[RRT*](../planning-algorithms/RRT_STAR.md) |
| 底盘控制 | [轨迹跟踪与底盘模型](MOTION_CONTROL.md) | [全向 PID](../control-algorithms/OMNI_PID.md)、[底盘 MPC](../control-algorithms/BASE_MPC.md) |
| 运行与接入 | [模式与消息接入对照](NAVIGATION_INTEGRATION.md)、[导航线程拓扑](../architecture/NAVIGATION_THREAD_TOPOLOGY.md) | [导航接口参考](../reference/NAVIGATION_API.md) |

实验入口见[仿真上手](../getting-started/SIMULATION_QUICK_START.md)与[实车上手](../getting-started/HARDWARE_QUICK_START.md)。
