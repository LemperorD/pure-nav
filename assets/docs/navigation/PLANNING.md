# 规划建模：任务与地形到路径和轨迹

> **一句话看懂规划层在干什么：** 规划分两步走，就像人开车出门——**全局规划**先看地图定好“从左绕还是从右绕”的大方向（一条几何折线），**局部规划**再盯着眼前两秒内的新障碍和动态目标，把折线打磨成带时间戳和速度的光滑轨迹，交给控制器去执行。

规划接收底盘状态 \(\mathcal S_k\)、目标 \(\mathbf g_k\)、地形 \(\mathcal T_k\) 与能力 \(\boldsymbol\rho\)。通过可通行查询 \(\chi_k\) 生成全局路径 \(\boldsymbol\Gamma_k\)，再用新局部证据生成带时间的轨迹 \(\mathcal R_k\)，交给控制层。

![全局搜索、平滑和局部轨迹采样](../media/navigation-planning.svg)

全局与局部描述规划范围和时限。前端与后端描述计算阶段。前端从地图中搜索一条可通行的离散引导路径，后端根据引导点平滑或优化。全局和局部各自可以运行两个阶段。控制入口统一接收 `Trajectory.waypoints`，每个样点携带相对时间、三维位姿、线速度和角速度。

代码中全局与局部规划分别持有实例并在独立线程调用；实时运行时、仿真入口和各后端的
回退链见[导航流程与执行入口](NAVIGATION_FLOW.md)。

## 1. 两种目标来源，共用一个任务合同

半自主由操作者指定目标，自主由裁判数据和策略计算目标。进入规划时都至少明确：

$$
\mathbf g_k=(\mathbf p_g^W,\psi_g,\varepsilon_p,\varepsilon_\psi,
\mathrm{id}_g,t_{\mathrm{expire}}).
$$

\(\mathbf p_g^W\) 是地图系目标位置，\(\psi_g\) 是目标航向，\(\varepsilon_p\)、\(\varepsilon_\psi\) 是到达容差；身份和期限控制任务切换与过期。目标来自裁判场地坐标时，要在决策 / 适配层变换到 W，不能把两套坐标的数值直接混用。

保持任务不应伪造一条任意目标路径。当前支持 GoTo、ReturnToSupply、Hold；Patrol 序列、Passage / Overhang 和多层通行尚未由当前规划产品支持。

## 2. 先定义状态与边，再讨论算法

当前二维搜索使用位置网格，并在地形与足迹约束下检查可行性。更一般的地面车姿态可写为 \(\mathbf q=[x,y,\psi]^\mathsf T\)，高度和倾斜姿态从地表补全。将可行状态作为节点、允许的移动作为边：

$$
\begin{aligned}
\mathcal G_k&=(\mathcal V_k,\mathcal E_k),\\
\boldsymbol\Gamma_k^*
 &=\underset{\boldsymbol\Gamma\subset\mathcal G_k}{\arg\min}
   \sum_{(a,b)\in\boldsymbol\Gamma}c_k(a,b),\\
(a,b)\in\mathcal E_k&\Longrightarrow
 \chi_k(\mathbf q(s);\boldsymbol\rho)=1\quad\text{沿整条边成立}.
\end{aligned}
$$

边代价 \(c_k\) 可由距离与地形偏好构成，必须与启发式保持单位和尺度一致。不能只检查起终点；中间扫掠可能碰撞或失去支撑。

车体包络 \(\mathcal B(\mathbf q;\boldsymbol\rho)\) 与障碍集合 \(\mathcal O_k\) 应满足：

$$
\mathcal B(\mathbf q;\boldsymbol\rho)\cap\mathcal O_k=\varnothing,
\qquad
r_{\mathrm{safe}}=\frac{\sqrt{l_{\mathrm{body}}^2+w_{\mathrm{body}}^2}}{2}+m_{xy}.
$$

第二式给出当前保守足迹所用的外接圆半径及水平余量；并不表达车辆所有姿态的精确形状。方向相关窄道需要更精确模型。离散扫掠的覆盖还受采样步长影响，不是任意连续环境下的严格证明。

## 3. 不同算法需要不同环境信息

| 算法 | 状态与方法 | 地图 / 感知前提 |
|---|---|---|
| Dijkstra / A* | 图搜索，累计代价与启发式 | 有效节点、边与非负代价 |
| JPS | 规则网格上的跳点剪枝 | 通行性、角点规则；经典结论还依赖均匀代价等假设 |
| Hybrid A* / 状态格 | 加入航向与运动原语 | 朝向相关足迹、转弯及运动约束 |
| RRT / RRT* | 连续空间采样扩展 | 快速且完整的状态 / 边碰撞查询 |
| 轨迹优化 | 初值附近调整连续曲线 | 碰撞复核；某些方法还需距离与梯度 |

后三类不是可直接切换的现有导航产品。扩展算法前，应先确认 \(\mathcal T_k\) 与查询能提供所需信息。不能只增加状态维度而保留不够用的碰撞模型。

## 4. 全局路径与局部轨迹如何衔接

\(\boldsymbol\Gamma_k(s)\) 表示几何通路，s 为路径参数；局部轨迹则要为控制提供时间、完整位姿与速度。可写为：

$$
\mathcal R_k=
\left\{
\bigl(\tau_j,\mathbf T_{WB,j}^\star,\mathbf v_j^{W,\star},\omega_j^\star\bigr)
\right\}_{j=0}^{N},\qquad
 t_j=t_k^{\mathrm{plan}}+\tau_j.
$$

\(t_k^{\mathrm{plan}}\) 是轨迹头时刻，\(\tau_j\) 单调递增；星号表示参考。控制器在当前绝对时间插值采样，不能把第 j 个点当作“第 j 次控制”无条件执行。平面分量为 \(\mathbf q^\star=[x^\star,y^\star,\psi^\star]^\mathsf T\)。

哨兵的位置路径与底盘朝向策略需要分开：普通模式可按路径法线生成 yaw，小陀螺模式则沿同一位置路径持续旋转。时间分配之后，应将模式策略生成的航向和角速度与位置 / 速度组合成完整参考，并复核旋转扫掠。它们不能都由“目标最终朝向”替代。

现有规划器为路径点保留目标朝向，控制器根据路径几何生成路径法线，并在目标位置使用该终点朝向。小陀螺模式复用同一位置轨迹，进入位置容差后可以继续原地自转。切换接口与到达策略见[底盘控制](MOTION_CONTROL.md)。

全局层给远期通路，局部层按新地形重新检查近期路径并生成参考。`jps_bspline` 当前全局使用 JPS，局部重规划后平滑；平滑失败回退到检查通过的 JPS 路径。已有时间与参考速度生成不等于完整动力学最优时间参数化。

## 5. 平滑模型与约束要分别说明

| 算法组合 | 规划内部表示 | 发送到下一阶段的数据 |
| --- | --- | --- |
| `astar` 或 `jps` | 栅格搜索节点组成的点列 | 带地图坐标的路径样点 |
| `astar_bspline` 或 `jps_bspline` | 全局点列，局部搜索后可拟合 B 样条 | 检查通过的样条采样点或搜索点 |
| `grid_esdf_ego` | 全局 JPS 和二维 ESDF 平滑，局部用障碍约束优化 B 样条 | 局部时间轨迹样点 |
| `grid_esdf_minco` | 复用全局链路，局部求分段五次 MINCO 曲线并分配时间 | 位置和解析速度的时间样点，碰撞复核失败时尝试 EGO |
| `grid_esdf_minco_opt` | 局部引导上联合优化 MINCO 中间路点与分段时间，含 ESDF 与动力学软代价 | 位置和解析速度的时间样点，优化或复核失败时回退固定引导点 MINCO 与 EGO |
| [`grid_esdf_mppi`](../planning-algorithms/MPPI.md) | 局部 JPS 引导，全向速度采样与距离场代价加权 | 20 段平移指令及积分位置，复核失败则停车 |
| [`grid_esdf_neupan`](NEUPAN.md) | 复用全局链路与局部引导，调用 NeuPAN 全向模型 | 预测位置与分段平移指令，复核失败则停止输出 |

B 样条曲线由控制点 \(\mathbf P_i\) 和基函数 \(N_{i,p}\) 组合。**通俗理解控制点：** 你可以把控制点想成曲线旁边的几块“磁铁”——曲线会被它们平滑地吸过去，但一般不需要严格穿过每一块磁铁，而且挪动其中一块磁铁只影响附近一小段曲线，非常适合局部避障微调：

$$
\boldsymbol\gamma_{xy}(s)=\sum_i N_{i,p}(s)\mathbf P_i^{xy}.
$$

这里先平滑 x/y 几何曲线 \(\boldsymbol\gamma_{xy}\)，再结合地形姿态、航向生成及时间分配形成完整 \(\mathcal R_k\)；对曲线参数 s 求导不直接等于实际速度。一个时间化轨迹的教学优化模型为：

$$
\begin{aligned}
\min_{\mathbf q(\cdot)}\ J
 &=\lambda_s\int_0^T\|\ddot{\mathbf q}(t)\|^2\,dt
 +\lambda_r\sum_j\|\mathbf q(t_j)-\mathbf q_{\mathrm{seed}}(t_j)\|^2
 +\lambda_o J_{\mathrm{obs}},\\
\text{满足}\quad
&\mathbf q(0)=\mathbf q_{\mathrm{start}},\quad
\mathbf q(T)\in\mathcal G_{\mathrm{goal}},\\
&\chi_k(\mathbf q(t);\boldsymbol\rho)=1,\quad
\|\dot{\mathbf p}(t)\|\le v_{\max},\quad
\|\ddot{\mathbf p}(t)\|\le a_{\max}.
\end{aligned}
$$

这里 \(\mathcal G_{\mathrm{goal}}\) 是满足目标容差的集合，\(\mathbf q_{\mathrm{seed}}\) 是种子参考。**看懂代价函数的三项拉扯：** 第一项（\(\|\ddot{\mathbf q}\|^2\)）希望加速度变化越平顺越好，车才不猛冲急刹；第二项希望别离前端搜出来的安全路线太远；第三项（\(J_{\mathrm{obs}}\)）把轨迹从障碍物旁边推开。位置和角度单位不同，权重需要按尺度设置。此式用于理解平滑、贴近参考与避障的取舍，不代表当前产品逐项求解这个问题。

**牢记软硬约束的区别：** 曲线平滑时可能切过原折线的拐角，把避障惩罚权重调得再大也只是“尽量别撞”的软偏好，不能替代最终硬碰撞复核。平滑后、时间分配后和执行前都要在相应层做独立检查。

## 6. 当前地图覆盖与轨迹身份

全局和局部阶段共用同一来源的 `TerrainMap.surface`，各自在调用时获取快照；不是分别加载全局先验图和局部地图。`grid_esdf_ego`（默认）、`grid_esdf_minco`、`grid_esdf_minco_opt`、`grid_esdf_neupan` 和 `grid_esdf_mppi` 从全局路线截取近端引导，再依据新地图局部重规划。基础 A* 和 JPS 产品可对最终目标重搜。地图数量、来源和仿真区别见[地图总览](MAP_REPRESENTATIONS.md)。

当前输入是 `TerrainMap.surface`，不是直接在 ROG 三维体素中搜索；`TerrainGuard` 构造保守可行性并复核结果。内核含非均匀地形代价处理，因此不能照搬经典均匀代价 JPS 的最优性结论。

先验点云仅用于定位时，不会自动得到完整全局地形；目标超出已知地形范围，需要额外构造全局图或分段目标机制。轨迹必须保留任务身份、地形会话和版本。地图重建或目标改变后，旧轨迹不能靠刷新时间戳继续使用。

当全局路径已到达，局部规划复核最新测量位置、航向与当前位置的占据证据。通过后生成保持当前位置的停车轨迹。若车辆离开容差，局部规划从最新位姿重新检查轨迹。

下一章[底盘控制](MOTION_CONTROL.md)读取 \(\mathcal R_k\) 并将它变成当前底盘系速度；实现见[规划产品](../../../src/navigation/nav_common/planner/README.md)。


## 逐个算法深入阅读

- [Dijkstra：非负代价图上的最短路](../planning-algorithms/DIJKSTRA.md)：原理对比，未提供独立产品。
- [A*：用启发式引导图搜索](../planning-algorithms/A_STAR.md)：已接入 `astar` 和 `astar_bspline`。
- [JPS：跳点剪枝与地形代价](../planning-algorithms/JPS.md)：已接入自有二维实现。
- [B 样条优化：从 JPS 路径到平滑曲线](../planning-algorithms/BSPLINE.md)：公共库与 jps_bspline 产品已接入。
- [EGO-Planner 地面适配](GRID_ESDF_EGO.md)：三维占据与动态预测下的局部反弹优化。
- [MINCO 局部轨迹](../planning-algorithms/MINCO.md)：五次最小 jerk 求解、限速与 GCOPTER 原版对照。
- [Hybrid A*：把朝向和运动学放进搜索](../planning-algorithms/HYBRID_A_STAR.md)：扩展方向，未接入。
- [RRT：在连续空间随机扩展可行树](../planning-algorithms/RRT.md)：原理对比，未接入。
- [RRT*：用重连逐步改善采样路径](../planning-algorithms/RRT_STAR.md)：原理对比，未接入。

每篇独立说明数学模型、计算步骤、参数、验证与论文引用关系。也可从[完整算法目录](../learning/ALGORITHMS.md)选择。

## 默认 Grid / ESDF / EGO 后端

默认配置已切换为 `grid_esdf_ego`：全局二维栅格搜索与 ESDF 优化，局部使用
三维占据、动态预测和无 ESDF 的地面 EGO 风格反弹优化。实现范围、保守停车条件、
复现命令及实际测试结果见 [默认两级规划](GRID_ESDF_EGO.md)。
