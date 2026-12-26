# 算法目录与论文阅读路径

这里汇总全仓库独立算法专题与实验验证文档。系统总览（导航/自瞄主线文档）负责描述端到端数据链路，而这里的专题页给出单个算法的**问题定义、论文来源、原样参数、数学推导、失效边界与仿真实测证据**。

> **使用方式：** 先查阅下表中的“核心原理概要”与“当前状态”，确认算法边界与仓库配置启用方式，再进入专题页查阅数学模型与实验数据。基础记号规范见 [数学建模](MODELING.md)，2026-12-26 全量实验索引见 [实验总索引](../research/EXPERIMENT_INDEX.md)。

## 算法专题文档组织结构

全仓库算法与系统验证文档遵循统一技术结构：

1. **核心原理概要**：简明界定算法解决的数学问题与核心机制；
2. **来源与实现状态**：明确区分原始论文、理论背景与仓库原生实现，不将原理对比页混淆为可切换产品；
3. **原样参数与整定顺序**：参数名严格按配置文件或上游源码保留原样，给出物理量纲与整定顺序；
4. **输入输出合同、数学推导与实验证据**：明确符号、单位、推导假设、可观性/失败边界及实测指标。

**四种实现状态的含义：**
- **已接入产品**：可以直接在配置文件中填写对应算法名启用；
- **已有算法内核**：底层数学内核已经实现，接实车自主闭环时还需结合对应适配层；
- **可选后端 / 独立模块**：需要按配置或编译开关启用；
- **原理对比 / 扩展方向**：仅用于理解算法演进与对比取舍，当前未提供独立工厂产品。

正文和数学公式全部内嵌在离线 HTML 门户中；论文外链需要联网，仓库已收录 PDF 的论文同时提供本地直达链接。

## 推荐学习顺序

- **导航主线**：LIO 总览 → Point-LIO / Faster-LIO / Super-LIO → 地图表示 → ROG-Map / 高程 / M-detector → A* / JPS → B 样条 / EGO / MINCO / MPPI → 底盘 PID / MPC。
- **自瞄主线**：视觉几何 → 颜色 / 神经网络检测 → PnP/IPPE → 恒速卡尔曼 → 整车 / 前哨 / 大小符模型 → 几何云台 / PID / MPC / 弹道拦截。
- **原理对比拓展**：Dijkstra、Hybrid A*、RRT、RRT* 用于理解图搜索与采样规划的设计边界，它们不是当前可直接切换的规划产品。

---

## 1. 定位 / LIO 算法

| 独立文档 | 一句话直觉 | 当前状态 | 论文入口及关系 |
|---|---|---|---|
| [Point-LIO](../slam-algorithms/POINT_LIO.md) | 把每个激光点和每个 IMU 样本按时间逐个更新，抗剧烈运动与 IMU 饱和 | 已接入 `pointlio`（支持 24 维 input 与 30 维 output 状态） | [D. He et al., Point-LIO (2023)](https://doi.org/10.1002/aisy.202200459)；原始论文 |
| [Faster-LIO](../slam-algorithms/FASTER_LIO.md) | 整帧去畸变后做迭代误差状态滤波，用稀疏增量体素 iVox 加速近邻查找 | 已接入 `fasterlio`（迭代误差状态滤波 + 线性 iVox） | [C. Bai et al., Faster-LIO (2022)](https://doi.org/10.1109/LRA.2022.3152830)；原始论文 |
| [Super-LIO](../slam-algorithms/SUPER_LIO.md) | ESKF 搭配紧凑的八子体素结构 OctVox 与查表近邻，减少建图内存与查询开销 | 已接入 `superlio`（ESKF + OctVox） | [L. Wang et al., Super-LIO](https://arxiv.org/abs/2509.05723)；作者预印本与期刊版 |

## 2. 感知与地图算法

| 独立文档 | 一句话直觉 | 当前状态 | 论文入口及关系 |
|---|---|---|---|
| [PersistentVoxelMap](../perception-algorithms/PERSISTENT_VOXEL.md) | 把多帧点云按体素留住代表点，避免单帧扫漏造成地面出现空洞 | 已有地形算法内核 | [P. Fankhauser et al. (2014)](https://doi.org/10.3929/ethz-a-010173654)；地形建模背景 |
| [PerFrameHeightMap](../perception-algorithms/HEIGHT_MAP.md) | 在每个平面格子里用低分位数估地面高度，再按相对高度挑出障碍物 | 已有地形算法内核 | [P. Fankhauser et al. (2014)](https://doi.org/10.3929/ethz-a-010173654)；高程图背景 |
| [ROG-Map](../perception-algorithms/ROG_MAP.md) | 跟着车体滑动的三维概率占据窗口，用射线区分空闲、占据和未知 | 已原生接入概率占据内核 | [Y. Ren et al., ROG-Map (2023)](https://arxiv.org/abs/2302.14819)；原始论文 |
| [M-detector](../perception-algorithms/M_DETECTOR.md) | 通过“原来空着突然出现”等三类遮挡事件，直接从激光点流里揪出移动物体 | 已原生接入，自主模式可选（`algorithms.dynamic_obstacles: m_detector`） | [H. Wu et al., M-detector (2024)](https://www.nature.com/articles/s41467-023-44554-8)；原始论文 |
| [ESDF](../perception-algorithms/ESDF.md) | 给每个空地标出“离最近障碍物还有几米”以及远离障碍的梯度方向 | 全局样条使用二维通行距离场；ROG-Map 可选导出三维距离切片 | [H. Oleynikova et al., Voxblox (2017)](https://arxiv.org/abs/1611.03631)；距离场方法背景 |

## 3. 路径与轨迹规划算法

| 独立文档 | 一句话直觉 | 当前状态 | 论文入口及关系 |
|---|---|---|---|
| [Dijkstra](../planning-algorithms/DIJKSTRA.md) | 在非负边权图上按最小累计代价优先扩展，保证首次弹出终点时取得全局最短路径 | 原理对比，未提供独立产品 | [E. W. Dijkstra (1959)](https://doi.org/10.1007/BF01386390)；原始论文 |
| [A*](../planning-algorithms/A_STAR.md) | 引入可采纳启发函数 \(h(v)\) 引导优先队列扩展 \(f=g+h\)，在保持最优性的前提下显著剪枝 | 已接入 `astar` 与 `astar_bspline` 产品 | [P. E. Hart et al. (1968)](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf)；原始论文 |
| [JPS](../planning-algorithms/JPS.md) | 在空旷栅格里“一步跳到拐角”，跳过中间大量对称网格，大幅提速 | 已接入 `jps` 与 `jps_bspline`（亦为 `grid_esdf_*` 全局/局部前端） | [D. Harabor & A. Grastien (2011)](https://users.cecs.anu.edu.au/~dharabor/data/papers/harabor-grastien-aaai11.pdf)；原始论文 |
| [B 样条优化](../planning-algorithms/BSPLINE.md) | 把生硬的折线拉成光滑连续曲线，移动单个控制点只影响局部一段 | 公共库与 `astar_bspline` / `jps_bspline` / `grid_esdf_ego` 已接入 | [M. G. Cox (1972)](https://doi.org/10.1093/imamat/10.2.134)；基函数递推数学基础 |
| [EGO-Planner 地面适配](../navigation/GRID_ESDF_EGO.md) | 撞到障碍时找一个参考方向把轨迹“弹出去”，局部无需维护三维 ESDF | **默认规划后端** `grid_esdf_ego` | [X. Zhou et al., EGO-Planner (2020)](https://arxiv.org/abs/2008.08835)；原始论文 |
| [MINCO 地面局部轨迹](../planning-algorithms/MINCO.md) | 用分段五次多项式最小化加加速度（jerk），并支持两阶段 ESDF/时间联合优化 | 已接入 `grid_esdf_minco` 与 `grid_esdf_minco_opt` | [Z. Wang et al., GCOPTER/MINCO (2022)](https://arxiv.org/abs/2103.00190)；原始论文 |
| [MPPI](../planning-algorithms/MPPI.md) | 每帧随机撒出一批速度序列向前推演，按避障与贴线代价加权融合出最优速度 | 已接入 `grid_esdf_mppi` | [G. Williams et al., MPPI (2018)](https://arc.aiaa.org/doi/10.2514/1.G001921)；原始论文 |
| [NeuPAN](../navigation/NEUPAN.md) | 将端到端近端避障求解器作为独立 CPU 求解进程接入局部规划，输出定时速度 | 已接入 `grid_esdf_neupan` | 见[NeuPAN 接入说明](../navigation/NEUPAN.md) |
| [Hybrid A*](../planning-algorithms/HYBRID_A_STAR.md) | 把车头朝向和最小转弯半径放进搜索状态，用圆弧运动基元替代折线 | 扩展方向，未接入 | [D. Dolgov et al. (2010)](https://doi.org/10.1177/0278364909359210)；原始论文 |
| [RRT](../planning-algorithms/RRT.md) | 在连续空间随机撒点，从最近树节点一步步长向采样点，快速探通高维窄口 | 原理对比，未接入 | [S. M. LaValle (1998)](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf)；原始技术报告 |
| [RRT*](../planning-algorithms/RRT_STAR.md) | 在 RRT 长树的基础上不断给邻近节点“换更短的父节点”，渐近逼近最优路径 | 原理对比，未接入 | [S. Karaman & E. Frazzoli (2011)](https://arxiv.org/abs/1005.0416)；原始论文 |

## 4. 底盘控制算法

| 独立文档 | 一句话直觉 | 当前状态 | 论文入口及关系 |
|---|---|---|---|
| [全向底盘 PID](../control-algorithms/OMNI_PID.md) | 看当前偏差（P）、历史积压（I）和变化趋势（D）算纠偏速度，再转回底盘系 | 已接入 `omni_pid`（支持普通法线与小陀螺） | [K. J. Åström & T. Hägglund (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)；理论背景 |
| [底盘 MPC](../control-algorithms/BASE_MPC.md) | 往前看未来 1 秒轨迹，综合跟踪误差、限速和平滑度求解最优速度序列，每步只执行第一步 | 已接入 `mpc`（acados + HPIPM，支持普通法线与小陀螺） | [D. Q. Mayne et al. (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)；理论背景 |

## 5. 自瞄算法

| 独立文档 | 一句话直觉 | 当前状态 | 论文入口及关系 |
|---|---|---|---|
| [颜色连通域检测](../autoaim-algorithms/COLOR_DETECTOR.md) | 用红蓝颜色阈值挑出灯条或色块并做连通区域搜索，零模型快速跑通原型 | 已接入原型 `color_detector` | [A. Rosenfeld & J. L. Pfaltz (1966)](https://www.cs.virginia.edu/~jlp/66.sequential.op.pdf)；历史背景 |
| [神经网络关键点检测](../autoaim-algorithms/ARMOR_NETWORK.md) | 一次前向推理同时输出目标框、类别和精确四角点/五关键点，经逆 letterbox 与 NMS 还原像素 | 已接入 ONNX / OpenVINO / CUDA 检测产品 | [J. Redmon et al., YOLO (2016)](https://arxiv.org/abs/1506.02640)；单阶段检测背景 |
| [PnP / IPPE](../autoaim-algorithms/PNP_IPPE.md) | 利用装甲板已知的真实宽高和四个图像角点，反推出装甲板的三维距离和朝向 | 已用于装甲板与符几何估计 | [T. Collins & A. Bartoli, IPPE (2014)](https://doi.org/10.1007/s11263-014-0725-5)；原始论文 |
| [恒速卡尔曼](../autoaim-algorithms/CONSTANT_VELOCITY.md) | 假设目标短时间内匀速直线运动，用经典线性卡尔曼滤波平滑位置、估出速度并外推 | 已接入 `constant_velocity`（可选雷达速度辅助短时丢失保持） | [R. E. Kalman (1960)](https://doi.org/10.1115/1.3662552)；原始论文 |
| [整车 EKF](../autoaim-algorithms/VEHICLE_EKF.md) | 把四块装甲板统一建成绕车心旋转的 11 维刚体，解决小陀螺换面时的速度跳变 | 已接入 `vehicle_ekf` 产品 | [G. Welch & G. Bishop, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)；EKF 理论背景 |
| [前哨站 EKF](../autoaim-algorithms/OUTPOST_EKF.md) | 利用固定中心、已知半径、三块装甲板相隔 120° 的强几何约束稳定跟踪旋转前哨 | 已接入 `outpost` 产品 | [G. Welch & G. Bishop, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)；EKF 理论背景 |
| [小符预测](../autoaim-algorithms/RUNE_SMALL.md) | 先拟合扇叶所在的固定三维圆平面，再用匀速旋转相位 \(\theta(t)=a+bt\) 外推击打点 | 已接入 `rune_small` 产品 | [G. H. Golub & V. Pereyra (1973)](https://doi.org/10.1137/0710036)；最小二乘背景 |
| [大符预测](../autoaim-algorithms/RUNE_LARGE.md) | 面对正弦变速旋转的大符，搜索调制频率并拟合连续积分相位，预测未来命中角 | 已接入 `rune_large` 产品（真实视频回放仍需验收） | [G. H. Golub & V. Pereyra (1973)](https://doi.org/10.1137/0710036)；可分离非线性最小二乘背景 |
| [几何云台解算](../autoaim-algorithms/GEOMETRIC_GIMBAL.md) | 把目标三维坐标减掉云台偏移后，直接用 `atan2` 算出目标视线 yaw / pitch 角 | 已接入 `gimbal` 位置模式 | [S. Hutchinson et al. (1996)](https://doi.org/10.1109/70.538972)；视觉伺服背景 |
| [云台 PID](../autoaim-algorithms/GIMBAL_PID.md) | 用目标角速度做前馈、角度误差做反馈，输出云台角速度指令并避免跨 ±π 绕远路 | 已接入 `gimbal_pid` 速度模式 | [K. J. Åström & T. Hägglund (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)；理论背景 |
| [云台 MPC](../autoaim-algorithms/GIMBAL_MPC.md) | 把云台速度环的滞后建进一阶离散模型，结合未来 0.2 s 预测轨迹求盒约束最优角速度 | 已接入 `gimbal_mpc` 速度模式 | [D. Q. Mayne et al. (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)；理论背景 |
| [弹道云台](../autoaim-algorithms/GIMBAL_BALLISTIC.md) | 同时计入发射延迟、飞行时间与重力下坠，数值求解低弧拦截方向并输出发射许可建议 | 已接入 `gimbal_ballistic` 位置模式 | [Projectile motion](https://en.wikipedia.org/wiki/Projectile_motion)；无阻力抛体几何背景 |

## 接入与验收边界

请始终区分四个层次：**论文原系统**、**仓库保留的上游代码**、**本项目原生适配产品**、**你的实车验证结果**。尤其是三种 LIO 都经过了统一的原生适配接口，不要仅凭名字假设所有上游特性都已照搬。完整实验方法见[建模验证](VALIDATION.md)，已有文献与本地 PDF 汇总见[论文索引](../research/PAPERS.md)。
