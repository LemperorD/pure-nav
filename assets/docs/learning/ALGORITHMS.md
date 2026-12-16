# 算法目录与论文阅读路径

这里将每个主要算法单独成篇。系统总览用于理解模块如何协作，算法详解用于理解变量、假设、方程、流程、参数和失败条件。先读[数学建模](MODELING.md)，再选择你的学习路径。

## 怎样读一篇算法文档

每篇先列论文/作者资料与引用关系，然后列原样参数名、默认值及调参概要，再定义输入输出，最后推导原理并说明参数进入哪一条方程。先确认实现状态和配置来源，避免把上游未接入参数填入本仓库 YAML。

**实现状态**分为已接入产品、已有内核但仍需适配、仅上游源码、以及未接入的原理对比。**引用关系**分为原始算法论文、理论背景与工程文档。自有几何模型没有专属公开论文时，明确引用通用方法，不编造一一对应的论文。

正文和公式随离线 HTML 内嵌。论文链接需要联网；仓库已有 PDF 同时提供本地链接。没有本地文件的论文不会显示虚假的“离线 PDF”入口，出版页可能需要权限。

## 参数命名与复现要求

- 上游参数保留大小写、下划线和原始拼写；配置层级与 C++ 成员分开标注。
- 本仓库已改名的适配键用映射表对应上游，不为文档统一术语而改代码。
- 论文数学符号不自动等于代码变量；没有核验的作者实现时，明确标为教学符号或自有实现。
- 表中默认值取自随附配置/头文件，设备、数据集、离散化与预处理改变后需重新验证，不能直接宣称复现论文结果。
- 调参必须同时记录输入单位/参考系、噪声定义、输出误差、失效样例和耗时。

## 推荐顺序

- 导航：LIO 总览 → 三种定位后端 → 地图表示 → 历史体素/高程/ROG-Map → A* 与 JPS → B 样条 → 底盘 PID/MPC。
- 自瞄：成像与关键点 → PnP/IPPE → 恒速卡尔曼 → 整车/前哨/大小符模型 → 几何云台 → 云台 PID/MPC。
- 扩展设计：先理解当前输入合同缺少什么，再读 ESDF、Hybrid A*、RRT/RRT*；这些条目不是可直接启用的产品。

## 定位算法

| 独立文档 | 当前状态 | 论文入口及关系 |
|---|---|---|
| [Point-LIO：逐点时序与惯性融合](../slam-algorithms/POINT_LIO.md) | 已接入 24 维 input-state 内核 | [D. He et al., Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry (2023)](https://doi.org/10.1002/aisy.202200459)；原始算法论文；先读状态设计与时间组织，再读实验。 |
| [Faster-LIO：紧耦合滤波与 iVox 的边界](../slam-algorithms/FASTER_LIO.md) | 已接入迭代误差状态滤波内核 | [C. Bai et al., Faster-LIO: Lightweight Tightly Coupled Lidar-Inertial Odometry Using Parallel Sparse Incremental Voxels (2022)](https://doi.org/10.1109/LRA.2022.3152830)；原始论文；地图加速与滤波模型分开阅读。 |
| [Super-LIO：误差状态滤波与紧凑地图](../slam-algorithms/SUPER_LIO.md) | 已接入 ESKF 内核 | [L. Wang et al., Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy](https://arxiv.org/abs/2509.05723)；作者预印本；期刊信息见页面。 |

## 感知算法

| 独立文档 | 当前状态 | 论文入口及关系 |
|---|---|---|
| [历史体素累积：PersistentVoxelMap](../perception-algorithms/PERSISTENT_VOXEL.md) | 已有地形算法内核 | [P. Fankhauser et al., Robot-Centric Elevation Mapping with Uncertainty Estimates (2014)](https://doi.org/10.3929/ethz-a-010173654)；相关地形建模背景；本文代表点累积不是该文不确定度融合算法。 |
| [局部高程与障碍高度：PerFrameHeightMap](../perception-algorithms/HEIGHT_MAP.md) | 已有地形算法内核 | [P. Fankhauser et al., Robot-Centric Elevation Mapping with Uncertainty Estimates (2014)](https://doi.org/10.3929/ethz-a-010173654)；高程地图与不确定度建模背景；当前分位数内核不是论文融合方法的复现。 |
| [ROG-Map：概率占据与滑动局部地图](../perception-algorithms/ROG_MAP.md) | 已原生接入概率占据内核 | [Y. Ren et al., ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning](https://arxiv.org/abs/2302.14819)；原始算法；重点阅读局部地图管理与增量膨胀。 |
| [M-detector：基于遮挡关系的运动事件检测](../perception-algorithms/M_DETECTOR.md) | 已原生接入，自主模式可选 | [H. Wu et al., Moving Event Detection from LiDAR Point Streams (2024)](https://www.nature.com/articles/s41467-023-44554-8)；原始论文，注意出版页提供的更正链接。 |
| [ESDF：距离查询与梯度避障](../perception-algorithms/ESDF.md) | 全局样条使用二维通行距离场，ROG-Map 提供可选三维距离调试切片 | [H. Oleynikova et al., Voxblox: Incremental 3D Euclidean Signed Distance Fields for On-Board MAV Planning (2017)](https://arxiv.org/abs/1611.03631)；相关距离场方法。 |

## 规划算法

| 独立文档 | 当前状态 | 论文入口及关系 |
|---|---|---|
| [Dijkstra：非负代价图上的最短路](../planning-algorithms/DIJKSTRA.md) | 原理对比，未提供独立产品 | [E. W. Dijkstra, A Note on Two Problems in Connexion with Graphs (1959)](https://doi.org/10.1007/BF01386390)；原始最短路论文。 |
| [A*：用启发式引导图搜索](../planning-algorithms/A_STAR.md) | 原理对比，未提供独立产品 | [P. E. Hart, N. J. Nilsson & B. Raphael, A Formal Basis for the Heuristic Determination of Minimum Cost Paths (1968)](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf)；作者机构托管的原始论文。 |
| [JPS：跳点剪枝与地形代价](../planning-algorithms/JPS.md) | 已接入自有二维实现 | [D. Harabor & A. Grastien, Online Graph Pruning for Pathfinding on Grid Maps (2011)](https://users.cecs.anu.edu.au/~dharabor/data/papers/harabor-grastien-aaai11.pdf)；原始 JPS 论文，先确认剪枝假设。 |
| [B 样条优化：从 JPS 路径到平滑曲线](../planning-algorithms/BSPLINE.md) | 公共库与 jps_bspline 产品已接入 | [M. G. Cox, The Numerical Evaluation of B-Splines (1972)](https://doi.org/10.1093/imamat/10.2.134)；基函数递推的数学基础，不是当前规划产品的完整来源声明。 |
| [EGO-Planner 地面适配](../navigation/GRID_ESDF_EGO.md) | 默认局部后端使用三次 B 样条反弹平滑 | [Zhou 等，EGO-Planner](https://arxiv.org/abs/2008.08835) |
| [MINCO 地面局部轨迹](../planning-algorithms/MINCO.md) | 可选局部后端使用五次最小 jerk 系数求解 | [Wang 等，GCOPTER](https://arxiv.org/abs/2103.00190) |
| [Hybrid A*：把朝向和运动学放进搜索](../planning-algorithms/HYBRID_A_STAR.md) | 扩展方向，未接入 | [D. Dolgov et al., Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments (2010)](https://doi.org/10.1177/0278364909359210)；相关原始工作，注意车辆模型与本车差异。 |
| [RRT：在连续空间随机扩展可行树](../planning-algorithms/RRT.md) | 原理对比，未接入 | [S. M. LaValle, Rapidly-Exploring Random Trees: A New Tool for Path Planning (1998)](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf)；作者机构托管技术报告。 |
| [RRT*：用重连逐步改善采样路径](../planning-algorithms/RRT_STAR.md) | 原理对比，未接入 | [S. Karaman & E. Frazzoli, Incremental Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/abs/1005.0416)；RRT* 的原始理论工作。 |

## 底盘控制算法

| 独立文档 | 当前状态 | 论文入口及关系 |
|---|---|---|
| [全向底盘 PID：轨迹误差到车体系速度](../control-algorithms/OMNI_PID.md) | 已接入 omni_pid 产品 | [K. J. Åström & T. Hägglund, The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)；PID 设计与局限的理论背景；当前产品不是论文完整控制系统的复现。 |
| [底盘 MPC：有限时域轨迹跟踪](../control-algorithms/BASE_MPC.md) | 已接入 mpc 产品 | [D. Q. Mayne et al., Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)；约束 MPC 的理论背景；递归可行性与稳定性需要额外假设，当前产品未因此宣称满足全部条件。 |

## 自瞄算法

| 独立文档 | 当前状态 | 论文入口及关系 |
|---|---|---|
| [颜色连通域检测：从 RGB 到目标候选框](../autoaim-algorithms/COLOR_DETECTOR.md) | 已接入原型 color_detector | [A. Rosenfeld & J. L. Pfaltz, Sequential Operations in Digital Picture Processing (1966)](https://www.cs.virginia.edu/~jlp/66.sequential.op.pdf)；作者机构托管论文；连通区域处理的历史背景，当前实现为简单 BFS。 |
| [神经网络关键点检测：模型契约与 NMS](../autoaim-algorithms/ARMOR_NETWORK.md) | 装甲板与符网络检测产品已接入 | [J. Redmon et al., You Only Look Once: Unified, Real-Time Object Detection (CVPR 2016)](https://arxiv.org/abs/1506.02640)；单阶段检测的原始背景；不是当前关键点模型的完整来源。 |
| [PnP / IPPE：平面关键点到三维位姿](../autoaim-algorithms/PNP_IPPE.md) | 已用于装甲板几何估计 | [T. Collins & A. Bartoli, Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5)；当前所用平面位姿算法的原始论文。 |
| [恒速卡尔曼：位置、速度与短期预测](../autoaim-algorithms/CONSTANT_VELOCITY.md) | 已接入 constant_velocity 原型 | [R. E. Kalman, A New Approach to Linear Filtering and Prediction Problems (1960)](https://doi.org/10.1115/1.3662552)；线性滤波的原始理论。 |
| [整车 EKF：双半径四装甲板模型](../autoaim-algorithms/VEHICLE_EKF.md) | 已接入 vehicle_ekf 产品 | [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)；EKF 的通用理论与推导背景，不是此 11 维车模的原始论文。 |
| [前哨站 EKF：固定中心三板旋转](../autoaim-algorithms/OUTPOST_EKF.md) | 已接入 outpost 产品 | [G. Welch & G. Bishop, An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf)；通用 EKF 方法背景；三板几何是本仓库模型。 |
| [小符预测：三维圆平面与线性相位](../autoaim-algorithms/RUNE_SMALL.md) | 已接入 rune_small 产品 | [G. H. Golub & V. Pereyra, The Differentiation of Pseudo-Inverses and Nonlinear Least Squares Problems Whose Variables Separate (1973)](https://doi.org/10.1137/0710036)；线性/可分离最小二乘背景；当前线性相位为仓库自有模型，不是论文中的能量机关算法。 |
| [大符预测：积分正弦相位与频率搜索](../autoaim-algorithms/RUNE_LARGE.md) | 已接入 rune_large 产品，真实回放仍需验收 | [G. H. Golub & V. Pereyra, The Differentiation of Pseudo-Inverses and Nonlinear Least Squares Problems Whose Variables Separate (1973)](https://doi.org/10.1137/0710036)；可分离非线性最小二乘的理论背景；本文网格搜索与 IRLS 是当前实现策略。 |
| [几何云台解算：三维位置到视线角度](../autoaim-algorithms/GEOMETRIC_GIMBAL.md) | 已接入 gimbal 位置模式 | [S. Hutchinson, G. D. Hager & P. I. Corke, A Tutorial on Visual Servo Control (1996)](https://doi.org/10.1109/70.538972)；视觉几何到反馈闭环的背景；本页视线 atan2 是通用几何，未声称实现论文全部视觉伺服。 |
| [云台 PID：角速度前馈与反馈阻尼](../autoaim-algorithms/GIMBAL_PID.md) | 已接入 gimbal_pid 速度模式 | [K. J. Åström & T. Hägglund, The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4)；PID 设计背景；本页双轴参考前馈和重置合同以代码为准。 |
| [云台 MPC：一阶速度环与盒约束 QP](../autoaim-algorithms/GIMBAL_MPC.md) | 已接入 gimbal_mpc 速度模式 | [D. Q. Mayne et al., Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9)；有限时域约束控制背景；当前有限迭代、未收敛拒绝与模型假设需单独验证。 |
| [弹道云台：拦截时间、发射方向与发射许可](../autoaim-algorithms/GIMBAL_BALLISTIC.md) | 已接入 gimbal_ballistic 位置模式 | [Projectile motion](https://en.wikipedia.org/wiki/Projectile_motion)；恒定重力无阻力抛体背景；发射许可、枪口偏移和实车命中率仍是仓库扩展边界。 |

## 接入与验收

论文的原系统、保留的上游代码、原生适配产品和实车运行结果是四个层次。特别是当前三种 LIO 的原生地图都经过统一适配，不应根据产品名称推断完整复现 iVox 或 OctVox。完整验收路径见[建模验证](VALIDATION.md)，已有文献与本地文件见[论文索引](../research/PAPERS.md)。
