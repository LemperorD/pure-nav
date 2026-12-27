# 模块论文索引

原始整理：2026-11-21；2026-12-02 补充算法独立教程与理论文献入口。以本仓库模块 README、源码注释及依赖来源为依据；
“已接入”表示本工程确实构建对应内核，不表示复现论文的完整系统或性能。
PDF 为作者公开预印本、出版社开放版本或上游仓库自带版本，版权归原作者/出版社。

| 模块 / 引用层级 | 论文 | 本地 PDF | 来源与仓库依据 |
| --- | --- | --- | --- |
| Point-LIO，已接入滤波内核 | Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry (2023) | [point-lio.pdf](papers/point-lio.pdf) | [作者预印本](https://github.com/hku-mars/Point-LIO/files/10989136/Point-LIO_preprint.pdf)；`src/navigation/slam/Point-LIO/README.md`，DOI 10.1002/aisy.202200459 |
| Faster-LIO，已接入滤波内核 | Faster-LIO: Lightweight Tightly Coupled Lidar-Inertial Odometry Using Parallel Sparse Incremental Voxels (2022) | [faster-lio.pdf](papers/faster-lio.pdf) | 上游自带 `src/navigation/slam/faster-lio/doc/faster-lio.pdf`；DOI 10.1109/LRA.2022.3152830 |
| Super-LIO，已接入 ESKF 内核 | Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy (2026) | [super-lio.pdf](papers/super-lio.pdf) | [arXiv](https://arxiv.org/abs/2509.05723)；`src/navigation/slam/Super-LIO/README.md`，DOI 10.1109/LRA.2026.3653372 |
| M-detector，已接入原生运动分割与体素聚类 | Moving event detection from LiDAR point streams (2024) | [m-detector.pdf](papers/m-detector.pdf) | [出版社 PDF](https://www.nature.com/articles/s41467-023-44554-8.pdf)；`src/navigation/perception/M-detector/README.md`，DOI 10.1038/s41467-023-44554-8 |
| ROG-Map，本次接入概率占据内核 | ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning (IROS 2024) | [rog-map.pdf](papers/rog-map.pdf) | [作者 PDF](https://renyunfan.cn/papers/2024iros_rog.pdf)、[arXiv](https://arxiv.org/abs/2302.14819)；`src/navigation/perception/ROG-Map/README.md` |
| JPS，自有实现的算法基础 | Online Graph Pruning for Pathfinding on Grid Maps (2011) | [jps.pdf](papers/jps.pdf) | [作者 PDF](https://users.cecs.anu.edu.au/~dharabor/data/papers/harabor-grastien-aaai11.pdf)；`src/navigation/planner/jps`，依据算法识别补充，原源码未给完整书目 |
| JPS 障碍代价，注释显式提及 | Theta*: Any-Angle Path Planning on Grids (2010) | [theta-star.pdf](papers/theta-star.pdf) | [arXiv](https://arxiv.org/abs/1401.3843)；`src/navigation/planner/jps/src/detail/jps_obstacle.cpp` 的 Theta* 注释。该注释中的代价公式尚未逐式核对，不代表实现了 Theta* 搜索 |
| Point-LIO / Faster-LIO 的 IKFoM 依赖 | Kalman Filters on Differentiable Manifolds (2021) | [ikfom.pdf](papers/ikfom.pdf) | [arXiv](https://arxiv.org/abs/2102.03804)、[官方 IKFoM](https://github.com/hku-mars/IKFoM)；两种 SLAM 下的 IKFoM 滤波实现 |
| IKFoM 的 MTK 依赖，源码显式引用 | Integrating Generic Sensor Fusion Algorithms with Sound State Representations through Encapsulation of Manifolds (2011) | [manifold-toolkit.pdf](papers/manifold-toolkit.pdf) | [arXiv](https://arxiv.org/abs/1107.1119)；Point-LIO 的 `mtk/types/*.hpp` 文件头，以及 Faster-LIO / Fast-LIO2 共享的 `ikfom` 流形工具 |
| Faster-LIO 的上游算法背景 | FAST-LIO2: Fast Direct LiDAR-Inertial Odometry (2022) | [fast-lio2.pdf](papers/fast-lio2.pdf) | [arXiv](https://arxiv.org/abs/2107.06829)；`src/navigation/slam/faster-lio/README.MD` 明确说明基于 FAST-LIO2。不是本工程第四个 SLAM 产品 |

## 算法独立教程与新增理论文献

[算法目录与论文阅读路径](../learning/ALGORITHMS.md)提供独立算法文档。每篇附原始论文或明确标注的理论背景，系统区分原论文、保留上游源码、原生接入和实车验收。原生 LIO 共用同步与地图导出。Faster-LIO 和 Point-LIO 使用各自的 iVox，Super-LIO 使用 OctVox。

| 主题 | 文献与链接 | 引用关系 |
|---|---|---|
| Dijkstra | [A Note on Two Problems in Connexion with Graphs (1959)](https://doi.org/10.1007/BF01386390) | 原理对比，未接入产品 |
| A* | [A Formal Basis for the Heuristic Determination of Minimum Cost Paths (1968)](https://ai.stanford.edu/~nilsson/OnlinePubs-Nils/PublishedPapers/astar.pdf) | 原理对比，未接入产品 |
| Hybrid A* | [Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments (2010)](https://doi.org/10.1177/0278364909359210) | 扩展方向，未接入产品 |
| RRT | [Rapidly-Exploring Random Trees: A New Tool for Path Planning (1998)](https://msl.cs.illinois.edu/~lavalle/papers/Lav98c.pdf) | 原理对比，未接入产品 |
| RRT* | [Incremental Sampling-based Algorithms for Optimal Motion Planning](https://arxiv.org/abs/1005.0416) | 原理对比，未接入产品 |
| 高程 | [Robot-Centric Elevation Mapping with Uncertainty Estimates (2014)](https://doi.org/10.3929/ethz-a-010173654) | 背景，不等于本地分位数算法 |
| ESDF | [Voxblox (2017)](https://arxiv.org/abs/1611.03631) | 相关方法，未接入 Voxblox |
| B 样条 | [The Numerical Evaluation of B-Splines (1972)](https://doi.org/10.1093/imamat/10.2.134) | 基函数计算背景 |
| PID | [The Future of PID Control (2001)](https://doi.org/10.1016/S0967-0661(01)00062-4) | 底盘/云台控制理论背景 |
| MPC | [Constrained Model Predictive Control: Stability and Optimality (2000)](https://doi.org/10.1016/S0005-1098(99)00214-9) | 理论背景，不自动继承全部保证 |
| 连通域 | [Sequential Operations in Digital Picture Processing (1966)](https://www.cs.virginia.edu/~jlp/66.sequential.op.pdf) | 颜色 BFS 的相关背景 |
| 神经检测 | [You Only Look Once (CVPR 2016)](https://arxiv.org/abs/1506.02640) | 单阶段检测背景，非当前关键点模型完整来源 |
| IPPE | [Infinitesimal Plane-Based Pose Estimation (2014)](https://doi.org/10.1007/s11263-014-0725-5) | 当前平面板位姿算法 |
| Kalman | [A New Approach to Linear Filtering and Prediction Problems (1960)](https://doi.org/10.1115/1.3662552) | 线性滤波原始理论 |
| EKF | [An Introduction to the Kalman Filter, TR 95-041](https://www.cs.utexas.edu/~pstone/Courses/393Rfall15/readings/Welch%2BBishop-TR-95.pdf) | 整车/前哨自有模型的通用背景 |
| 相位拟合 | [The Differentiation of Pseudo-Inverses and Nonlinear Least Squares Problems Whose Variables Separate (1973)](https://doi.org/10.1137/0710036) | 最小二乘与可分离模型背景，非专属符算法 |
| 云台视线 | [A Tutorial on Visual Servo Control (1996)](https://doi.org/10.1109/70.538972) | 通用视觉闭环背景 |

新增条目只提供论文入口，未下载新 PDF；本地文件列表和校验和保持原有范围。

## 引用边界

- `common/bspline`、`perception/terrain`、全向 PID、simple_decision、IMU 六面标定、
  驱动、共享内存和 UI 在现有自有源码/README 中未发现明确论文书目；不把通用
  B 样条、PID 或体素处理直接归因于某一篇规划论文。
- 上游 iVox 附带的 `hilbert.hpp` 显式引用 John Skilling,
  *Programming the Hilbert curve* (2004)，[DOI](https://doi.org/10.1063/1.1751381)。
  本工程原生 SLAM 未使用该 Hilbert 索引路径；暂未取得可核验的作者开放 PDF，
  因而只记录书目，不以其他文章或网页冒充论文文件。
- `src/thirdparty/acados` 是预留子模块，其 README 提供
  [官方引用页](https://docs.acados.org/citing/)，当前构建脚本不构建 acados，
  当前底盘与云台已经有原生 MPC 产品，但它们不依赖 acados；不把该子模块论文列为产品直接实现依据。
- 未递归收集论文参考文献、SDK/GUI 通用依赖的全部文献，也不收集仅在示例和
  数据集链接中出现、未被本工程使用的其他算法。

`SHA256SUMS` 用于核对本目录实际 PDF 内容。
