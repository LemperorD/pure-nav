# 模块论文索引

整理日期：2026-11-21。以本仓库模块 README、源码注释及依赖来源为依据；
“已接入”表示本工程确实构建对应内核，不表示复现论文的完整系统或性能。
PDF 为作者公开预印本、出版社开放版本或上游仓库自带版本，版权归原作者/出版社。

| 模块 / 引用层级 | 论文 | 本地 PDF | 来源与仓库依据 |
| --- | --- | --- | --- |
| Point-LIO，已接入滤波内核 | Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry (2023) | [point-lio.pdf](papers/point-lio.pdf) | [作者预印本](https://github.com/hku-mars/Point-LIO/files/10989136/Point-LIO_preprint.pdf)；`src/navigation/slam/Point-LIO/README.md`，DOI 10.1002/aisy.202200459 |
| Faster-LIO，已接入滤波内核 | Faster-LIO: Lightweight Tightly Coupled Lidar-Inertial Odometry Using Parallel Sparse Incremental Voxels (2022) | [faster-lio.pdf](papers/faster-lio.pdf) | 上游自带 `src/navigation/slam/faster-lio/doc/faster-lio.pdf`；DOI 10.1109/LRA.2022.3152830 |
| Super-LIO，已接入 ESKF 内核 | Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System with a Compact Mapping Strategy (2026) | [super-lio.pdf](papers/super-lio.pdf) | [arXiv](https://arxiv.org/abs/2509.05723)；`src/navigation/slam/Super-LIO/README.md`，DOI 10.1109/LRA.2026.3653372 |
| M-detector，仅保留上游源码，尚未构建接入 | Moving event detection from LiDAR point streams (2024) | [m-detector.pdf](papers/m-detector.pdf) | [出版社 PDF](https://www.nature.com/articles/s41467-023-44554-8.pdf)；`src/navigation/perception/M-detector/README.md`，DOI 10.1038/s41467-023-44554-8 |
| ROG-Map，本次接入概率占据内核 | ROG-Map: An Efficient Robocentric Occupancy Grid Map for Large-scene and High-resolution LiDAR-based Motion Planning (IROS 2024) | [rog-map.pdf](papers/rog-map.pdf) | [作者 PDF](https://renyunfan.cn/papers/2024iros_rog.pdf)、[arXiv](https://arxiv.org/abs/2302.14819)；`src/navigation/perception/ROG-Map/README.md` |
| JPS，自有实现的算法基础 | Online Graph Pruning for Pathfinding on Grid Maps (2011) | [jps.pdf](papers/jps.pdf) | [作者 PDF](https://users.cecs.anu.edu.au/~dharabor/data/papers/harabor-grastien-aaai11.pdf)；`src/navigation/planner/jps`，依据算法识别补充，原源码未给完整书目 |
| JPS 障碍代价，注释显式提及 | Theta*: Any-Angle Path Planning on Grids (2010) | [theta-star.pdf](papers/theta-star.pdf) | [arXiv](https://arxiv.org/abs/1401.3843)；`src/navigation/planner/jps/src/detail/jps_obstacle.cpp` 的 Theta* 注释。该注释中的代价公式尚未逐式核对，不代表实现了 Theta* 搜索 |
| Point-LIO / Faster-LIO 的 IKFoM 依赖 | Kalman Filters on Differentiable Manifolds (2021) | [ikfom.pdf](papers/ikfom.pdf) | [arXiv](https://arxiv.org/abs/2102.03804)、[官方 IKFoM](https://github.com/hku-mars/IKFoM)；两种 SLAM 下的 IKFoM 滤波实现 |
| IKFoM 的 MTK 依赖，源码显式引用 | Integrating Generic Sensor Fusion Algorithms with Sound State Representations through Encapsulation of Manifolds (2011) | [manifold-toolkit.pdf](papers/manifold-toolkit.pdf) | [arXiv](https://arxiv.org/abs/1107.1119)；Point-LIO / Faster-LIO 的 `mtk/types/*.hpp` 文件头 |
| Faster-LIO 的上游算法背景 | FAST-LIO2: Fast Direct LiDAR-Inertial Odometry (2022) | [fast-lio2.pdf](papers/fast-lio2.pdf) | [arXiv](https://arxiv.org/abs/2107.06829)；`src/navigation/slam/faster-lio/README.MD` 明确说明基于 FAST-LIO2。不是本工程第四个 SLAM 产品 |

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
  控制工厂也未接入 MPC；不列为当前导航算法论文。
- 未递归收集论文参考文献、SDK/GUI 通用依赖的全部文献，也不收集仅在示例和
  数据集链接中出现、未被本工程使用的其他算法。

`SHA256SUMS` 用于核对本目录实际 PDF 内容。
