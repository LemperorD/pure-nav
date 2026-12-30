# 规划产品

与 SLAM 一致，公共入口为 `nav_common/planner.hpp` 中的
`pure::planner::makeFactoryFor(algorithm)`；自动读取对应算法目录中的 `config.yaml`，
不依赖进程工作目录。工厂加载、校验并保存配置快照，每次创建独立、未初始化的
`core::IPlan` 产品。装配层负责调用 `init()`，之后按 `getFreq()` 调度。

```cpp
#include "nav_common/planner.hpp"
auto factory = pure::planner::makeFactoryFor("grid_esdf_ego");
auto product = factory->createTypedProduct();
product->init();
auto& planner = dynamic_cast<pure::core::IPlan&>(*product);
auto global = planner.globalPlan(input);
auto local = planner.localPlan(input, global);
```

链接 `pure_nav_planner` 即可获得公共头及 core 接口。
`nav_common/planner` 提供工厂、配置和构建入口，算法实现放在
[`src/navigation/planner`](../../planner/) 下的 `pct/`、`astar/`、`jps/`、`grid_local/`、
`ego_planner/`、`minco/`、`neupan/` 和 `mppi/`。
全局样条使用[感知层的二维距离变换](../../perception/grid_esdf/)，输入由规划器按车体能力生成的通行栅格。
B 样条优化位于 `src/common/bspline`，由公共库 `pure_nav_bspline` 提供，
规划器仅依赖该库；其他模块可独立链接复用。

- `algorithm: grid_esdf_ego`（默认）：二维 JPS + 二维 ESDF 全局优化，
  三维占据与动态障碍约束下的 EGO 风格局部规划，不构建局部 ESDF。
  [设计、适配边界及仿真记录](../../../../assets/docs/navigation/GRID_ESDF_EGO.md)。
- `algorithm: grid_esdf_minco`：复用同一全局规划和局部 JPS 引导路径。在 XY 平面
  求解五次 MINCO s=3 多项式，以测得的平面速度衔接起点，末端速度为零。固定引导点，
  按速度上限调整各段时间，输出最多两秒的轨迹前缀、解析速度及地形高度。三维占据
  或动态障碍检查未通过时回退到通过碰撞检查的 EGO 路径。
  [求解、适配边界与原版对照](../../../../assets/docs/planning-algorithms/MINCO.md)。
- `algorithm: grid_esdf_minco_opt`（实验）：在 `grid_esdf_minco` 的局部引导上移植
  HERO 2026 的两阶段 MINCO 优化器，联合调整中间路点位置与分段时间，代价包含
  ESDF 避障、速度、加速度、平滑性和时间项。候选轨迹仍需通过现有三维占据、动态
  障碍和速度复核；优化失败、超限或复核不通过时回退到固定引导点 MINCO 和 EGO。
  [ESDF/时间联合优化说明](../../../../assets/docs/planning-algorithms/MINCO.md#esdf-时间联合优化后端)。
- `algorithm: grid_esdf_neupan`（实验）：复用全局规划及局部 JPS 引导。
  C++ 产品在 `init()` 启动独立的 NeuPAN CPU 求解进程，输出局部位置与平移速度。
  首次使用执行 `bash scripts/autoBuild.sh project --neupan`，其他规划器无需此依赖。
  运行仿真时传入 `--planner grid_esdf_neupan`。求解或复核失败时不切换算法。
  [接口、适配边界和 Gazebo 对比](../../../../assets/docs/navigation/NEUPAN.md)。
- `algorithm: grid_esdf_mppi`（实验）：原生 C++ 全向局部规划器。局部 JPS 引导采样，
  用二维距离场给贴障轨迹加代价，输出 20 段各 0.1 s 的平移指令。复核失败时停车。
  仿真使用 `--planner grid_esdf_mppi`。详见 [MPPI 参数与验证](../../../../assets/docs/planning-algorithms/MPPI.md)。
- `algorithm: pct`（实验）：按 [PCT Planner](https://github.com/byangw/PCT_planner)
  的点云断层思路实现原生 C++ 全局搜索。直接消费 `TerrainMap` 的地表与三维体素，
  省去离线 PCD 转换。局部沿用 EGO 和三维动态障碍复核，未移植上游轨迹优化器。
- `algorithm: astar`：八邻域 A*，全局与局部保留逐格路径点。直行/对角边长分别
  为 1 和 √2，使用 octile 启发式；两个正交邻格均安全才允许对角移动。
- `algorithm: astar_bspline`：全局 A*；局部 A* 后复用 B 样条优化。逐格输出
  避免 JPS 跳点过少导致跳过平滑；少于 8 点时保留原路径。平滑后逐段复核
  车体足迹，失败则回退到已验证的 A* 路径。
- `algorithm: jps`：全局、局部均使用 JPS。
- `algorithm: jps_bspline`：全局 JPS；局部针对最新地形重新规划后进行 B-spline
  平滑。平滑结果复核失败则回退到已通过检查的 JPS 路径。
- 配置拒绝未知键、重复键、未知算法、非有限值及非法范围。
- 输入使用 core 的 `PlanningInput`，输出关联任务、地形序号和会话的 `Trajectory`。
  生命周期未初始化时抛异常；业务输入无效时返回未就绪轨迹。

当前二维后端支持 GoTo、ReturnToSupply 和 Hold。Patrol 序列、Passage/Overhang
及多层通行尚不支持，会返回 Unsafe。仅放行有支撑、证据有效且明确可通行的
Flat/Slope/Step 格子；净高、台阶、落差、坡度均复核车体能力。以车体外接圆的
包围方形检查足迹，并采用上下坡和横坡限制中的最小值，因此会保守拒绝部分
窄通道和方向相关的坡面。`clearance_m: +inf` 可表示已确认上方开放，NaN 不放行。
规划不会从未知地形推断通路。

独立构建及验证（Eigen3、yaml-cpp）：

```sh
cmake -S . -B build-motion -DPURE_NAV_MOTION_ONLY=ON
cmake --build build-motion -j4
ctest --test-dir build-motion --output-on-failure
```

JPS 参数位于 `backends/jps/config.yaml`，JPS+B 样条参数位于 `backends/jps_bspline/config.yaml`。
A* 参数分别位于 `backends/astar/config.yaml` 和 `backends/astar_bspline/config.yaml`。
各搜索算法使用地形生成的可通行掩码，A* 按几何长度优化，不对软代价加权。
路径间距取决于地图分辨率（直行一格、对角 √2 格），`smoothing_samples` 控制
平滑输出采样数；A* 不会自动改变地图分辨率。

在 `config/navigation.yaml` 中设置 `algorithms.planner: astar_bspline` 即可启用。
仿真可用 `bin/pure_nav_sim_navigation --planner astar_bspline`，或通过
`scripts/runSimulation.sh --planner astar_bspline` 启动，默认使用 `grid_esdf_ego`。
试用 MINCO 时将 `algorithms.planner` 设为 `grid_esdf_minco` 或
`grid_esdf_minco_opt`，或在仿真命令中传入同名 `--planner` 参数。巡航速度配置位于
`backends/grid_esdf_minco/config.yaml` 和
`backends/grid_esdf_minco_opt/config.yaml`。

进程只填写算法名；`makeFactory(path)` 保留供模块单独调试与测试使用。

## 障碍重叠脱困

`pure_nav_sim_navigation` 对所有规划器使用同一套
[卡滞脱困状态机](../../../simulation/README.md#卡滞脱困与重规划)。
常规 `grid_esdf_ego` 局部规划仍会在车体三维包络重叠或未知时停车。

对直接调用 `astar` / `astar_bspline` / `jps` / `jps_bspline` 的旧规划链路，
当车体膨胀包络与已知障碍重叠时，规划器按障碍重叠势场的外法线搜索最多 1 m
的退出直线。只允许经过起点已经重叠的障碍格，重叠深度逐采样不增加；未知、坑洞、
不合格坡面、无支撑、过期地形及不存在安全出口时保持不安全状态。
全局、局部轨迹用 `recovering=true` 标记，网页显示“低速脱困”。

PID/MPC 控制器均基于最新地形重算退出方向，限制平移速度至 0.12 m/s、角速度为零，
并将整段命令有效时间内的位移限制在已验证退出线内。一次脱困最多 8 s、累计离起点
不超过 1 m；持续无进展则停车，退出障碍包络后恢复常规规划。任务取消、失定位或
轨迹/地形租约失效仍输出无效零速。这不替代正常路径的足迹与扫掠检查。

## PCT 使用与边界

在 `config/navigation.yaml` 设置 `algorithms.planner: pct`，或运行以下仿真。
参数位于 [backends/pct/config.yaml](backends/pct/config.yaml)。其中
`smoothing_samples` 为公共配置兼容字段，PCT 全局搜索保留逐格高程。

```bash
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --planner pct --goal -3.8 3.5 --duration 10 --fast --require-arrival
bin/pure_nav_sim_navigation --config assets/simulation/mujoco/step_chassis/navigation.yaml \
  --planner pct --goal 0.6 -2.3 --duration 25 --fast --require-arrival
ctest --test-dir build -R 'pct' --output-on-failure
```

每个可通行地表格按世界坐标覆盖体素列。连续空闲区间必须有明确占据支撑，
未知或混合证据会截断净空。八邻域 A* 按三维距离、地表通行代价与低净空惩罚
选路，只有净空重叠且高差满足台阶或坡度能力的相邻层可以连通。起终点 Z
使用足底高程。缺少体素、快照过期或会话不符时拒绝移动规划。

同一 XY 的不同层共享地表语义与通行代价。全局可搜索跨层路线，局部只接受
当前地表可表达的路线，跨层执行需要感知和控制链提供对应层的支撑证据。
`nav_pct` 的合成双层场景覆盖同 XY 上下楼、断开台阶、净空不足及错层拒绝。
Gazebo 和 MuJoCo 使用单层真值地形，结果见
[仿真记录](../../../../assets/docs/guides/SLAM_DEBUGGING.md)。
