# RoboMaster 哨兵导航开源方案对照与迁移

2026-12-16。调研对象为本地两份 2026 赛季哨兵导航代码：

| 仓库 | 本地路径 | 核对提交 |
| --- | --- | --- |
| HERO 2026 哨兵导航 | `/home/ld/HERO_2026_Sentry_NAV` | `d96408c` |
| BIT 哨兵导航 | `/home/ld/navi_minco_bit` | `8288b75` |
| 本仓库起点 | `/home/ld/pure-nav` | `aabd892` |

本轮工作在 `feat/sentry-nav-migration` 分支进行。以下功能判断只针对导航算法和
纯 C++ 框架的迁移可行性，不评价原工程的实车调参或比赛成绩。

## 1. 功能对照

| 能力 | HERO 2026 | BIT navi_minco_bit | pure-nav 现状与本轮处理 |
| --- | --- | --- | --- |
| 定位 | Point-LIO 等 | Point-LIO | 已有 Point-LIO、Super-LIO、Faster-LIO，未迁移 |
| 占据地图 | dog_map / fast_layer | ROG-Map、ProjectionLayer、先验保守合并 | 已有 ROG-Map 三维占据与 ESDF；规划用先验地图尚未接入 |
| 全局规划 | Nav2 costmap + A*/SMAC | PRIORMAP/EXPLORATION 双模式，A*/SMAC | 已有 A*、JPS、B 样条和网格 ESDF 全局优化 |
| 局部规划 | 两阶段 MINCO smoother（ESDF、动力学、时间） | MINCO 联合优化、走廊、Yaw 优化、热启动 | 已有固定引导点 MINCO；本轮迁移并适配两阶段优化器 |
| 控制 | acados 全状态 MPC（P/V/A/J、Yaw） | 100 Hz SE(2) MPC、加速度约束、杆臂/时延补偿 | 已有 acados 全向 MPC；仍是速度层模型，未迁移加速度前馈 |
| 恢复/等待 | `is_stuck`、自由空间后退、行为树等待/回退 | FSM + 失败恢复、ESDF 梯度推离、隧道超时后退 | 已有几何重叠卡滞脱困；缺少规划失败等待和任务级回退 |
| 决策 | BehaviorTree.CPP 比赛策略树、追击/能量机关/优先级 | BehaviorTree.CPP 导航、战术、姿态、资源树 | 仅目标回调与 Web 任务信箱，无行为树策略层 |
| 数据融合 | 双雷达融合、雷达与视觉自瞄融合 | 双雷达驱动与 Point-LIO | 当前为单 Livox 输入；仿真只有一个 MID360 |
| 工具 | 云台雷达外参圆拟合标定 | PCD 转 ESDF/PGM/高程，性能 CSV | 本轮未迁移标定和离线转换工具 |

两份参考实现的共同特点是：感知使用滑动局部地图和距离场，规划使用带时间参数
的 MINCO，控制使用 MPC，恢复逻辑和比赛策略通过行为树或状态机统一调度。
pure-nav 在定位、占据地图、全局搜索、MPC 和仿真验证上已具备对应能力，差距
主要在局部轨迹优化、先验地图规划、策略层和面向窄通道的专用行为。

## 2. 本轮迁移

### 2.1 两阶段 ESDF/时间联合 MINCO

新增独立规划后端 `grid_esdf_minco_opt`，不替换默认的 `grid_esdf_ego`。全局
搜索和局部 JPS 引导复用现有链路；局部引导生成后：

1. 按弧长细分引导线，按加速度和巡航速度生成速度剖面，再按均匀时间采样为
   初始优化路点。
2. 第一阶段以放宽的避障和动力学权重运行 L-BFGS，第二阶段收紧 ESDF 安全
   距离、速度和加速度代价，联合调整中间路点位置和分段时间。
3. 纯速度状态接口拿不到真实加速度，因此在低速起点增加沿引导方向的加速度
   前馈。这是对 HERO 轨迹投影热启动的无状态近似，高速时归零。
4. 优化结果继续经过原有三维占据、动态障碍扫掠、地形足迹、线段和巡航速度
   复核；优化失败、超限或复核失败时回退到固定引导点
   `grid_esdf_minco`，再失败使用 EGO 几何回退。

实现位于
[`minco_opt.cpp`](../../../src/navigation/planner/minco/src/minco_opt.cpp)，
边界接口在
[`minco_opt.hpp`](../../../src/navigation/planner/minco/include/minco/minco_opt.hpp)，
配置在
[`grid_esdf_minco_opt/config.yaml`](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml)。
HERO 上游文件在
[`planner/minco/thirdparty`](../../../src/navigation/planner/minco/thirdparty/README.md)，
保留版权声明。

时间分配沿用 HERO 的梯形速度预处理。对照 BIT 的局部路径处理可以看到，它在
局部前视段末尾保留可达的非零速度，只在接近全局终点时按制动距离降速；本轮
没有迁移这项末速策略，局部轨迹终点仍为零速度，因此距离较远的路线和近终点
减速仍有优化空间。BIT 的转角限速、视线稀疏化和 Yaw 轨迹优化也未迁移，航向
仍由控制器的路径法线和自转模式决定。

### 2.2 对上游 MINCO 代码的审计修正

迁移过程中发现了三处影响接入正确性的上游问题，均已修正并记录在
[thirdparty/README.md](../../../src/navigation/planner/minco/thirdparty/README.md)：

1. `extractSolution()` 用 `exp()` 提取分段时间，而代价函数与反向映射使用
   `forwardT()`/`backwardT()` 的二次映射，导致返回时间与优化时评估的时间不
   一致。现统一使用 `forwardT()`。
2. L-BFGS 失败时上游只打印日志并继续使用当前解。现改为返回失败，由调用方
   回退到已通过碰撞复核的轨迹。
3. 上游 L-BFGS 相对代价收敛阈值 `5e-3` 会让软速度约束尚未收敛就提前停止。
   现收紧到 `1e-6`，并给优化器设置 5% 巡航速度余量。

这些修正说明：参考实现中的优化器不能未经核对就作为数值模块直接复用，至少
要检查时间映射、失败返回和约束容差是否与接入层合同一致。

## 3. 暂不迁移的功能及原因

| 功能 | 判断 |
| --- | --- |
| 先验地图用于规划、EXPLORATION 模式 | pure-nav 当前规划只使用实时地形；已有 `prior_map` 只给定位。需要新增二维地形语义、先验与在线证据的保守合并规则和规划查询合同，工作量较大，留作下一阶段。 |
| 行为树 / 战术决策层 | HERO 与 BIT 的策略依赖裁判系统、场地分区和自瞄状态。pure-nav 当前目标是外部回调和 Web 信箱；需要先定义裁判输入、目标仲裁和失败语义，不能在仿真中只接一个空壳树。 |
| Yaw 轨迹优化、指定区域朝向约束 | pure-nav 的普通/自转航向由控制周期统一决定，引入优化 Yaw 需要扩展 `ChassisMotion` 和控制器参考合同。与现有路径法线、小陀螺模式的交互还需单独验证。 |
| 窄通道/洞口、`Passage`/`Overhang` 通行 | 两份参考实现有隧道超时回退或走廊优化，但没有可直接复用的完整多层通行合同。pure-nav 的规划器目前明确拒绝 Passage；需要方向相关足迹、净空和地形分层支持。 |
| 规划失败等待、任务级回退 | HERO 的 `is_stuck`/自由空间后退和 BIT 的失败恢复可补充 pure-nav 的几何重叠脱困。但 pure-nav 需要先有可测试的任务状态机和阻塞场景；本轮先把局部轨迹质量做稳。 |
| 双雷达融合、雷达与视觉融合 | 依赖硬件、驱动时间同步和相机安装标定；当前仿真只有一个 MID360，无法给出可信的闭环验证。 |
| 全状态 MPC、加速度前馈 | HERO/BIT 的 MPC 将加速度作为控制或参考，pure-nav 的 `TrajectoryPoint` 与 MPC 目前是速度层接口。迁移需要扩展轨迹字段、规划器输出和控制器模型，并重新验证小陀螺与全向控制。 |
| 云台雷达外参标定、PCD 转 ESDF/PGM | 属于离线标定和地图工具，不依赖本轮规划接口。可按后续上车标定流程单独迁移。 |

## 4. 验证

### 4.1 单元测试

`test_grid_ego minco_opt` 检查：

- 3 m 直行引导在障碍距离场作用下向障碍反侧偏移，且无 ESDF 时保持直线；
- 输出起点、时间递增、速度上限和采样间距；
- 与原有 3D 占据、低顶棚/未知拒绝、动态交叉障碍停车恢复用例共用测试；
- 优化失败时回退到固定引导点 MINCO 的路径不会破坏原用例。

完整构建和测试命令：

```bash
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
ctest --test-dir build --output-on-failure
```

### 4.2 Gazebo Sim 对照

环境：Gazebo Sim 8.14，RMUL 2026 世界，MPC，普通航向模式，Release 构建，
测试机器为 Intel Core i7-12700H。每组一次，起点为 (−4.8, 3.5) m。数据来自
`scripts/experiments/neupan_replay/benchmark.py`：

| 任务 | 旧 `grid_esdf_minco` | 新 `grid_esdf_minco_opt` |
| --- | --- | --- |
| 1 m 直线，10 s | 未到达，末帧误差 12.18 cm，局部就绪 34 / 100 | 首次到达 7.0 s，末帧误差 9.16 cm，局部就绪 38 / 51 |
| 1.12 m 斜向，10 s | 未到达，末帧误差 13.92 cm | 未到达，末帧误差 12.14 cm |
| 2 m 横向，18 s | 首次到达 15.6 s，末帧误差 8.79 cm | 首次到达 12.0 s，末帧误差 11.00 cm |

局部规划耗时 P50/P95 从旧后端的约 0.33–0.37 ms / 0.48–0.55 ms 增加到约
1.2–1.8 ms / 2.4–3.2 ms，仍在 50 Hz 规划周期内。直线和横向任务在本轮仿真中
更快到达；斜向任务只缩小了约 1.8 cm 末帧误差，仍未满足 12 cm 到达容差，
不能把本次结果解释为所有路线都改善。仿真使用真值定位和地形，动态障碍为
聚类跟踪输出，未验证实车、轮胎/电机动力学或真实赛场分布。

## 5. 复现

```bash
git switch feat/sentry-nav-migration
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
ctest --test-dir build -R 'grid_esdf_minco_opt|gazebosim_navigation_minco_opt'
python3 scripts/experiments/neupan_replay/benchmark.py --planner grid_esdf_minco_opt
```

分别用 `--planner grid_esdf_minco` 和 `--planner grid_esdf_minco_opt` 运行同一
场景，可得到上表的对照数据。

## 6. 结论

本轮最有把握迁移的是不依赖 ROS/Nav2 和专用硬件的 MINCO 优化器及其时间参数化
思路。pure-nav 的规划接口和严格复核可以继续作为外层安全边界，参考实现只负责
改善候选轨迹。下一阶段如果继续迁移，优先级建议是先验地图规划、末速与真实
加速度热启动、规划失败等待/恢复，以及 Yaw 优化；这些都需要同步扩展接口和
仿真场景，而不是只替换一个优化器。
