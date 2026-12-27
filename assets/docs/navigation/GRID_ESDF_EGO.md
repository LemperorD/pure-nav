# 默认两级规划：2D Grid / ESDF 与 3D Grid / EGO

默认算法为 `grid_esdf_ego`，适用于单层地面车辆。入口是
`planner::makeFactoryFor("grid_esdf_ego")`，实车配置位于
`config/navigation.yaml`，Gazebo 导航程序也使用同一后端。
旧的 `jps`、`jps_bspline` 保留，可显式选择。

## 数据流

1. 全局：`TerrainMap::surface` → 按车体能力膨胀的二维代价栅格 → JPS →
   二维有符号欧氏距离场 → B 样条优化 → 地形与扫掠复核 → 全局路径。
2. 局部：全局路径前方约两秒的参考段 + 最新 `TerrainMap::volume` +
   `dynamic_obstacles` → 局部可通行引导路径 → 无 ESDF 反弹优化与三次样条 →
   三维车体扫掠和分时动态预测复核 → 最多两秒的局部轨迹。
3. 控制：沿用现有 PID/MPC、任务身份、定位和地形租约检查。
   局部轨迹租约最多 200 ms，业务输入无效或找不到已验证路径时停车。

两级规划仍用独立实例运行。全局周期默认 5 Hz，局部调度默认 50 Hz；
实际吞吐取决于地图大小、传感器频率和机器性能，调度频率不是性能保证。

## 全局二维距离场

距离场来自**按车体能力和膨胀足迹筛过的二维通行代价栅格**。规划器在全局样条拟合成功后
调用感知层的二维距离变换。变换沿行列两轴执行一维抛物线下包络，计算复杂度 O(width × height)。
自由格为正、障碍格为负，距离单位为米。二维路径点仍以格坐标传给优化器，
并显式设置 ESDF 的分辨率与原点，避免米和格元混用。
[二维 Grid ESDF 源码](../../../src/navigation/perception/grid_esdf/src/grid_esdf.cpp)

全局样条候选必须通过原有地表、足迹和线段检查，否则保留安全 JPS 路径。
少于八个搜索点的短路径保留折线；无法安全平滑时不会宣称优化成功。
当前地表模型每个 XY 只有一个支撑高度，不支持多层路径或飞行器规划。

## 无局部 ESDF 的地面 EGO 适配

本仓库的地面车辆适配沿用 EGO-Planner 的障碍支撑点、方向及反弹优化思路。
局部搜索使用 JPS，平滑过程叠加引导路径和方向避障梯度，经有界迭代输出三次 B 样条。
[EGO-Planner 论文](https://arxiv.org/abs/2008.08835) · [原版源码](https://github.com/ZJU-FAST-Lab/ego-planner)

EGO 算法模块接收已检查的引导路径及碰撞查询。局部栅格规划模块负责搜索、
三维占据和动态预测复核及轨迹封装。`grid_esdf_minco` 和 `grid_esdf_minco_opt`
也使用该模块生成局部引导。
[EGO 算法模块](../../../src/navigation/planner/ego_planner/src/ego_planner.cpp)
· [局部栅格规划模块](../../../src/navigation/planner/grid_local/src/grid_local.cpp)
· [MINCO 最小 jerk 轨迹](../planning-algorithms/MINCO.md)

局部优化不分配、不查询 ESDF。`config/perception/rog_map.yaml` 中三维
`esdf.enable` 当前为 `true`（供调试可视化或其他三维 ESDF 订阅模块使用）；
但本节的 `grid_esdf_ego` 局部规划器并不分配或查询该三维 ESDF，是否开启它不是新局部规划器的运行依赖。

三维体素查询使用随高程移动的车体包络，并保留二维地面支撑、坡度、台阶、
落差与净高检查。未知、越界、陈旧或会话不匹配的体素不放行。连续线段按
最细地图分辨率的四分之一采样，并给水平包络增加采样余量。
三维样条不安全时依次尝试引导路径样条、已复核的引导折线；均失败则停车。

适配版不包含上游飞行器的完整动力学可行性求解、时间重分配和拓扑重启；
时间参数采用车体速度上限，控制动态约束仍由控制器负责。不能据此宣称
已具备上游所有能力，亦不能以仿真通过替代实车制动距离和控制误差标定。

## 动态障碍输入

`TerrainMap::dynamic_obstacles` 中每项包含：观测时间/参考系/定位会话、
世界系中心、速度、包含检测误差的包围球半径、预测可信期限，以及
`track_id` 和 `confirmed`。`nav_common/dynamic_forecast.hpp` 把这份跟踪列表
展开为从当前时刻开始、步长 0.05 s、最长 2 s 的时间轴，帧数受各目标
`valid_until_ns` 截断。已确认目标默认沿常速度外推；`confirmed=false` 的目标
只按当前位置作为静态保底。`DynamicPredictionOptions` 另留速度指数衰减和速度
上限选项，供未来软代价消费者使用，当前硬安全复核不启用衰减。

局部搜索按“从起点到该格的名义路程 / 巡航速度”估计到达时刻，用该时刻的
预测位置判断格子是否可通行；引导路径、采样轨迹和分段速度指令则在各自的
时间点复核。原地保持和到达判定仍保留整个有效期限内的障碍检查。预测缺失、
过期、会话/参考系不匹配或目标非法时停止发布可执行路径。

因此，局部规划不再把障碍在整个两秒内的运动扫掠体都当作静态障碍：如果
目标会在车体到达前离开某个位置，规划可以穿过该位置后方；若按各自时刻
仍会碰撞、目标挡在到达时刻的终点或预测期限不足，规划仍会返回不安全。
这属于时间对齐的几何复核，不保证目标按预测运动，也不等同于对加速度、
突然转向或遮挡导致的目标丢失作出保证。2026-12-06 记录中的“整个两秒窗口
内预留运动包络”是本次改动前的行为。

默认 `DynamicTracker` 默认配置已迁移至 `config/perception/dynamic_tracker.yaml`（`confirmation: window`、`min_cluster_points: 6`、`min_speed_mps: 0.15`、`static_support.enabled: false`），采用水平速度门控与滑窗最小二乘速度回归（结合净位移 \(D\)、方向一致性 \(C=D/\max(L,\epsilon)\) 与线性拟合残差 RMS）确认动态目标；完整数学模型与 E2 6×6 GPU 雷达配对消融数据见 [动态障碍物评估](../perception-algorithms/DYNAMIC_OBSTACLE_EVALUATION.md)。

## E1 足迹包络对齐与逐列高程复核（2026-12-26）

**[仿真实测]** 在 RMUC 2027 10 组导航闭环诊断（`run/experiments/e1_esdf_diagnosis_20261226/`，提交 `42f8cbb`）中，早期局部规划在 `grid_esdf_ego` / `grid_esdf_minco_opt` / `grid_esdf_mppi` 上出现大面积 `guide_unsafe` / `volume_guard_occupied` 与 `jps_failed`（仅 2/10 到达，累计拒绝 1567 次）。定位出两类几何失配根因：

1. **0.05 m 环带失配与轴对齐方形角点过膨胀**：旧 `VolumeGuard::point` 采用方形半径 \(R + 0.25\,\Delta_{\mathrm{vox}}\)（\(R=\frac{1}{2}\sqrt{L^2+W^2}+m_{\mathrm{safe}}\)），而 `TerrainGuard` 仅用 \(R\)，且方形对角线多覆盖至 \(\sqrt{2}R\)，导致斜角障碍与坡面边缘误拒；
2. **单点中心地面高程误检**：旧 `VolumeGuard::point` 对整个足迹沿用中心格 `ground_z`，在坡道边缘会误检相邻较高列的地下占据体素。

修复策略保留传统方形检查为首选路径，仅在几何类拒绝原因时回退至与任意航向车体严格对齐的外接圆盘包络（半径保持 \(R\) 不放宽安全裕度）与逐列地面高程竖直区间复核，同时在 `DynamicTracker` 中启用水平速度门控抑制静态竖直漂移。修复后 10 组配对场景 **10/10 全部到达**，平均终点误差由 \(3.8657\,\text{m}\) 降至 \(0.0887\,\text{m}\)，拒绝总数由 1567 降至 20（见 [实验总索引](../research/EXPERIMENT_INDEX.md)）。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 全局二维有符号距离变换 \(d(\mathbf{x}) = \begin{cases}+\sqrt{D_{\mathrm{occ}}(\mathbf{x})}\,r, & c < 253 \\ -\sqrt{D_{\mathrm{free}}(\mathbf{x})}\,r, & c \ge 253\end{cases}\) | \(D_{\mathrm{occ}}, D_{\mathrm{free}}\) 为平方欧氏距离变换，\(r\) 为地图分辨率 | `src/navigation/perception/grid_esdf/src/grid_esdf.cpp`、`src/navigation/nav_common/planner/factory.cpp` | `perception::signedDistance2D`、`edt`、`Planner::plan` | 沿行列两轴执行一维抛物线下包络 `edt`，总复杂度 \(O(w\cdot h)\)；仅全局规划在 `path.size() >= 8` 时注入 `BSplineOptimizer` |
| 局部时域与前瞻截断 \(H = \min\bigl(2.0,\ \max(0.5,\ H_{\mathrm{pred}})\bigr)\) | \(H_{\mathrm{pred}}\) 为动态预测覆盖时长，\(v\) 为局部巡航速度 | `src/navigation/planner/grid_local/src/grid_local.cpp` | `localPlanImpl` (`kFullHorizon`, `kMinHorizon`, `horizon`) | 若动态预测覆盖不足 2 s，按 `max(0.25, covered / 2.0)` 比例缩减局部速度；从全局路线最近点沿弧长截取 `speed * horizon` 得到局部目标 `target` |
| 分时动态预测与失联膨胀 \(\mathbf{p}_{\mathrm{obs}}(t) = \mathbf{p}_0 + \mathbf{v}(t_{\mathrm{past}} + \Delta t_{\mathrm{ext}})\) | `confirmed=false` 时 \(\mathbf{v}=0\)；超过 `valid_until_ns` 后位置冻结且半径线性膨胀 | `src/navigation/nav_common/dynamic_forecast.hpp`、`src/navigation/planner/grid_local/src/grid_local.cpp` | `buildDynamicPrediction`、`DynamicPrediction::positionAt` / `radiusAt`、`VolumeGuard::dynamicFreeAt` | 步长 `0.05` s、最长 `2.0` s；失联后半径增量上限 `+0.5` m；`dynamicFreeAt` 先用障碍可达距离门控 `distance > radius_m + body + reach + sample_margin` 剔除无关远目标 |
| 局部 JPS 格网与到达时刻筛选 \(t_{\mathrm{arr}}(\mathbf{p}) = \min\bigl(H,\ \frac{\lVert\mathbf{p}-\mathbf{p}_0\rVert_{2\mathrm{D}}}{v}\bigr)\) | `costs[y*w+x] = 0` 表示可通行，否则 `254` | `src/navigation/planner/grid_local/src/grid_local.cpp`、`src/navigation/planner/jps/src/jps_algorithm.cpp` | `localPlanImpl`、`JPSAlgorithm::generatePath`、`detourCornerHuggingDiagonals` | 搜索窗口半径 `ceil((speed * horizon + 1) / res)`；同时通过 `guard.point(p)`（2D 地形 + 3D 体素）和 `guard.dynamicFreeAt(p, arrival_s)` 才置 `0`；路径经 `safe(guide)` 复核 |
| EGO 无 ESDF 反弹平滑梯度 \(\mathbf{g}_i = (2\mathbf{c}_i - \mathbf{c}_{i-1} - \mathbf{c}_{i+1}) + 0.2(\mathbf{c}_i - \mathbf{q}_i) - 8\max\bigl(0,\ 0.5r - (\mathbf{c}_i-\mathbf{b}_i)\cdot\mathbf{d}_i\bigr)\mathbf{d}_i\) | \(\mathbf{c}_i\) 为控制点，\(\mathbf{q}_i\) 为引导点，\(\mathbf{b}_i, \mathbf{d}_i\) 为射线支撑点与反弹单位方向 | `src/navigation/planner/ego_planner/src/ego_planner.cpp` | `egoSmoothPath`、`sample` | 共 30 轮梯度迭代（步长 `0.1`）；若控制点 `!point_free(control[i])`，从 `control[i]` 向 `guide[i]` 按 0.05 比例步进找首个自由点作为支撑面 `bases[i]` 并记录 `directions[i]`；随后三重端点并按均匀三次 B 样条每段 8 采样 |
| E1 外接圆盘包络与逐列高程区间检查 \(R = \frac{1}{2}\sqrt{L^2+W^2}+m_{\mathrm{safe}}\)，\(z \in [z_{\mathrm{ground}}+0.01,\ z_{\mathrm{ground}}+H+m_{\mathrm{safe}}]\) | \(L, W, H, m_{\mathrm{safe}}\) 为车体长宽高与安全裕度 | `src/navigation/planner/grid_local/src/grid_local.cpp` | `gridLocalPlan`、`VolumeGuard::terrainPoint`、`VolumeGuard::point`、`VolumeGuard::segment` | `gridLocalPlan` 先以 `legacy = true`（方形包络 + 中心格高程）运行；仅在几何类拒绝时回退 `legacy = false`（精确圆盘相交 + 足迹列各自 `ground_z`）；`segment` 按 `0.25 * min(res_s, res_v)` 采样复核，EGO 样条失败依次回退 `sample(guide)` 与 `guide` |

## 仿真与复现

Gazebo 的导航验证继续使用物理真值定位和地表。新增的三维真值网格由
静态碰撞射线测得的单层地面/顶棚保守体素化：障碍列全阻塞、未知列保持
未知。这适合验证单层车辆规划闭环，不代表真实雷达的体素覆盖率，也不
验证多层通道。真实运行时仍使用 ROG-Map 三维占据快照；未知体素可能造成
保守停车，需要真实传感器覆盖验证，不能自动清成自由空间。

```sh
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
cmake --build build --target test_grid_ego test_dynamic_tracker \
  test_motion_factories test_rog_map pure_nav_sim_navigation -j4
ctest --test-dir build --output-on-failure \
  -R '^(grid_esdf_ego|dynamic_tracker|motion_factories|rog_map)$'
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --goal -3.8 3.5 --duration 10 --fast --require-arrival \
  --snapshot /tmp/grid-ego-simulation.json
```

`grid_esdf_ego` 测试覆盖距离场尺度与符号、局部轨迹起点/时域、缺少体素、
未知体素、错会话、仅三维可见的低顶棚，以及动态障碍按到达时刻的通过、
到达时刻阻挡和逐时间点避障复核。动态测试是确定性规划场景，不是 Gazebo
中移动实体的碰撞验证。`dynamic_tracker` 检查速度估计、航迹身份、遮挡、
预测时间轴与静态保底和会话重置。

### 2026-12-06 验证记录

- Gazebo 原生物理到点：10,000 个物理步、360 条有效控制命令，移动 0.90742 m，
  终点距目标 0.09258 m，`arrived=true`。
- 默认完整构建和带测试完整构建均实际执行，但被已有海康 SDK 兼容错误阻塞：
  驱动及 mock 使用的 `MV_E_GC_NODE_NOT_FOUND` 在本机 SDK 头文件中未定义。
  导航/仿真目标单独构建不受此阻塞影响。不能将其报告为完整项目构建通过。
- `grid_esdf_ego`、`dynamic_tracker`、`motion_factories`、`rog_map`、
  `app_runtime`、`rog_map_runtime` 六项回归通过；Gazebo 到点和网页下发/取消
  物理闭环两项通过；文档检查四项通过。
  小型确定性动态场景的局部规划平均约 0.43 ms（80 次调用，Release），
  此数字不代表完整导航管线或大地图的时延。
- 未进行实车、完整上游 EGO 或物理动态目标测试。
