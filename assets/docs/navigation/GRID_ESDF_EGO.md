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
`esdf.enable` 默认改为 `false`；因此调试用局部 ESDF 切片默认为空。
需要研究/展示距离切片时仍可手动启用，它不是新局部规划器的依赖。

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

默认 `DynamicTracker` 从配准点云过滤近地回波，以 0.25 m 平面格聚类，
检测窗口为当前支撑层上方 0.12–2 m、水平 12 m；只对至少三个点、半径不超过
1.5 m 的聚类参与关联，并按簇心剔除落在车体足迹内或与车体已重叠的目标，
避免车体自身回波随运动产生航迹。相邻帧中超过 0.15 m/s 的聚类进入航迹，
速度上限 5 m/s，关联门限 0.8 m；跟踪器用最小代价指派关联、六维位置/速度
卡尔曼滤波维持身份，并以两帧观测初始化速度。速度回落到门限以下的已确认
航迹立即退出预测，连续 3 帧仍低于门限后删除，防止贴墙时被截断的静态表面
被误当作持续运动目标。丢失航迹最多保留 12 帧，最后一次观测后 2.5 s 内仍
可外推；球半径增加 0.25 m 余量。静态结构与新显露的固定物体由地形/占据
图层负责，本跟踪器只输出出现过帧间运动的目标，避免把整面墙当成动态障碍。
遮挡、密集目标、定位误差和错误关联仍可能导致漏检或误检。

设备可通过 `AutonomousModules::track_obstacles` 提供更可靠的跟踪结果替换
默认实现。新接口改变后端结构布局，外部设备动态库需要重新编译。
只有位置、没有可靠速度时，应由设备使用保守包络，而非编造运动预测。
本轮设计与验证边界见
[HWSentryNav 动态障碍设计借鉴与接入](../research/HWSENTRYNAV_DYNAMIC_OBSTACLES_20261217.md)。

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
bin/pure_nav_sim_navigation --config config/simulation_gazebosim.yaml \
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
