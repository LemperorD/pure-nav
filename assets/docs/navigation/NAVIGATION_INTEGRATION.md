# 导航配置与模型接入对照

本页将[导航框架](NAVIGATION_OVERVIEW.md)中的模式、变量和模块职责对应到仓库配置与消息。先理解框架，再查具体接入要求。

## 工作方式与配置字段

| 文档中的工作方式 | 当前配置 | 工程含义与条件 |
|---|---|---|
| 遥控建图 | `mode: mapping`、`motion: remote` | 默认内置 Livox 路线；`output_map` 必填，通常没有先验；不创建自主规划控制线程 |
| 半自主导航 | `mode: navigation`、`motion: autonomous`、`web_goals: true` | 人工 Web 目标覆盖；需先验及完整导航后端，后端仍须提供决策回调，可默认 Hold |
| 自主导航 | `mode: navigation`、`motion: autonomous`、`web_goals: false` | 由后端 `decide` 生成任务；裁判接入和策略由后端实现 |
| 有先验的增量建图并导航 | `mode: mapping`、`motion: autonomous` | 先验与输出路径均必填且不同；需完整后端；目标源仍可另行选择 |

配置中的 `motion: autonomous` 表示**启用自动规划与控制闭环**，不是“已经接入裁判系统”的证明。当前没有 `motion: semi_autonomous` 这一枚举，也不允许 `navigation + remote`。`web_goals` 是现有目标覆盖入口，不是通用裁判策略开关。

`mode: navigation` 不调用累计地图的 `map()`，`output_map` 必须为空；**它仍会通过感知链更新局部地图**。`occupancy_mapping` 控制 ROG-Map 占据更新，并不替代地形模块。半自主与自主实车路线都不能直接复用仅支持遥控建图的 `input.type: livox`；需要真实设备后端提供同步、安装变换、地形、决策和命令输出。

## 数学量与工程消息

| 数学链路 | 当前消息 / 接口 | 必须一起传播的条件 |
|---|---|---|
| 输入 → IMU 状态 | `LocalizationInput` → `ISlam::localize` | 扫描身份、逐点时间、IMU 覆盖 |
| IMU → 底盘 | `tracking_from_base` → `NavigationState` | 安装链、同一时刻、杆臂速度、定位健康 |
| 配准扫描 → 环境 | `TerrainInput` → `TerrainMap` | 原点、参考系、会话、生成与观测时间 |
| 环境 + 能力 → 通行 | `TerrainGuard`、`RobotCapability` | 支撑 / 净空 / 坡度证据与能力范围 |
| 目标 → 路径 / 轨迹 | `NavigationGoal` → `Trajectory` | 任务身份、地形版本、起始时刻与期限 |
| 轨迹 + 反馈 → 命令 | `ControlInput` → `ChassisCommand` | 底盘系、状态与轨迹有效、命令截止时间 |


## 产品组合与实车接入

三种 LIO 提供定位与配准扫描；ROG-Map 提供局部占据；全局搜索和局部规划通过工厂选择，
默认 `grid_esdf_ego`，也可选择 A*、JPS、B 样条、MINCO、MINCO 两阶段优化、MPPI 或 NeuPAN；
全向 PID / MPC 输出底盘命令。`NavigationState` 表达底盘三维位姿，`TerrainMap.surface`
是单层 2.5D 地形，可选 `volume` 为三维占据。`TerrainGuard` 复核地形与保守足迹。
入口、调用顺序与仿真差异见[导航流程](NAVIGATION_FLOW.md)。

先验点云用于定位，不会自动成为整场可通行地图。实车后端需提供地形语义、安装链、目标来源与设备输出；裁判协议及上场策略需按设备接入。现有仿真采用真值定位与地形。

参考[导航线程拓扑](../architecture/NAVIGATION_THREAD_TOPOLOGY.md)、[配置体系](../guides/CONFIGURATION.md)与[设备运行时](../../../src/navigation/nav_common/runtime/README.md)。


## TF 职责与当前后端接入

框架中的 TF 汇集和按时刻查询是一项统一数据职责，变换的原始来源仍分别属于标定配置、定位及设备反馈。当前运行时使用 `tracking_from_base(stamp, mount)` 查询底盘到 LIO 跟踪系的变换和相对运动，用它恢复底盘状态；`register_scan` 提供同一扫描的配准点云与雷达位姿。

这两个回调并不是一个已实现的整车通用 TF 树服务。设备后端应组织导航所需的标定与时序反馈；yaw 轴转动以上的机构变换由电控或视觉提供，需要时导航只消费相应时刻的组合结果。框架中 map → odom 取固定初始化关系，不表示已有重定位模块持续更新该段变换。
