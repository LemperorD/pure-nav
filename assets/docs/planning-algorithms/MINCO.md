# MINCO 地面局部轨迹

## 先读来源：论文与实现关系

`grid_esdf_minco` 将论文中的五次最小 jerk 系数求解用于地面底盘的 XY 轨迹。
作者的 GCOPTER 在该求解基础上加入对引导点和分段时间的联合优化。
[Wang 等，MINCO 论文第 IV 节](https://arxiv.org/html/2103.00190#S4)

## 参数概要

| 配置键 | 默认值 | 作用 |
| --- | --- | --- |
| `cruise_speed_mps` | `0.5` | 局部搜索距离和初始分段时间所用的巡航速度，上限取该值与底盘能力的较小者 |
| `max_cell_age_s` | `1.0` | 地表格和三维占据快照允许的最大年龄 |
| `smoothing_samples` | `100` | 全局 B 样条的采样数。局部 MINCO 根据时间及地图分辨率采样 |

### 概括性的调参顺序

先按底盘能力设定巡航速度，再按地图更新频率调整证据时效，最后根据全局路线形状调整 B 样条采样数。
局部预测窗口为两秒，局部轨迹有效期最多 200 ms，并受状态、地图和任务有效期约束。

## 输入输出的数学合同

| 项目 | 内容 |
| --- | --- |
| 输入 | XY 引导点 \(q_i\)、正的分段时间 \(T_i\)、起末端位置、速度和加速度 |
| 输出 | 在给定时刻经过引导点的分段五次多项式，及其位置和速度采样 |

给定输入，求解最小化 jerk（加速度对时间的导数）的平方积分。
相邻段经过同一接点，且速度、加速度、jerk、snap 在接点连续。

### 参数怎样进入计算

巡航速度用于按距离估算初始段时长，随后用多项式速度上界检查整个段内的速度。
地图年龄影响引导路径和轨迹复核使用的占据快照。

## 规划链路

1. 局部栅格规划模块从当前全局路线截取局部目标，用 JPS 在最新地形和占据栅格上生成引导折线。
2. MINCO 模块沿较长直线段增加引导点，再按段长和巡航速度初始化时间。起点使用限幅后的实测平面速度，
   两端加速度和末端速度设为零。每一段使用归一化时间和 Bernstein 基，通过 `Eigen::SparseLU` 联合求解系数。
3. Bernstein 速度控制点的凸包给出段内峰值速度的保守上界。超速时按同一比例拉伸所有段时长后重新求解。
   输出最多两秒的轨迹前缀，包含相对时间、位置、解析 XY 速度以及从地形读取的高度。
4. 局部栅格规划模块复核采样点及连接线段的车体占据和动态障碍。动态障碍按整个两秒预测区间保留运动包络。
   求解、限速或碰撞复核失败时，尝试同一引导路径上的 EGO 反弹平滑和几何回退。
   引导路径无法通过检查时返回不安全状态。

## 与 GCOPTER 原版对照

| 功能 | 本仓库 | GCOPTER 原版 |
| --- | --- | --- |
| 多项式与边界状态 | XY 五次最小 jerk，初始速度来自定位状态，末端速度及两端加速度固定为零 | 三维非均匀 `s=2/3/4`，分别生成最小加速度、jerk、snap 轨迹，可传入相应的起末端导数 |
| 系数求解 | 归一化 Bernstein 基、通用稀疏 LU | 幂基、自有带状 LU，固定带宽下按段数线性扩展 |
| 能量与梯度接口 | 输出位置与速度采样 | 可直接获取系数、轨迹和平滑能量，解析计算偏导，并通过伴随求解回传到引导点和分段时间 |
| 引导点和时间 | 固定引导点，超速时统一拉伸分段时间 | 外层优化用 L-BFGS 联合调整中间点和独立段时长，目标含平滑能量、总时间和约束罚项 |
| 约束 | 平移速度上界、三维占据及保守动态障碍复核。地面支撑、坡度等由共享模块检查 | 上游示例用多面体走廊和积分罚项处理位置、速度、角速度、倾角与推力。通用轨迹类还提供速度和加速度极值及限值检查 |

对照对应作者仓库 `e0444f6`。外层走廊优化、时间惩罚和飞行器约束位于 `gcopter.hpp`，
`minco.hpp` 提供系数、能量及梯度，用于构建上述优化。
[MINCO 原版源码](https://github.com/ZJU-FAST-Lab/GCOPTER/blob/e0444f6d47b84f972ced91746b05feb36ce1fd4f/gcopter/include/gcopter/minco.hpp#L396)
· [GCOPTER 外层优化](https://github.com/ZJU-FAST-Lab/GCOPTER/blob/e0444f6d47b84f972ced91746b05feb36ce1fd4f/gcopter/include/gcopter/gcopter.hpp#L472)
· [轨迹类](https://github.com/ZJU-FAST-Lab/GCOPTER/blob/e0444f6d47b84f972ced91746b05feb36ce1fd4f/gcopter/include/gcopter/trajectory.hpp#L177)

### 验证记录

将本仓库求解器与上游 `MINCO_S3NU` 直接对照，使用 64 组相同的平面引导点、
非均匀分段时间和边界状态，每组 1–8 段，每段取 17 个采样位置。最大位置误差
为 \(9.8\times10^{-14}\) m，最大速度误差为 \(2.9\times10^{-13}\) m/s，
最大加速度误差为 \(2.5\times10^{-12}\) m/s²，jerk 能量的最大相对误差为
\(2.6\times10^{-14}\)。这项对照覆盖固定输入下的系数求解。

接入验证包括限速、三维绕障、低顶棚及未知占据拒绝、动态交叉障碍停车与恢复。
上一轮 Gazebo 验证中，平地 1 m 任务到点，最终误差约 0.11 m。仓库自带赛场用例
在离目标约 0.46 m 处进入脱困阻塞。实车尚未验证。

## 使用与源码

将 [导航配置](../../../config/navigation.yaml) 的 `algorithms.planner` 设为
`grid_esdf_minco`，或向 `pure_nav_sim_navigation` 传入 `--planner grid_esdf_minco`。
[后端配置](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco/config.yaml)
控制巡航速度和地图证据时效。

- [MINCO 系数求解、限速与轨迹采样](../../../src/navigation/planner/minco/src/minco.cpp)
- [局部栅格引导与碰撞复核](../../../src/navigation/planner/grid_local/src/grid_local.cpp)
- [EGO-Planner 地面适配与回退链路](../navigation/GRID_ESDF_EGO.md)
- [EGO 与 MINCO 集成测试](../../../src/navigation/nav_common/test/test_grid_ego.cpp)
