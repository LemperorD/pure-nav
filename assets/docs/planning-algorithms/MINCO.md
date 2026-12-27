# MINCO 地面局部轨迹

> **一句话看懂：** MINCO 用分段五次多项式穿过给定引导点，专门最小化**加加速度（jerk）**的平方积分，让底盘加速、减速和过弯都极其丝滑；配合 `grid_esdf_minco_opt` 的两阶段 L-BFGS 优化，还能把中间路点和各段时长一起联合调优、自动远离障碍。

## 先读来源：论文与实现关系

`grid_esdf_minco` 将论文中的五次最小 jerk 系数求解用于地面底盘的 XY 轨迹。
作者的 GCOPTER 在该求解基础上加入对引导点和分段时间的联合优化。
[Wang 等，MINCO 论文第 IV 节](https://arxiv.org/html/2103.00190#S4)

`grid_esdf_minco_opt` 在保留上述固定引导点求解器的同时，迁移了
[HERO 2026 MINCO smoother](https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV)
的两阶段 L-BFGS 优化器，并增加加速度受限时间分配和起点加速度前馈。
[navi_minco_bit](https://github.com/Walker152/navi_minco_bit) 的局部前视末速、
转角限速和 Yaw 优化保留为后续对照项。该后端独立提供，不替换默认的
`grid_esdf_ego`。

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
4. 局部栅格规划模块复核采样点及连接线段的车体占据和动态障碍。动态障碍按各采样点自己的时刻查询预测位置，不再保留整个两秒运动包络。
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

## ESDF 时间联合优化后端

`grid_esdf_minco_opt` 复用 `grid_esdf_minco` 的二维 JPS 全局路线和局部引导，
在局部距离场、地形与动态障碍复核前增加以下步骤：

1. 沿局部引导线按弧长细分，依据加速度和巡航速度生成初始速度剖面，再按均匀
   时间间隔重采样为优化路点。时间间隔和最大路点数由后端参数控制。
2. 第一阶段以放宽的避障和动力学权重优化中间路点位置与各段时长，第二阶段
   收紧 ESDF 安全距离、速度和加速度代价。决策变量是中间路点 XY 坐标和经过
   单调映射的段时长，优化器使用 L-BFGS；避障距离采用二次插值，距离场来自
   当前局部车体膨胀栅格。
3. 当实测速度低于巡航速度时，起点使用沿局部引导方向的加速度前馈，高速时
   归零。纯速度状态接口拿不到真实加速度，因此这是对 HERO 基于历史轨迹投影
   热启动的无状态近似，不是完整的轨迹连续性实现。
4. 候选轨迹输出前按巡航速度上限复核，并沿用局部规划器已有的三维占据、按
   采样时刻检查的动态障碍、地形足迹和线段复核。优化失败、超限或任意复核不通过时，回退到
   固定引导点的 `grid_esdf_minco`，再失败才使用 EGO 几何回退。

优化器的速度、加速度、ESDF 距离、时间和平均段时间均为软惩罚，不构成严格
动力学证明；终点速度与加速度固定为零，局部前视段尚未改为 BIT 风格的巡航
末速。动态障碍只参与优化后的分时复核，没有进入优化代价。

### 参数

| 参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `max_acceleration_mps2` | `2.0` | 起点加速度前馈和动力学软约束上限 |
| `safe_distance_m` | `0.2` | 轨迹到局部障碍膨胀格中心的 ESDF 软安全距离 |
| `shape_iterations` | `400` | 第一阶段 L-BFGS 迭代上限 |
| `refine_iterations` | `200` | 第二阶段 L-BFGS 迭代上限 |
| `integral_samples` | `8` | 每段代价积分的多区间采样数 |
| `time_resolution_s` | `0.25` | 优化路点重采样的初始时间间隔 |
| `max_waypoints` | `25` | 优化路点数量上限，含首尾 |
| `obstacle_weight` | `100.0` | 第二阶段 ESDF 避障权重 |
| `feasibility_weight` | `100.0` | 第二阶段速度与加速度权重 |
| `time_weight` | `10.0` | 总时间正则化权重 |

`frequency_hz`、`validity_s`、`max_cell_age_s`、`cruise_speed_mps` 和
`smoothing_samples` 与原有规划后端含义相同。配置位于
[`grid_esdf_minco_opt/config.yaml`](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml)，
可在 Web 参数页修改。

### 上游代码核对与修正

迁移文件保存在
[`planner/minco/thirdparty`](../../../src/navigation/planner/minco/thirdparty/README.md)，
保留 MIT 版权声明。本仓库修正了三处会影响接入正确性的上游问题：

1. 上游 `extractSolution()` 使用 `exp()` 提取段时长，而代价函数和反向映射使用
   二次映射 `forwardT()`/`backwardT()`，两者不一致；现统一使用 `forwardT()`。
   未修正时，返回轨迹的段时长和代价函数求值所用的时间不同，速度和动力学
   惩罚与实际输出的轨迹不对应。
2. 上游 L-BFGS 失败时仍返回成功；现返回失败，交由调用方回退。
3. 上游相对代价收敛阈值 `5e-3` 会使软速度约束尚未收敛就提前停止；现收紧到
   `1e-6`，并给优化器设置 5% 的巡航速度余量。

### 当前验证

单元测试在 `test_grid_ego minco_opt` 中验证了 ESDF 将直行引导向障碍反侧推开、
限速、时间严格递增、首点衔接和回退链路；完整 3D 占据/动态障碍用例与原有
规划链路共用。

Gazebo Sim 8、RMUL 2026、MPC、普通航向模式，使用
`scripts/experiments/neupan_replay/benchmark.py` 的相同任务设置（每组一次）：

| 任务 | 旧 `grid_esdf_minco` | 新 `grid_esdf_minco_opt` |
| --- | --- | --- |
| 1 m 直线，10 s | 未到达，末帧误差 12.18 cm，34 / 100 次局部请求就绪 | 首次到达 7.0 s，末帧误差 9.16 cm，38 / 51 次就绪 |
| 1.12 m 斜向，10 s | 未到达，末帧误差 13.92 cm | 未到达，末帧误差 12.14 cm |
| 2 m 横向，18 s | 首次到达 15.6 s，末帧误差 8.79 cm | 首次到达 12.0 s，末帧误差 11.00 cm |

新后端的单次局部规划 P50/P95 约为 1.2–1.8 ms / 2.4–3.2 ms，旧后端约为
0.33–0.37 ms / 0.48–0.55 ms；优化和回退都在 50 Hz 规划周期内。斜向 10 s
用例的末帧误差只减少了 1.8 cm，仍高于当前 12 cm 到达容差，不能据此宣称
所有路线均改善。仿真使用真值定位与地形，未验证实车、轮速约束或真实动态
障碍分布。

复现：

```bash
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
ctest --test-dir build -R 'grid_esdf_minco_opt|gazebosim_navigation_minco_opt' --output-on-failure
python3 scripts/experiments/neupan_replay/benchmark.py --planner grid_esdf_minco_opt
```

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 固定点五次最小 Jerk 方程 \(M(\mathbf{T})\mathbf{c} = \mathbf{b}(\mathbf{q},\mathbf{v}_0)\) | \(\mathbf{c}\) 为每段 6 个 Bernstein 位置控制点，\(\mathbf{T}\) 为正段时长 | `src/navigation/planner/minco/src/minco.cpp` | `solve`、`sampleMinco`、`PositionCurve` | 仅用于 `grid_esdf_minco`（以及 `minco_opt` 回退）；起点固定位置、限幅实测速度 `initial_velocity` 和零加速度，终点固定零速度零加速度，内点联立 \(C^4\) 连续性（位置及 1–4 阶导），由 `Eigen::SparseLU` 求解并做 `1e-8` 残差校验 |
| Bernstein 凸包限速与统一拉伸 \(T_i \leftarrow \max\bigl(1.05,\ \frac{v_{\mathrm{peak}}}{v_{\max}}\bigr)T_i\) | \(v_{\mathrm{peak}}\) 为速度 Bernstein 多项式凸包上界 | `src/navigation/planner/minco/src/minco.cpp` | `velocityCurve`、`speedBound`、`sampleMinco` | 通过 De Casteljau 中点细分（`kSpeedSubdivisionDepth = 4`）收紧导数凸包上界；超速时等比放大全部段时长并重解（至多 `kRetimingAttempts = 5` 次），最后按 `horizon` 采样（`kMaxSampleTime = 0.05` s） |
| 梯形初值时间分配 \(v_i = \min\bigl(v_{\max},\ \sqrt{v_{i-1}^2 + 2a_{\max}\Delta s_i}\bigr)\) | \(\Delta s_i\) 为 0.05 m 加密引导弧长步长，\(a_{\max}\) 为最大加速度 | `src/navigation/planner/minco/src/minco_opt.cpp` | `denseGuide`、`allocateTime`、`sampleMincoOptimized` | 仅用于 `grid_esdf_minco_opt`；前向限加速、后向倒推末端停车得到初始到达时刻，若总时长小于刹车时间则乘 `1.2` 余量，再按 `time_resolution_s` 与 `max_waypoints` 均匀重采样；起点低速（`speed_fraction < 0.5`）时沿引导切线加无状态加速度前馈 |
| 正时间双射变换 \(T(\tau) = \begin{cases}\frac{1}{2}\tau^2 + \tau + 1, & \tau > 0\\ (\frac{1}{2}\tau^2 - \tau + 1)^{-1}, & \tau \le 0\end{cases}\) | \(\tau \in \mathbb{R}^N\) 为无约束优化变量，\(T \in \mathbb{R}_{>0}^N\) 为段时长 | `src/navigation/planner/minco/thirdparty/pb_minco_smoother/minco_optimizer.hpp` | `MincoOptimizer::forwardT`、`backwardT`、`forwardGradT`、`extractSolution` | 将有约束正时长转为无约束优化；仓库已将 `extractSolution` 从上游不一致的 `exp()` 统一修正为 `forwardT`，并通过 `forwardGradT` 传递链式梯度 \(\partial J/\partial \tau = (\partial J/\partial T)(\partial T/\partial \tau)\) |
| MINCO 最小 Jerk 能量与伴随传播 \(J_s = \int \lVert \mathbf{p}^{(3)}(t)\rVert^2 dt\) | \(\mathbf{c} = \mathcal{M}(\mathbf{q},\mathbf{T})\) 由带状 LU 给出 | `src/navigation/planner/minco/thirdparty/pb_minco_smoother/minco_optimizer.hpp`、`thirdparty/gcopter/minco.hpp` | `minco::MINCO_S3NU`、`computeCostAndGradient` | `MINCO_S3NU`（`S=3` 五次多项式）通过 `setParameters`、`getEnergy`、`getEnergyPartialGradByCoeffs`、`getEnergyPartialGradByTimes` 和 `propogateGrad` 将总系数/时间梯度回传至中间路点与各段时长 |
| 平滑 L1 避障/动力学惩罚与两阶段 L-BFGS | \(d_{\mathrm{safe}} - d\)、\(v^2 - v_{\max}^2\)、\(a^2 - a_{\max}^2\) 为违反量 | `src/navigation/planner/minco/src/minco_opt.cpp`、`minco_optimizer.hpp`、`src/navigation/planner/grid_local/src/grid_local.cpp` | `positiveSmoothedL1`、`computeObstacleCost`、`computeFeasibilityCost`、`DistanceFieldAdapter` | `positiveSmoothedL1`（`pe = 1e-2`）保证边界 \(C^2\) 连续且大违反时梯度恒为 1；`DistanceFieldAdapter` 在 `signedDistance2D` 上做 \(3\times 3\) 二次插值，避障梯度做切向正交投影与谷底 \(\sqrt{\lVert \mathbf{g}_\perp\rVert}\) 增强；第一阶段权重减半（`shape_iterations`），第二阶段收紧（`refine_iterations`，`max_vel = 0.95 * speed`），输出后再经 `grid_local.cpp` 做超速检查与三维/动态复核 |

## 使用与源码

将 [导航配置](../../../config/navigation.yaml) 的 `algorithms.planner` 设为
`grid_esdf_minco` 或 `grid_esdf_minco_opt`，或向 `pure_nav_sim_navigation` 传入
同名 `--planner` 参数。固定引导点后端的配置位于
[`grid_esdf_minco/config.yaml`](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco/config.yaml)；
联合优化后端配置位于
[`grid_esdf_minco_opt/config.yaml`](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml)。

- [MINCO 系数求解、限速与轨迹采样](../../../src/navigation/planner/minco/src/minco.cpp)
- [两阶段 ESDF/时间联合优化与边界适配](../../../src/navigation/planner/minco/src/minco_opt.cpp)
- [迁移的 HERO 优化器与修正说明](../../../src/navigation/planner/minco/thirdparty/README.md)
- [局部栅格引导与碰撞复核](../../../src/navigation/planner/grid_local/src/grid_local.cpp)
- [EGO-Planner 地面适配与回退链路](../navigation/GRID_ESDF_EGO.md)
- [EGO 与 MINCO 集成测试](../../../src/navigation/nav_common/test/test_grid_ego.cpp)
