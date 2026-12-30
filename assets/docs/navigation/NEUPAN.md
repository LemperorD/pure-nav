# NeuPAN 局部速度指令与两种底盘模式

`grid_esdf_neupan` 已接入 [C++ 工厂](../../../src/navigation/nav_common/planner/factory.cpp)、
[后端配置](../../../src/navigation/nav_common/planner/backends/grid_esdf_neupan/config.yaml)
和仿真命令行。默认仍使用 `grid_esdf_ego`。NeuPAN 提供带时间的平移指令，控制器
每周期读取实测底盘 yaw，按普通或小陀螺模式生成车体系命令。

## 速度如何传到控制器

[数据接口](../../../src/core/data/nav_ds.hpp)中的 `Trajectory::translation` 区分两种用法。

| 执行方式 | 平移速度 | 航向 |
|---|---|---|
| `kTrackTrajectory`（默认） | PID 跟踪前视点，MPC 优化轨迹跟踪，点上速度仅作参考 | 由本周期的运动模式决定 |
| `kTimedVelocity`（NeuPAN 移动段） | 直接执行当前区间的 XY 速度，零速也有效 | 普通模式跟踪路径左法线，到点对齐任务航向。自转模式使用有符号的角速度 |

全向模型返回的首个动作已经是参考系 `(vx, vy)`。worker 将其与后续优化速度一起做尺寸换算
和统一限速。C++ 复核预测位置和有效期内的速度积分路径，两者都通过才标记
`kTimedVelocity`。同一条轨迹的 `goal_position` 保存真实任务终点，短预测不会被当作到达。

控制器按 `now_ns - trajectory.header.stamp_ns` 选取左闭右开的区间。首个 100 ms 内
都使用第 0 个动作，进入下一段才取第 1 个动作。常规局部轨迹有效期最多 200 ms，
每条底盘命令还受段末、定位、地形和控制器期限约束。缺少区间、输入过期、速度越限、
底盘位姿不可用或预测碰撞时输出无效零速。模式切换不会让时间回到第 0 段。

`PlanningInput::motion` 用于复核是否到达，`ControlInput::motion` 取控制周期的最新值。
运行时通过 [setChassisMotion](MOTION_CONTROL.md#运行时切换-api) 切换。到达后继续刷新
局部轨迹。自转模式只检查位置，停止平移后可继续旋转，切回普通模式重新检查任务航向。
原地指令也需要有效的地形与动态障碍预测。取消任务、进入 Hold 或复核失败时停车。

## 复现

从项目根目录执行。首次安装需要 Git、uv 和网络。`--neupan` 安装可选的 Python 3.10
CPU 环境和[固定版本的官方代码与权重](https://github.com/hanruihua/NeuPAN/tree/d225c3862654ade30ccd19455997f615a689a670)
至 `.cache/neupan/`。正常构建其他规划器无需下载这些依赖。已安装的环境由 C++ 直接启动，
不需要激活虚拟环境。上游代码和模型不随本仓库分发。

```bash
bash scripts/autoBuild.sh project --neupan --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
ctest --test-dir build -R grid_esdf --output-on-failure
source scripts/simulation/guganavResources.sh
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --planner grid_esdf_neupan --controller mpc --goal -3.8 3.5 \
  --duration 16 --fast --require-arrival --spin-rate 0.8 --trace \
  --snapshot /tmp/neupan-sim.json
python3 scripts/experiments/neupan_replay/benchmark.py > /tmp/planner-results.jsonl
```

省略 `--spin-rate` 为普通模式。自转角速度以 rad/s 为单位，正值逆时针，负值顺时针，
受车体上限和 4 rad/s² 变化率限制。控制器可换成 `--controller omni_pid`。
`--trace` 同时输出下发的 `yaw_rate_rps` 和仿真反馈 `measured_yaw_rate_rps`。
`local_rejected` 表示移动规划未通过，`hold_rejected` 表示全局到达后局部复核未通过。

[对比脚本](../../../scripts/experiments/neupan_replay/benchmark.py) 默认使用普通模式，支持只跑一个任务，
例如 `--task lateral`。每次仿真使用独立进程，按顺序运行。测试采用现有
[Gazebo Sim 配置](../../../config/simulation.yaml) 和 RMUL 2026 世界，
由物理场景提供定位与地形真值。CPU 为 Intel Core Ultra 7 255HX，Release 构建。

## 适配方式与限制

- 与 EGO、MINCO 共用二维 JPS 与 ESDF 全局规划，以及基于新地形和分时动态预测的
  [局部引导与轨迹复核](../../../src/navigation/planner/grid_local/src/grid_local.cpp)。
  在当前车体高度范围内按 XY 列投影占据体素，取距离最近的至多 100 列。
  动态障碍由 C++ 侧检查，未将其速度送入网络。
- [C++ 适配器](../../../src/navigation/planner/neupan/src/solver.cpp) 在初始化时启动并预热
  [常驻 Python 求解进程](../../../src/navigation/planner/neupan/worker.py)。每帧清空上次求解状态，
  以引导线切向初始化平移方向。空旷场景不传障碍点。网络或几何复核失败返回不安全状态，
  没有 EGO 回退。初始化最长等待 30 秒，单帧通信等待上限 180 毫秒，超时或断连后必须
  重新初始化该规划器。
- [尺寸对照实验](../../../scripts/experiments/neupan_replay/README.md) 显示直接修改官方车体尺寸
  会引入较大测距误差。本实验保持官方 1.6 × 2.0 m 模型形状和权重，按长宽比例的较小值
  统一缩放相对位置和速度。0.5 × 0.4 m 仿真车对应比例 3.2，折算后的模型包络为
  0.5 × 0.625 m，比车体更宽。这是保守的几何近似，未重新训练，也不能保证距离估计准确。
- 每次常规求解输出 11 个位置，间隔 0.1 s。将官方优化变量中的速率与运动方向转换为
  地图系分段速度，超限时统一放慢并重采样，同时复核分段速度与车体扫掠。普通模式位置已满足
  而航向仍未满足时，仅给出当前位置、零平移速度和目标朝向。

## 分段速度执行的 Gazebo 验证

使用上面的命令，从 (−4.8, 3.5) m 前往 (−3.8, 3.5) m，每种组合各跑 16 s。
位置容差 0.12 m，普通模式另要求航向误差不超过 0.12 rad。四次结束时均为 `kArrived`。

| 控制器 | 模式 | 首次到达 (s) | 末帧平面误差 (cm) | 有效控制周期 / 总数 |
|---|---|---:|---:|---:|
| MPC | 普通 | 6.0 | 11.95 | 655 / 800 |
| PID | 普通 | 11.1 | 10.26 | 545 / 800 |
| MPC | 自转 +0.8 rad/s | 5.0 | 8.38 | 495 / 800 |
| PID | 自转 +0.8 rad/s | 5.0 | 8.38 | 495 / 800 |

自转两组在第 4 s 的指令均为 0.8 rad/s，实测约 0.808 rad/s。第 6 s 平移指令为零，
实测自转约 0.766 rad/s。两组均有 28 次移动规划拒绝和 33 次到达后局部复核拒绝，
其中 12 次到达后的拒绝发生在最短障碍预测到期时。拒绝期间停车，复核通过后重新升速。
普通 PID 在 11.9 s 也因预测到期短暂停车，下一次刷新恢复到达。
这组测量仅覆盖单条仿真路线，未验证连续无中断自转或实车速度环精度。

`grid_esdf_neupan` 测试用真实求解结果检查两种控制器，切换航向模式后将车体系命令
转回地图系，与原分段速度的误差须小于 1e-9 m/s。`motion_factories` 测试覆盖跨段、
零速、短预测末点、越限、碰撞和过期停车，无需安装 NeuPAN。

## 历史对照试验的条件与指标

下表与原始 JSONL 记录来自接入分段速度执行之前的试验。
当时 MPC 重新优化平移速度，下列数值只用于历史对照。

每种算法在每条路线上各跑一次。起点为 (−4.8, 3.5) m。直线终点 (−3.8, 3.5) m，
斜向终点 (−3.8, 3.0) m，均运行 10 s。沿 Y 轴终点 (−4.8, 1.5) m，运行 18 s。
统一采用 MPC、0.5 m/s 规划巡航上限、普通航向模式。仿真主循环每 20 ms 控制一次，
一般每 100 ms 更新局部轨迹，每 200 ms 更新全局路径，脱困时可额外重规划。

- 首次到达按 `kArrived` 记录，要求同时满足 0.12 m 位置和 0.12 rad 航向容差。
  末帧平面误差单独统计。行程为每 20 ms 采样的平面位移累计值，包含脱困和到达后的运动。
- 仅统计全局路径为 `kReady` 时的局部请求。就绪数包括合法的原地对齐轨迹。
  P50、P95 为返回 `kReady` 的 `localPlan()` 调用的实际耗时，含引导、进程通信和复核，
  排除初始化、全局搜索、失败返回、控制和物理步进。没有通过规划检查的请求也会影响行车时间。
- `--fast` 使用固定仿真时间，计算延迟不会直接延长仿真内的行程用时。基础 A* 和 JPS 系列
  对目标做二维重搜，三种 ESDF 后端额外检查三维占据和动态障碍。闭环结果反映整条规划链，
  不能单独归因于求解器，也不能从这三条线路推断复杂环境表现或实车实时性。

## Gazebo 测量结果

NeuPAN 三次均到达，没有触发后退脱困。与同样进行三维检查的 EGO 相比，
NeuPAN 在 1 m 直线上早到 0.8 s，在斜向和 2 m 路线上分别晚到 1.6 和 2.0 s。
三条路线的有效局部调用耗时中位数为 15.34–16.19 ms，EGO 为 0.10–0.14 ms。
在本次条件下，继续用 EGO 作为默认后端更合适。

A* 和 A* 加样条三次均在 4.1 s 内到达。JPS 两种配置在直线任务中虽然末帧误差小于
12 cm，但系统没有确认到达。表中“未到”表示在时间上限内未出现到达状态。
[原始结果](../../../scripts/experiments/neupan_replay/gazebo_results.jsonl) 同时保存了有效指令数和后退次数。

### 1 m 直线

| 规划器 | 首次到达 (s) | 末帧误差 (cm) | 行程 (m) | 就绪 / 请求 | P50 (ms) | P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|
| `grid_esdf_neupan` | 8.2 | 9.60 | 1.142 | 34 / 82 | 16.015 | 18.874 |
| `grid_esdf_ego` | 9.0 | 8.97 | 1.279 | 30 / 64 | 0.104 | 0.119 |
| `grid_esdf_minco` | 未到 | 12.18 | 0.992 | 34 / 100 | 0.164 | 0.212 |
| `astar` | 3.6 | 8.11 | 1.034 | 30 / 30 | 0.250 | 0.309 |
| `astar_bspline` | 3.6 | 8.11 | 1.034 | 30 / 30 | 0.254 | 0.275 |
| `jps` | 未到 | 9.84 | 1.005 | 27 / 27 | 0.256 | 0.335 |
| `jps_bspline` | 未到 | 9.84 | 1.005 | 27 / 27 | 0.252 | 0.282 |

### 约 1.12 m 斜向

| 规划器 | 首次到达 (s) | 末帧误差 (cm) | 行程 (m) | 就绪 / 请求 | P50 (ms) | P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|
| `grid_esdf_neupan` | 8.0 | 9.31 | 1.238 | 32 / 80 | 15.340 | 16.648 |
| `grid_esdf_ego` | 6.4 | 10.39 | 1.206 | 29 / 64 | 0.144 | 0.176 |
| `grid_esdf_minco` | 未到 | 13.92 | 1.048 | 39 / 100 | 0.183 | 0.247 |
| `astar` | 3.0 | 11.14 | 1.157 | 30 / 30 | 0.253 | 0.290 |
| `astar_bspline` | 3.0 | 11.14 | 1.157 | 30 / 30 | 0.252 | 0.266 |
| `jps` | 2.9 | 10.96 | 1.155 | 29 / 30 | 0.254 | 0.264 |
| `jps_bspline` | 2.9 | 10.96 | 1.155 | 29 / 30 | 0.250 | 0.261 |

### 2 m 沿 Y 轴

| 规划器 | 首次到达 (s) | 末帧误差 (cm) | 行程 (m) | 就绪 / 请求 | P50 (ms) | P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|
| `grid_esdf_neupan` | 8.0 | 6.33 | 1.940 | 40 / 80 | 16.192 | 17.737 |
| `grid_esdf_ego` | 6.0 | 8.26 | 1.918 | 40 / 60 | 0.131 | 0.137 |
| `grid_esdf_minco` | 15.6 | 8.79 | 1.914 | 68 / 156 | 0.209 | 0.252 |
| `astar` | 4.1 | 9.29 | 1.984 | 41 / 42 | 0.257 | 0.311 |
| `astar_bspline` | 4.0 | 8.93 | 1.983 | 40 / 40 | 0.264 | 1.537 |
| `jps` | 3.9 | 8.21 | 1.920 | 39 / 40 | 0.258 | 0.299 |
| `jps_bspline` | 3.9 | 8.21 | 1.920 | 39 / 40 | 0.256 | 0.265 |

## 为什么有些周期没有轨迹

用 `benchmark.py --planner grid_esdf_neupan` 单独重跑了三场，[诊断记录](../../../scripts/experiments/neupan_replay/gazebo_diagnostics.jsonl)
中首次到达时间、末帧误差、行程和请求计数均与首轮一致。全局路线就绪时的 242 次局部请求
有 106 次返回可用轨迹。136 次未就绪中，直线 44 次、斜向 40 次、沿 Y 轴 40 次
存在动态障碍剩余预测时间不足 2 s 的情况，合计 124 次，占未就绪请求的 91.2%。

[公共局部规划](../../../src/navigation/planner/grid_local/src/grid_local.cpp) 在构建引导栅格时要求
动态障碍预测覆盖接下来 2 s。只要其中一个预测不足，当前逻辑就会拒绝该批引导格，
此时还没有进入 NeuPAN 求解。其余 12 次原因没有进一步区分。诊断中没有记录到
Python 求解异常或通信超时。本次保留了既有判定条件，未放宽预测时效或碰撞约束。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 三维障碍体素二维列投影 \(\mathcal{O}_{2\mathrm{D}} = \operatorname{TopK}_{100}\bigl\{(x_c, y_c) \mid \exists z \in [z_{\mathrm{low}}, z_{\mathrm{high}}],\ \mathrm{occ}(x,y,z)\bigr\}\) | \(z_{\mathrm{low}} = z_0 + 0.01\)，\(z_{\mathrm{high}} = z_0 + H + m_{\mathrm{safe}}\) | `src/navigation/planner/neupan/src/solver.cpp` | `occupied`、`NeuPanSolver::solve` | 在局部窗 `range = 2 * max_speed_mps + 1.0` 内按 XY 列扫描车体高度区间内的 `Occupancy::kOccupied` 体素，通过 `std::partial_sort` 取平面距离最近的至多 `limit = 100` 个相对坐标点 |
| 等比几何缩放与引导线重采样 \(s = \min\bigl(\frac{L_{\mathrm{model}}}{L_{\mathrm{robot}}},\ \frac{W_{\mathrm{model}}}{W_{\mathrm{robot}}}\bigr)\) | \(L_{\mathrm{model}}\times W_{\mathrm{model}}\) 为预训练矩形包络，\(s\) 为等比缩放系数 | `src/navigation/planner/neupan/worker.py` | `load`、`solve` (`scale`, `ref`, `path`) | `load()` 固定加载 `example/convex_obs/omni/planner.yaml`（`T = 10`, `dt = 0.1`, `kinematics = "omni"`）；请求坐标与限速均乘 `scale` 映射至官方模型尺度，`guide` 按 `ref * model.dt` 弧长重采样并计算连续展开航向 `np.unwrap(np.arctan2(dy, dx))` |
| DUNE + PAN 无状态前向求解 \(\mathbf{u}_0, \{\mathbf{x}_k, \mathbf{v}_k\}_{k=0}^{T} = \mathcal{F}_{\mathrm{NeuPAN}}(\mathbf{x}_0, \mathcal{O}_{2\mathrm{D}} \cdot s)\) | \(\mathbf{x}_0 = [0, 0, \psi]^\top\) 为局部相对位姿，\(\psi\) 为实测偏航角 | `src/navigation/planner/neupan/worker.py`、`src/navigation/planner/neupan/src/solver.cpp` | `solve` (`model(...)`)、`NeuPanSolver::NeuPanSolver`、`receive` | 每帧调用 `model.reset()` 并重置 `pan.current_nom_values`、`dune_layer.min_distance = inf`，以引导首段切向 `heading[0]` 预填 `cur_vel_array`；C++ 侧通过 `AF_UNIX` `SOCK_SEQPACKET` 与隔离进程（`-I`）通信，初始化上限 30000 ms，单帧超时 180 ms |
| 尺度还原与等比时间拉伸 \(f = \max\left(1,\ \frac{\max\lVert\mathbf{v}\rVert}{v_{\mathrm{cruise}}},\ \frac{\max\lVert\Delta\mathbf{p}\rVert}{v_{\mathrm{cruise}}\Delta t}\right)\) | \(f \ge 1\) 为均匀减速拉伸因子，\(\Delta t = 0.1\,\text{s}\) | `src/navigation/planner/neupan/worker.py`、`src/navigation/planner/neupan/src/solver.cpp` | `solve` (`factor`, `xy`, `v`)、`NeuPanSolver::solve` | 将 `opt_state_list` 与 `vel_tensor`（首步使用 `action[:, 0]`）除以 `scale` 还原到物理尺度；若超速则按 `t = np.arange(T+1) / factor` 线性插值并令输出速度除以 `factor`；C++ 侧解析 11 个 `(delta.x, delta.y, v.x, v.y)` 样本并再次校验步长与速度上界 |
| 分段速度租约与双路径安全复核 \(\mathbf{p}_{\mathrm{cmd}}(t) = \mathbf{p}_0 + \sum \mathbf{v}_k \Delta t_k\) | \(\Delta t_k\) 截断至 `valid_until_ns - now` 租约期限 | `src/navigation/planner/grid_local/src/grid_local.cpp` | `localPlanImpl` (`LocalTrajectory::kNeuPan`, `safe`, `commanded`) | C++ 侧同时对预测位姿 `positions` 和租约期积分位置 `commanded` 调用 `VolumeGuard`（`safe`）复核 2D 地形、3D 体素与分时动态障碍（NeuPAN 网络本身未接收动态障碍速度）；通过后标记 `TranslationMode::kTimedVelocity`，失败则输出 `kUnsafe` 不回退 |
