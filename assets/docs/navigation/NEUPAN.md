# NeuPAN 局部规划与 Gazebo 普通移动对比

`grid_esdf_neupan` 已接入 [C++ 工厂](../../../src/navigation/nav_common/planner/factory.cpp)、
[后端配置](../../../src/navigation/nav_common/planner/backends/grid_esdf_neupan/config.yaml)
和仿真命令行。默认仍使用 `grid_esdf_ego`。NeuPAN 返回带时间的位置与参考平移速度，
控制器负责跟踪和航向。本文仅测试普通移动，未启用持续自转。

## 复现

从项目根目录执行。首次安装需要 Git、uv 和网络。`--neupan` 安装可选的 Python 3.10
CPU 环境和[固定版本的官方代码与权重](https://github.com/hanruihua/NeuPAN/tree/d225c3862654ade30ccd19455997f615a689a670)
至 `.cache/neupan/`。正常构建其他规划器无需下载这些依赖。已安装的环境由 C++ 直接启动，
不需要激活虚拟环境。上游代码和模型不随本仓库分发。

```bash
bash scripts/autoBuild.sh project --neupan --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
ctest --test-dir build -R grid_esdf --output-on-failure
source scripts/guganavResources.sh
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --planner grid_esdf_neupan --controller mpc --goal -3.8 3.5 \
  --duration 10 --fast --require-arrival --snapshot /tmp/neupan-sim.json
python3 scripts/experiments/neupan_replay/benchmark.py > /tmp/planner-results.jsonl
```

[对比脚本](../../../scripts/experiments/neupan_replay/benchmark.py) 支持只跑一个任务，
例如 `--task lateral`。每次仿真使用独立进程，按顺序运行。测试采用现有
[Gazebo Sim 配置](../../../config/simulation/gazebosim.yaml) 和 RMUL 2026 世界，
由物理场景提供定位与地形真值。CPU 为 Intel Core Ultra 7 255HX，Release 构建。

## 适配方式与限制

- 与 EGO、MINCO 共用二维 JPS 与 ESDF 全局规划，以及基于新地形和动态障碍扫掠的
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
  地图系参考速度，超限时统一放慢并重采样，同时复核分段速度与车体扫掠。位置已满足
  而航向仍未满足时，仅给出当前位置、零平移速度和目标朝向。

## 试验条件与指标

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
