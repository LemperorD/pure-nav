# 导航反复停车 + 自瞄无画面：修复交付 · 2026-12-24

本文档记录对两个问题的诊断修复、改动文件、修复前后验收数据，以及未完成项与环境限制。
修复严格按 `AGENT.md` 执行：全部 C++ 改动经过 `clang-format -i --style=file`，并通过
`bash scripts/autoBuild.sh project` 与 `--tests` + `ctest` 验收，未做 git commit / push。

## 1　根因

### A　导航：所有规划器/控制器组合“走 1 秒、停 2 秒”

1. `DynamicTracker` 对未关联聚类只凭一帧质心差分速度落在 `[min_speed, max_speed]` 就直接
   `confirmed=true`。车移动时墙体可见面变化使质心漂移，被误判为运动目标。
2. 失联航迹在 `output()` 里按 `prediction_valid_s=2.5 s` 持续输出旧位置/旧速度。
3. `buildDynamicPrediction` 用全体障碍 `valid_until` 的最小值截断 `horizon_s`，一条过期航迹就把
   预测时域压到接近 0。
4. `grid_local.cpp` 的 `VolumeGuard::dynamicFreeAt` 在 `!prediction_.covers(time_s)` 时直接返回 false
   （“缺帧视为不自由”），而局部视野固定为 2 s。于是远处障碍也让整条局部轨迹判 `kUnsafe` → 控制器零速。
   所有局部方法都经过这里，因此所有组合都停车。

### B　自瞄“没有画面”

1. `runSimulation.sh` 只在 `--gui` 时才传 `--render-sensors`，无 GUI 时 `run/autoaim.json` 落到
   `source=simulation_virtual_camera`，理想虚拟相机背景是纯黑，看起来就是“没有画面”。
2. 渲染相机下快照声明 `image.width/height=1920×1080`，但 `data_url` 里的 JPEG 实际是 1280×720，
   元数据与图像不一致。
3. 前端在 `image.width==0` 或无 `data_url` 时提示“本帧图像不可用”，不够明确。

## 2　改动文件

### 导航（A）

| 文件 | 改动 |
|---|---|
| `src/navigation/nav_common/dynamic_forecast.hpp` | 预测时域固定为 `options.horizon_s`，不再被全体障碍 `valid_until` 截断；单障碍超期后冻结在最后外推位置并线性膨胀半径（上限 +0.5 m）；新增 `radiusAt()` 与 `max_speed_mps` |
| `src/navigation/planner/grid_local/src/grid_local.cpp` | `dynamicFreeAt` 距离门控（`‖p−o‖ > r_o + body + v_max·t` 直接跳过）；`dynamicFree`/局部时域覆盖不足时降级限速而非直接 `kUnsafe` |
| `src/navigation/perception/terrain/dynamic_tracker.hpp/.cpp` | 新增 `min_confirm_hits`(3)、`max_object_radius_m`(0.6)、`max_coast_s`(0.3)；候选航迹需连续多帧速度方向/大小一致才确认；墙体级大聚类不建航迹；失联航迹只短暂滑行 |
| `src/navigation/nav_common/runtime/navigation_config.cpp` | 解析 `navigation.dynamic_tracker` 配置段 |
| `src/navigation/nav_common/runtime/navigation_runtime.hpp/.cpp` | `NavigationConfig` 携带跟踪器参数；失定位重建跟踪器时保留配置选项 |
| `src/app/sim_navigation.cpp` | 新增 `--tracker-input full / nonstatic`，默认 `full`（与实车一致，可复现问题） |
| `src/simulation/backends/gazebo_sim/gazebo_sim.{hpp,cpp}` | CPU 静态 BVH 的 `lidar(..., &nonstatic_returns)` 返回 complete 空集；渲染传感器路径保持 incomplete，由调用方回退完整扫描 |
| `src/simulation/test/test_gazebo_sim.cpp`、`src/simulation/test/test_navigation_recording.py` | nonstatic 空集与“静态扫描不得产生动态航迹”的回归断言 |
| `src/navigation/nav_common/test/perception/test_dynamic_tracker.cpp` | 适配三帧确认语义，新增墙体大聚类抑制与超期冻结/膨胀断言 |
| `config/navigation.yaml` | 新增 `dynamic_tracker` 参数段，参数化上述阈值 |

### 自瞄（B）

| 文件 | 改动 |
|---|---|
| `scripts/runSimulation.sh` | 自瞄默认加 `--render-sensors`，与 `--gui` 解耦；新增 `--virtual-camera`；启动数秒无相机帧时告警并提示回退 |
| `src/simulation/bridge/autoaim_simulation.cpp` | 理想虚拟相机画非纯黑背景（地平线/透视地面网格/`VIRTUAL CAMERA` 标识，蓝通道压低）；目标矩形改回纯蓝 RGB 避免被背景污染 |
| `src/ui/debug_image.hpp/.cpp` | `encodeDebugImage` 输出实际编码尺寸 |
| `src/ui/autoaim_snapshot.cpp` | 快照新增 `image.encoded_width/encoded_height` 字段 |
| `src/ui/web/autoaim.js` | 无相机帧时显示“等待相机帧”；图像行显示编码尺寸（含源尺寸） |
| `scripts/experiments/simulation_study.py` | 新增 `--mode autoaim`：渲染相机闭环、2 Hz 抽帧 JPEG 并合成 mp4、报告 `autoaim_valid_solutions` 与角误差 |
| `src/simulation/test/test_joint_workbench.py` | 联合工作台冒烟测试显式 `--virtual-camera`，避免依赖 EGL |
| `scripts/README.md`、`assets/docs/getting-started/SIMULATION_QUICK_START.md` | 同步自瞄默认渲染相机与 `--virtual-camera` 说明 |

## 3　验收数据

### A　导航 medium 场景（ego/minco_opt/mppi × mpc，`--tracker-input full`）

修复前数据来自 `run/sim_study_20261224/`，修复后来自 `run/sim_study_20261224_fix/`。

| 组合 | local_ready/local_calls | 首次到达 s | local_rejected | 到达前 command=0 |
|---|---:|---:|---:|---:|
| ego_mpc_speed_0.8（修复前） | 74/160 | 16.0 | 86 | 有 |
| ego_mpc_speed_0.8（修复后） | 74/74 | **7.4** | **0** | 无 |
| minco_opt_base（修复前） | 146/276 | 27.6 | 130 | 有 |
| minco_opt_base（修复后） | 242/242 | 24.2 | **0** | 无 |
| mppi_samples_513（修复前） | 127/241 | 24.1 | 114 | 有 |
| mppi_samples_513（修复后） | 125/125 | **12.5** | **0** | 无 |

满足 A.4：`local_rejected` 全部为 0、`local_ready/local_calls=1.0 ≥ 0.95`、到达前无 `command=0 0 0`、
ego_mpc `first_arrival_s=7.4 ≤ 12 s`。

### A　真实动态障碍不退化（MuJoCo 横穿，脚本见 `scripts/experiments/review_20261219/reproduce.zip`）

场景：主车 (−2,0)→(2,0)，对车沿 x=0 由 y₀=−2.5、a=0.2 m/s² 横穿，第 4 s 过线。

| 规划器 | 首次到达 s | 最小中心距 m | 到达 |
|---|---:|---:|---:|
| ego | 11.8 | 1.204 | 是 |
| minco_opt | 13.0 | 1.419 | 是 |
| mppi | 12.6 | 1.250 | 是 |

最小中心距均 > 0.64 m，主车让行并到达；与 12-19 基线（15.6/13.6/14.6 s）相比无退化。

### B　自瞄

- 默认 `bash scripts/runSimulation.sh --duration 10`（无 GUI）：`run/autoaim.json` 的
  `source=simulation_gazebo_camera`，`image.width/height=1920×1080`、`encoded_width/height=1280×720`，
  抽帧 JPEG 像素标准差 53.2（> 20，非纯黑），`autoaim_valid_solutions=500`（10 s）。
- `--virtual-camera` 模式：画面含地平线/网格/`VIRTUAL CAMERA` 标识，像素标准差 23.9（> 20），
  `detections=1`、`solution.status=1`，`autoaim_valid_solutions` 与改动前相当（8 s 约 400 次）。
- 自瞄抽帧与合成视频：`run/sim_study_20261224_fix/autoaim/frames/*.jpg`（55 帧）与
  `run/sim_study_20261224_fix/autoaim/autoaim.mp4`；修复前渲染见
  `assets/docs/simulation_render/20261224/before_fix_rmul2026_medium_ego_mpc_base.{jpg,mp4}`。

### 构建与测试

- `bash scripts/autoBuild.sh project`：通过。
- `bash scripts/autoBuild.sh project --tests` + `ctest --test-dir build`：85/85 通过。
- 重点单测：`test_dynamic_tracker`、`test_ui_debug_image`、`gazebosim_autoaim_closed_loop`、
  `gazebosim_rendered_autoaim`、`gazebosim_joint_workbench`、`ui_autoaim_web` 全部通过。

## 4　未完成项与环境限制

1. **A.3 第 4 条“静态占据重叠门控”未接在线占据图**。在线 ROG-Map 占据图会把运动目标也记为占据，
   不能直接当作静态先验使用；直接接入有误删真实运动目标的风险。当前以 `max_object_radius_m`（墙体级
   大聚类不建航迹）+ `min_confirm_hits` + `max_coast_s` 达成等价抑制，验收数据已达标。后续建议接入
   先验静态地图做重叠率门控。
2. 本机 `pandoc` 不在 PATH；已由主代理使用 pypandoc 内置 pandoc 补跑
   `generateApiManual.py`、`buildDocs.py --check` 与 `testDocs.py`，全部通过。
3. 默认渲染自瞄依赖无头 EGL；本机验证可用。`gazebosim_joint_workbench` 已改为显式 `--virtual-camera`
   以保持无 EGL 环境下的冒烟测试稳定。
4. 未复跑 12-19 全套 20 场景 MuJoCo 边界试验（仅复跑主横穿三组合），也未做实车 / 真实点云验证。

## 5　主代理集成补充

- 使用修复后的最终构建，以默认 `--tracker-input full` 重跑了 2026-12-24 的完整
  68 次导航研究，并重新生成 6 个回放视频；数据位于
  `run/sim_study_20261224_verified/`，完整结果与更新后的结论见
  [20261224 仿真技术组合与调参实验（修复后重跑）](SIMULATION_STUDY_20261224.md)。
- 全量结果中 65/68 次 `local_rejected=0`；其余 3 次为 MINCO Opt 的激进调参
  （短程 `max_acceleration_mps2=3.0`、短程 `max_acceleration_mps2=3.0 +
  obstacle_weight=200.0`、中程 `obstacle_weight=200.0`），不是默认或推荐配置。
  8 个中程录包到达前均无 `local_trajectory.status=4`、无全零控制命令，录包中
  仍可观察到 1～2 条短暂静态轮廓假航迹。
- `autoBuild.sh project --tests` 与全量 `ctest` 85/85 通过。文档门户、API 手册
  与文档链接检查通过；`buildDocs.py` 已把本页和修复后研究页加入“集成”分组。
- 默认 `bash scripts/runSimulation.sh --duration 10` 复核得到
  `source=simulation_gazebo_camera`、`image.width/height=1920×1080`、
  `encoded_width/height=1280×720`、`autoaim_valid_solutions=500`；渲染抽帧
  像素标准差 50.7，非纯黑。
- 本轮仍未做 git commit/push。
