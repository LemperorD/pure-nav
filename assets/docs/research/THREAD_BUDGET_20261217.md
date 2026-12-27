# 多赛季地图仿真、模块占用与少线程板卡线程方案

2026-12-17。目标：在多个赛季的 RMUL/RMUC 地图上重复运行导航闭环，采集模块时间、
进程/线程和内存占用，并给出面向少于当前 20 逻辑线程板卡的线程配置方案。

**先说明测量边界：** 本次闭环入口是 `pure_nav_sim_navigation`，它使用真值定位、
CPU 真值雷达/地形，导航算法在同一个主线程里顺序运行。它**不是** `pure_nav_navigation_process`
的 8 线程自主运行拓扑，因此进程线程数不能直接当作实机线程数；算法单次耗时和地图差异
可以用于预算。生产导航所需的 SLAM、真实驱动、ONNX/CUDA 自瞄模型和真实设备后端未在
本轮闭环中运行。详见[测量边界](#测量边界)。

## 1. 环境和测试方法

- 主机：Intel i7-12700H，14 物理核 / 20 逻辑线程，31 GiB RAM，Linux 6.8。
- 仿真：Gazebo Sim 8，`simulation_robot` 红方，CPU 真值扫描/地形，未开渲染/GPU 传感器。
- 入口：`bin/pure_nav_sim_navigation --fast --profile --require-arrival`
- 每张可运行地图跑 3 次，每次 15 s 仿真时间；记录 `--profile` 阶段耗时、`/usr/bin/time -v`
  的用户/系统 CPU 与最大 RSS，并分别采样进程线程数。
- 目标不是从起终点跨全场导航，而是在真值地形上选出**带机器人足迹净空的可达短目标**，
  用于覆盖地形、占据、动态障碍、全局/局部规划和控制链路。目标由“当前真值表面栅格
  + 机器人足印膨胀 + Dijkstra”选出，路径长度见表。
- 可复现数据：[矩阵原始结果](../simulation_render/20261217/thread_budget/matrix_results.json)、
  [汇总](../simulation_render/20261217/thread_budget/summary.json)、
  [运行时探针](../simulation_render/20261217/thread_budget/runtime_probes.json)。

<a id="测量边界"></a>

### 测量边界

仿真进程只启动一个导航主循环；`pure_nav_sim_navigation` 中的 Gazebo/库线程池会创建约
29 个 OS 线程，但导航模块没有独立的 8 个 worker 线程。导航逻辑主要在主线程执行，
进程另有 Gazebo 库线程池开销。因此：

- 模块耗时来自主线程上的 `steady_clock`，单位为“单调用 ms”，是本机计算结果；
- 生产 `pure_nav_navigation_process` 的 8 个应用线程和调度行为来自代码/文档清点，
  不是本轮实测；
- 真实 `Livox`/相机驱动、SLAM、ROG-Map 真实扫描、真实地形和 ONNX/CUDA 自瞄均未纳入
  闭环，不能把仿真进程的总 CPU 当作目标板需求；
- `--profile` 的 `lidar_scan`/`terrain_truth`/`physics` 是仿真真值层，生产上分别由
  驱动+LIO、感知地形和真实物理环境替代，不能直接相加当作机器人负载。

## 2. 地图功能结果

5 张可用地图均 3/3 次到达，`--require-arrival` 通过（到达点与目标距离约 0.07–0.10 m）：

| 地图 | 目标 (x, y) m | 规划路径 | 首次到达 | 重复结果 | 峰值 RSS |
| --- | --- | ---: | ---: | --- | ---: |
| RMUL 2025 | (-2.90, 2.10) | 2.40 m | 8.0 s | 3/3 | 575 MiB |
| RMUL 2026 | (-3.50, 1.70) | 2.22 m | 9.6 s | 3/3 | 556 MiB |
| RMUL 2027 | (-4.10, 1.50) | 2.11 m | 5.6 s | 3/3 | 558 MiB |
| RMUC 2025 | (4.40, 9.50) | 1.07 m | 8.4 s | 3/3 | 612 MiB |
| RMUC 2026 | (9.50, 1.00) | 1.21 m | 7.4 s | 3/3 | 618 MiB |

**2024 赛季地图当前不可导航。** RMUL 2024 和 RMUC 2024 真值地形中没有任何
`kFlat` 可达格；地面被分类为 `kPassage`（RMUL 2024：2671 个 passage、958 个 obstacle；
RMUC 2024：5254 个 passage、5858 个 obstacle），`TerrainGuard` 明确拒绝
`kPassage`，因此 1 m 前向目标也没有产生有效命令。2024 模型来自旧场景，可能有
屋顶/夹层几何；当前地形适配器没有净空通道的横向连通证据，不能自动放行。这不是
线程问题，而是导航地形语义边界。若要支持 2024 赛季，需要单独修复地形适配或明确
允许经过验证的通道，并重新做导航验收。

RMUC 2025/2026 的可用目标较短（约 1 m）。更长的候选目标在本次地形/足印检查下
没有形成有效路径；因此本次结果验证的是**短距离模块闭环**，不是 2024 或全场地
长距离自主导航。当前仓库未提供 RMUC 2027 的 `*_world.sdf` 和出生点，因此未测试；
RMUL 2027 已接入并完成上述测试。

## 3. 占用测量

### 3.1 进程、线程和内存

| 进程/探针 | 结果 |
| --- | --- |
| `pure_nav_sim_navigation`（导航+Gazebo） | 导航主循环单线程；峰值约 29 个 OS 线程（含 Gazebo/库线程池），进程合计约 8.67 s CPU / 10 s 仿真，其中 profile 阶段合计约 6.22 s（含调试快照和物理） |
| `pure_nav_sim_navigation` + 虚拟自瞄 | 同样 29 个线程峰值；自动瞄准阶段额外约 1.2 ms/帧 |
| 峰值 RSS（15 s 仿真） | 556–618 MiB，含 Gazebo 场景、调试快照和回环对象；不是实车进程内存 |
| `pure_nav_ui_process`（空闲） | 3 个 Python 线程，约 22.6 MiB；HTTP 请求另有临时线程 |

仿真的 29 个线程不应被当作机器人上的导航线程数：实际 `pure_nav_navigation_process`
的自主模式为 8 个应用线程（协调/输入 + 7 个工作线程），开启 `debug_snapshot` 再加
1 个 20 Hz 快照线程。SLAM 算法在本仓库内没有另开线程；SLAM 和地形在各自 worker 中同步调用。

### 3.2 阶段耗时（本机主线程，5 张地图范围）

下表是每个调用的均值/p95；“单核占用”按列出的运行频率计算：
`每调用均值 × 频率 / 1000`。生产列的频率来自 `config/navigation.yaml` 与输入
`scan_duration_ms: 100`，但 `terrain_truth`/`lidar_scan` 是仿真替代层，生产不可直接照搬。

| 阶段 | 仿真频率 | 平均耗时范围 ms | p95 范围 ms | 仿真单核占用 | 生产假设 |
| --- | ---: | ---: | ---: | ---: | --- |
| 雷达扫描 `lidar_scan`* | 5 Hz | 4.11–14.56 | 5.91–21.39 | 2.1–7.3% | 真驱动/LIO 替换 |
| 真值地表 `terrain_truth`* | 5 Hz | 1.62–20.90 | 2.21–27.06 | 0.8–10.5% | 真实地形模块替换 |
| 占据更新 `occupancy_mapper` | 5 Hz | 11.98–14.86 | 16.75–19.47 | 6.0–7.4% | 10 Hz 时常约 12–15% 单核 |
| 动态障碍跟踪 `dynamic_tracker` | 5 Hz | 0.18–0.37 | 0.23–0.48 | <0.2% | 10 Hz 时约 0.2–0.4% |
| 全局规划 `global_plan` | 5 Hz；恢复/未就绪时更密 | 0.52–3.88 | 0.70–5.60 | 见下 | 5 Hz 时约 0.26–1.94% |
| 局部规划 `local_plan` | 10 Hz | 0.10–0.17 | 0.37–0.53 | 0.1–0.2% | 50 Hz 时均值约 0.5–0.8%，p95 约 1.9–2.6% |
| 控制 `control`（MPC） | 50 Hz | 0.15–0.22 | 0.63–0.84 | 0.8–1.1% | 50 Hz 时 p95 约 3.1–4.2% |
| 仿真物理 `physics`* | 50 Hz | 4.35–5.16（20 步/次） | 6.78–7.49 | 21.8–25.8% | Gazebo 专用 |
| 导航调试快照 `debug_snapshot` | 25 Hz | 7.40–17.99 | 9.06–20.98 | 18.5–45.0% | 20 Hz 时约 15–36%，默认应关闭 |
| 仿真自瞄 `autoaim`* | 50 Hz | 1.22–1.24 | 2.67–2.77 | 约 6.1% | 生产 ONNX/CUDA 未测 |

由表可见，本机单线程上的**确定性导航算法**（占据、动态、规划、控制）在按生产
频率折算后约 0.14–0.19 个单核，其中占据更新占大头；`debug_snapshot` 与仿真物理
比所有导航算法阶段都重。`global_plan` 的仿真调用次数受“全局状态未就绪/到达后”影响，
不应直接把仿真的 15 s 计数当作生产频率；生产全局规划线程固定 5 Hz，应按每次调用
成本估算。

### 3.3 自动瞄准和 OpenCV

仿真自瞄使用虚拟相机、颜色检测和恒速跟踪，`autoaim` 阶段 1.22–1.24 ms/帧
（含虚拟目标绘制和自瞄快照），50 Hz 下约占一个逻辑核的 6.1%。这不是生产自瞄：
生产默认是 ONNX 检测 + 整车 EKF + 四路并行预测，模型和真实相机/后端不在仓库环境内。

生产 autoaim 另有两类线程风险：

1. `special_targets.enabled: true` 时，每帧创建最多 4 个 `std::async` 预测任务
   （车辆、前哨、大小符），再加上 ONNX Runtime 的 2 个 intra-op 线程；自瞄主线程 +
   4 async + rune ONNX 线程是最高峰组合。
2. `armor_network` 预处理使用 `cv::resize`。本机 OpenCV 默认线程数为 20；Python
   探针（进程本身另有 20 个线程）在 1080p `resize` 后总线程数从 20 增加到 39。设置
   `OPENCV_FOR_THREADS_NUM=1` 后没有新增线程。生产 autoaim 进程应显式调用
   `cv::setNumThreads(1)` 或启动前设置该环境变量，否则线程预算会被库线程池打破。

### 3.4 规划/控制算法对照（RMUL 2026，同一短目标）

单次对照，非严格算法基准；到达时间来自 30 s 内有效到达，耗时来自 15 s 运行的
`local_plan`/`control` 阶段：

| 配置 | 首次到达 | local_plan 均值 / p95 | global_plan 均值 | control 均值 |
| --- | ---: | ---: | ---: | ---: |
| `grid_esdf_ego` + `mpc`（仿真默认，3 次矩阵） | 9.6 s | 0.151 / 0.501 ms | 0.555 ms | 0.197 ms |
| `astar` + `mpc` | 4.6 s | 0.554 / 0.722 ms | 0.534 ms | 0.191 ms |
| `grid_esdf_minco` + `mpc` | 16.6 s | 0.217 / 0.470 ms | 0.763 ms | 0.273 ms |
| `grid_esdf_minco_opt` + `mpc` | 20.0 s | 0.844 / 3.149 ms | 1.402 ms | 0.181 ms |
| `grid_esdf_mppi` + `mpc` | 22.2 s | 0.303 / 1.041 ms | 0.829 ms | 0.164 ms |
| `grid_esdf_ego` + `omni_pid` | 18.0 s | 0.212 / 0.558 ms | 0.818 ms | 0.037 ms |

同一目标下所有变体最终都能到达，但耗时差别明显。若以“小线程板先保证实时”为目标，
优先选默认 `grid_esdf_ego` 或 `astar`；`grid_esdf_minco_opt` 的局部规划均值约为默认的
5.6 倍，且首次到达更晚。`omni_pid` 的控制计算更便宜，但在该未重新调参的短目标上
到达更慢；不能只按 CPU 选择控制器。

## 4. 当前线程清点（按源码，不是仿真进程的 29 线程）

| 模块/进程 | OS 线程 | 依据与备注 |
| --- | ---: | --- |
| `pure_nav` 总进程 | 1 | 启动、监控、回收子进程 |
| `driver` | 已知约 8+sdk | Livox：2 应用线程（点云/IMU）+ SDK 4 个 IO/检测线程 = 6；Hik：1 应用线程，MVS SDK 另可能有内部线程；串口：1。当前默认 `config/driver.yaml` 为 `modules: [livox, serial, hik]`，按实际硬件裁剪 |
| `navigation` 自主 | 8 | 协调/输入主线程 + SLAM、预处理、地形、决策、全局规划、局部规划、控制 |
| `navigation` 调试 | +1 | `debug_snapshot` 非空时增加 20 Hz 线程；默认配置非空 |
| `auto_aim` 主线程 | 1 | 取帧、车辆检测、跟踪/解算、发布 |
| `auto_aim` 并行预测 | 最多 +4 | `special_targets.enabled=true` 时每帧 `std::async` 4 个预测任务 |
| `auto_aim` 检测 | +2/会话，瞬时 | ONNX CPU `num_threads: 2`；rune ONNX 可与并行预测同时存在 |
| `auto_aim` 库线程池 | 未限制 | OpenCV pthread 池默认等于逻辑线程数；OpenVINO/OpenMP/TBB 可能另有线程；设备后端线程未计 |
| `navigation` 无额外库池 | 0 | 导航进程未链接 OpenCV/TBB/OpenMP；SLAM/ROG-Map/M-detector 在本仓库中没有创建 worker 线程 |
| `ui` | 3（空闲） | Python 主线程 + 导航/自瞄两个 HTTP server 线程；请求期间再加临时线程；关闭 UI 可全部省掉 |

线程编排来源：[`navigation.cpp`](../../../src/app/navigation.cpp)、
[`parallel_predictors.cpp`](../../../src/auto_aim/autoaim_common/runtime/parallel_predictors.cpp)、
[`auto_aim.cpp`](../../../src/app/auto_aim.cpp)、
[`livox_driver.cpp`](../../../src/driver/livox_driver/src/livox_driver.cpp)。导航的 8 线程
依据见[导航线程与数据流](../architecture/NAVIGATION_THREAD_TOPOLOGY.md)。

**线程数不等于 CPU 需求。** 仿真进程出现 29 个线程但导航逻辑主要在 1 个主线程；
驱动和周期 worker 大部分时间阻塞。真正的风险是：8/12 线程板上的总 OS 线程数
很容易超过硬件线程数，且 autoaim 的 OpenCV/ONNX 与 `std::async` 峰值、导航的
定位/规划突发会叠加，造成调度抖动。当前程序没有设置线程亲和性或逐线程优先级。

## 5. 少线程板卡方案

### 5.1 立即可以做的配置级降载（不改源码）

```yaml
# config/pure_nav.yaml：比赛时关闭 UI（片段，保留进程管理）
processes:
  - name: auto_aim
    enabled: true
  - name: ui
    enabled: false

# config/navigation.yaml
debug_snapshot: ""
scheduling:
  decision_hz: 10
  global_planning_hz: 5   # 8 线程板可降到 2-3
  local_planning_hz: 50   # 8 线程板可降到 20-25；控制仍保留 50

# config/autoaim.yaml
debug_snapshot: ""
special_targets:
  enabled: false          # 仅车辆目标时；需要大小符/前哨则保留并计线程
```

- `config/navigation.yaml`：`debug_snapshot: ""`；有 Web 目标需求时才保留快照。
- `config/autoaim.yaml`：`debug_snapshot: ""`；如果角色只需要车辆目标，设
  `special_targets.enabled: false`，否则保留并计入 4 个 async 线程。
- `config/autoaim.yaml` 检测器：无 GPU 时 ONNX `num_threads: 1`；有 CUDA/TensorRT
  时优先 GPU 检测。OpenVINO 当前没有暴露线程数配置，若使用需补代码/环境约束。
- `config/driver.yaml`：只启用实际硬件模块。当前默认
  `modules: [livox, serial, hik]` 同时启用雷达、底盘串口与相机，按实际硬件裁剪。
- 导航频率：8 线程板可先把 `local_planning_hz` 从 50 降到 20–25、`global_planning_hz`
  从 5 降到 2–3；`control` 保持 50 Hz。**这些降频省 CPU，不会减少线程数。**
- `occupancy_mapping` 不要盲目关闭：`grid_esdf_*` 局部规划的 `terrain.volume` 来自
  ROG-Map；除非换用不依赖体积的规划器，否则它是功能依赖。
- 调试/比赛日志设 `PURE_NAV_LOG_LEVEL=warn` 或更高，关闭可选文件日志。

启动环境（在 `pure_nav` 之前 export）：

```bash
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export MKL_NUM_THREADS=1
export OPENCV_FOR_THREADS_NUM=1
export PURE_NAV_LOG_LEVEL=warn
bin/pure_nav
```

`OPENCV_FOR_THREADS_NUM=1` 在进程启动前设置比运行时补救更可靠；代码加入
`cv::setNumThreads(1)` 则更彻底，见下一节。

### 5.2 要把线程数真正压到更小，必须补的代码能力

当前导航自主模式的 8 线程拓扑是 `src/app/navigation.cpp` 硬编码的，配置里没有
`threads`/`worker_count`；仅改频率无法把 8 降到 6。建议增加 `scheduling.worker_mode`
（或等价字段）：

| 模式 | 线程 | 组合 |
| --- | ---: | --- |
| `full` | 8 | 保持现有；调试快照另加 1 |
| `reduced` | 6 | 无 `preprocess` 时去掉预处理 worker；决策与全局规划共享一个线程；保留 SLAM、地形、局部规划、控制 |
| `compact` | 5 | 在 reduced 基础上把 SLAM 并入输入协调线程；适合只要求 10 Hz 级定位的小板；需验证输入背压和定位延迟 |

优先级：控制线程保留独立（50 Hz），局部规划与 SLAM 次之；不要为了省线程把
控制并入局部规划循环。`preprocess` 只有在真实 backend 提供回调时才值得保留。

自瞄侧建议增加：

- `special_targets.workers` 或 `parallel: false`：把每帧 4 次 `std::async` 改成
  持久 1–2 线程池或主线程顺序执行，避免每帧创建/回收 4 个线程；要求全目标时也
  保持 1–2 线程。
- `cv::setNumThreads(1)` 和 OpenVINO 推理线程配置；ONNX 线程已经在配置里可调。
- 设备后端必须在文档中声明其线程数；当前 `AutoAimBackend` 可能隐含相机/云台线程。
- 在 `pure_nav` 总入口增加每进程 CPU 亲和性/`nice` 配置（可复用 `sched_setaffinity`、
  systemd CPUAffinity，或由包装脚本设置）；逐线程优先级可在导航控制线程单独设置，
  但需实测后再启用。

### 5.3 按目标板逻辑线程数的建议

下表的线程数是**应用/SDK 线程的起点**，不含 OS 内核线程和设备后端内部线程。
因为当前 driver SDK 已有约 8 个线程（Hik MVS 可能更多），严格做到“应用线程总数
不超过硬件线程数”在 8 线程板上用现有驱动是不现实的；下面的方案依靠多数线程阻塞
和优先级来使用 8 线程板，必须实测抖动。

| 目标板逻辑线程 | 导航 | 自瞄 | 驱动 + 总入口 | UI/调试 | 适用判断 |
| ---: | --- | --- | --- | --- | --- |
| ≥16 | full 8（或 reduced 6） | 4 async + 检测（有 GPU 优先） | 已知约 8+sdk + 总入口 1 | 关闭 | 全功能候选；按实际后端复测 |
| 12 | reduced 6 | 全目标 5，或仅车辆 2 | 已知约 8+sdk + 总入口 1 | 关闭 | 建议的全功能最低档；重点限制 ONNX/OpenCV 线程 |
| 8 | compact 5–6 | 顺序/持久 1–2，仅车辆或 GPU | 已知约 8+sdk + 总入口 1 | 关闭 | 压缩模式；driver SDK 自身已接近/超过 8 线程；全目标 + CPU ONNX 不建议 |
| 4 | 不建议 | 不建议在板内运行全目标 | driver 仍需实际硬件线程 | 关闭 | 仅遥控/建图或把自瞄外置到协处理器 |

若必须在 4–8 线程板上保留大小符/前哨并行预测、CPU ONNX 和完整驱动，应优先考虑：
GPU/NPU 检测、把 autoaim 或 UI 移到独立计算单元、或替换 Livox SDK 的线程结构；
这些不是现有配置能解决的。

CPU 亲和性的建议分组（若实现进程级 affinity）：

- 16 线程：OS/系统 0–1；driver 2–4；navigation 5–12；autoaim 13–15；UI 关闭。
- 12 线程：OS 0；driver 1–2；navigation 3–8（reduced 6 线程）；autoaim 9–11。
- 8 线程：driver 0–1（长时间阻塞的 SDK 线程会共享）；navigation 2–6；
  autoaim/其他 7；控制线程必须优先于调试/UI（后者关闭）。

这些分组是起点，不是硬实时保证；当前 `pure_nav` 子进程会继承总入口的 affinity，
但还没有 per-process/per-thread 配置。建议先在目标板上用 `ps -L`、`pidstat` 或本文
的采样方法确认实际线程名、峰值和调度抖动，再固定 affinity。

## 6. 结论与待确认

1. 当前主机上 5 张 2025–2027 RMUL/RMUC 地图的短距离闭环均 3/3 到达；2024 两张场
   地因所有地面为 `kPassage`、被 `TerrainGuard` 拒绝而无法导航。
2. 仿真主循环是单线程真值定位，导航算法阶段在按生产频率折算后约为 0.14–0.19 单核
   （本机；不含 SLAM/真实地形/autoaim）。占用大头依次是仿真调试快照、Gazebo 物理
   和 ROG-Map 占据；这些仿真项不能直接带到实机预算。
3. 真实部署的显式风险是线程膨胀而非平均 CPU：导航 8+调试，autoaim 4 个每帧
   `std::async` + ONNX/OpenCV 线程池，驱动 SDK 线程，UI 3 线程。关闭 UI/debug、
   限制 OpenCV/ONNX/OpenMP 线程、裁掉不需要的 autoaim 目标，是最先应做的。
4. 要做到 8–12 线程的硬约束，需要实现导航 reduced/compact 拓扑和 autoaim 持久
   线程池/顺序模式，并给控制线程设置优先级/亲和性；当前代码尚未提供这些配置。
5. 目标板的具体型号、逻辑线程数、GPU/NPU、是否必须大小符和前哨、是否保留 UI，
   会决定最终数值。确认这些条件后，应优先在目标板上用本轮的 `--profile` 和真实
   backend/模型复测，不应把当前 i7-12700H 的数字直接外推。

## 7. 复现

本轮仿真的 profile 选项在 `feat/thread-budget` 分支的
[`sim_navigation.cpp`](../../../src/app/sim_navigation.cpp) 中；没有修改生产线程配置。
单次示例（先按本页表格选地图和目标）：

```bash
python3 scripts/simulation/prepareGuganavSimulation.py --world rmul_2026 \
  --robot simulation_robot --team red \
  --output run/thread_bench/configs/rmul_2026.yaml
bin/pure_nav_sim_navigation \
  --config run/thread_bench/configs/rmul_2026.yaml \
  --goal -3.5 1.7 --duration 15 --fast --profile --require-arrival \
  --snapshot run/thread_bench/out/example.json
```

场景配置由 `scripts/simulation/prepareGuganavSimulation.py` 为每个世界生成；目标选择、线程和
矩阵采样数据保存在本页链接的 `thread_budget` 数据目录中。正式部署前还应在目标板
上重复：进程线程数、`/proc` 级 CPU、`--profile`、真实 SLAM/autoaim 模型和实车
控制抖动测试。

本轮只增加了仿真入口的 `--profile` 诊断，没有修改生产线程拓扑；加入该选项后
Release 完整构建通过，全量 CTest **81/81 通过**。
