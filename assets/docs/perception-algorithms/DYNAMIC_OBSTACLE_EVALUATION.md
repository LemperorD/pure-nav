# 动态障碍物检测：滑窗运动学模型、M-Detector 融合与消融评估

## 先读来源：论文与实现关系

- [R. E. Kalman, A New Approach to Linear Filtering and Prediction Problems (1960)](https://doi.org/10.1115/1.3662552)：常速度卡尔曼状态估计理论背景。
- [H. Wu et al., Moving Event Detection from LiDAR Point Streams (2024)](https://www.nature.com/articles/s41467-023-44554-8)：前端 M-Detector 遮挡动态点分割论文，详见 [M-detector 专题](M_DETECTOR.md)。

> **实现状态：已原生接入 `DynamicPipeline` + `DynamicTracker`，支持 `hybrid`（默认，M-Detector 前景 + 聚类融合）、`cluster_tracker` 与 `m_detector` 三种模式。**

## 参数概要

配置文件位于 [dynamic_tracker.yaml](../../../config/perception/dynamic_tracker.yaml) 与 [m_detector.yaml](../../../config/perception/m_detector.yaml)。

| 原样参数名 / 符号 | 默认或示例 | 具体意义与作用 |
|---|---|---|
| `confirmation` | `window` | 候选航迹确认模式：`legacy` / `current` / `window` |
| `cluster_resolution_m` | `0.25` | 欧式体素连通聚类栅格步长（m） |
| `min_cluster_points` | `6` | 候选簇最小点数门限，滤除墙边离散微簇 |
| `min_speed_mps` / `max_speed_mps` | `0.15 / 5.0` | 有效运动目标水平速度区间（m/s） |
| `confirmation_min_hits` / `confirmation_min_span_s` | `3 / 0.18` | 滑窗确认最小帧数与时间跨度（s）；`hybrid` 命中 M-Detector 前景时可加速确认 |
| `confirmation_min_displacement_m` / `direction_consistency_min` | `0.09 / 0.75` | 滑窗净位移（m）与方向一致性下限 |
| `regression_rms_max_m` | `0.06` | 线性轨迹回归残差 RMS 上限（m） |
| `max_static_frames` / `max_lost_frames` | `3 / 12` | 连续静止撤销帧数与丢失删除帧数 |

### 概括性的调参顺序

先在静止场地验证静态误检为 0（调整 `min_cluster_points` 与 `regression_rms_max_m`），再在真实移动步兵场景调节 `confirmation_min_span_s`、`confirmation_min_displacement_m` 与 `m_detector.yaml` 遮挡门限以压缩首次检测延迟。

## 输入输出的数学合同

| 边界 | 数据与语义 |
|---|---|
| 输入 | `core::TerrainInput`（地图/里程计系配准扫描 \(\mathcal P_k^W\)、本车位姿 `state`、同帧雷达原点 `sensor_pose`）。 |
| 输出 | 已确认的 `std::vector<core::DynamicObstacle>`（含公开 `track_id`、位置、速度、包围半径、有效截止时间）及 `DynamicPipeline::lastMovingPoints()` 运动前景点云。 |

### 参数怎样进入计算

`cluster_resolution_m` 与 `min_cluster_points` 控制体素连通聚类输入；`confirmation_*`、`direction_consistency_min` 与 `regression_rms_max_m` 进入滑窗最小二乘确认门控；`measurement_noise_m` 与 `process_noise_mps2` 进入二维常速度卡尔曼增益与外推协方差。

## 1. 问题定义

自主导航需从配准三维激光点云中检出真实移动障碍物（如敌方步兵/哨兵机器人）并预测其未来短时轨迹，同时将静态场景结构（墙面、斜坡、立柱及静止机器人）的误检帧率控制在近零水平。历史两帧差分确认机制易受视点变化引起的静态聚类质心漂移影响，而引入过强滤波器或盲目抬高速度门限又会导致慢速目标漏检与检测延迟上升。

本文记录 `pure-nav` 动态障碍检测管线（`DynamicPipeline` + `DynamicTracker`）的数学模型，以及基于真实 RoboMaster 实体模型（`pb2025_infantry_robot.sdf`）与 GPU 渲染 MID360 雷达的 6 算法 × 6 场景配对消融实验（**E2**，`run/experiments/e2_dynamic_obstacle_20261226/`）。

## 2. 数学模型与确认判据

### 2.1 点云聚类与质量门限

输入为地图参考系下的当前配准扫描 \(\mathcal P_k^W\) 与雷达原点 \(\mathbf o_k^W\)。经高度裁剪与欧式连通聚类后，仅保留点数满足 \(N_c \ge N_{\min}\)（默认 `min_cluster_points = 6`）的候选簇，记其水平质心与三维包围盒为 \(\mathbf c_j \in \mathbb R^3\)。

**[仿真实测依据]** 在 `rmul_2026` 静态扫描回归中，墙面边缘的 3–4 点离散小簇会随视点变化出现水平质心漂移；而在 E2 全部真实步兵动态场景中，步兵聚类最少点数为 10 点（B1 \(\ge 17\)、B2 \(\ge 10\)、B3 \(\ge 18\)，中位数 22–27）。引入 \(N_{\min}=6\) 既不抬高速度门限（保持 `min_speed_mps = 0.15`），又彻底滤除了墙边离散微簇。

### 2.2 水平速度门控与滑窗最小二乘回归（`ConfirmationMode::kWindow`）

对关联到同一候选航迹的滑动时间窗观测序列 \(\{(t_i, \mathbf p_i)\}_{i=1}^{n}\)（其中 \(\mathbf p_i \in \mathbb R^2\) 为水平质心投影，屏蔽静态坡面/遮挡引发的竖直质心漂移），记时间跨度 \(\Delta T = t_n - t_1\)、相对时间 \(\tau_i = t_i - \bar t\) 与均值 \(\bar{\mathbf p} = \frac{1}{n}\sum_{i=1}^n \mathbf p_i\)，线性最小二乘水平速度估计为：

$$
\hat{\mathbf v}_{xy} = \frac{\sum_{i=1}^{n}\tau_i(\mathbf p_i - \bar{\mathbf p})}{\sum_{i=1}^{n}\tau_i^2}.
$$

定义滑窗净位移 \(D\)、折线路径长度 \(L\)、方向一致性 \(C\) 与线性拟合残差 RMS \(e_{\mathrm{rms}}\)：

$$
D = \|\mathbf p_n - \mathbf p_1\|_2, \qquad L = \sum_{i=2}^{n}\|\mathbf p_i - \mathbf p_{i-1}\|_2, \qquad C = \frac{D}{\max(L, \epsilon)},
$$

$$
e_{\mathrm{rms}} = \sqrt{\frac{1}{n}\sum_{i=1}^{n}\bigl\|\mathbf p_i - (\bar{\mathbf p} + \hat{\mathbf v}_{xy}\tau_i)\bigr\|_2^2}.
$$

候选航迹仅在同时满足以下六项条件时晋升为公开动态障碍物（晋升前不输出，且不占用公开 `track_id`）：

1. 样本数 \(n \ge n_{\min}\)（默认 3）且时间跨度 \(\Delta T \ge \Delta T_{\min}\)（默认 0.18 s）；
2. 水平速度处于有效区间 \(v_{\min} \le \|\hat{\mathbf v}_{xy}\|_2 \le v_{\max}\)（默认 \(0.15\)–\(4.0\,\text{m/s}\)）；
3. 净位移 \(D \ge D_{\min}\)（默认 0.09 m）；
4. 方向一致性 \(C \ge C_{\min}\)（默认 0.75，抑制往复抖动伪轨迹）；
5. 拟合残差 \(e_{\mathrm{rms}} \le e_{\max}\)（默认 0.06 m）；
6. （可选消融 `R2`）先验/局部稳定静态体素支持率低于阈值。

当已确认目标连续 `max_static_frames`（默认 3 帧）低于运动门限时自动撤销动态输出，保证启停目标停车后约 0.4 s 内恢复静态语义。

## 3. 仓库源码与配置对应关系

| 组件 | 源码 / 配置路径 | 关键接口 |
|---|---|---|
| 动态管线封装 | `src/navigation/perception/terrain/dynamic_pipeline.{hpp,cpp}` | `DynamicPipeline`（支持 `kNone` 与 `kMDetector` 运动分割前置） |
| 跟踪器内核 | `src/navigation/perception/terrain/dynamic_tracker.{hpp,cpp}` | `DynamicTracker`（`kLegacy` / `kCurrent` / `kWindow` 三确认模式 + 水平速度门控 + 6 点门限） |
| 默认配置 | `config/perception/dynamic_tracker.yaml`、`config/navigation.yaml` | `confirmation: window`，`min_cluster_points: 6`，`static_support.enabled: false` |
| 物理场景驱动 | `src/simulation/backends/gazebo_sim/scenario_control.{hpp,cpp}` | Gazebo 物理速度闭环驱动 `pb2025_infantry_robot.sdf`（禁止 teleport） |
| 同源离线重放 | `src/app/dynamic_replay.cpp`、`scripts/simulation/run_e2.py` | 同一原始 GPU 扫描流上公平重放 6 组算法 |

## 4. E2 配对 GPU 雷达消融实验结果

**[仿真实测]** 实验条件：Gazebo Sim 8 + GPU MID360（`render_sensors=true`，`lidar_link=front_mid360`），自车 `mujoco_sentry_robot.sdf`，动态/静止目标均为真实 `pb2025_infantry_robot.sdf`。每场景仅采集一次原始 GPU 雷达扫描，按 `source_sequence` 去重后，6 组算法（`L0` 旧两帧、`C0` 原三帧、`C1` 原三帧+MDetector、`R0` 滑窗回归、`R1` 滑窗+MDetector、`R2` 滑窗+静态体素支持）在**完全相同的点云流**上离线配对重放。

### 4.1 传感器有效命中核查

- **静态对照**：`E2-A2`（直线纯静态，100 帧）、`E2-A3`（小陀螺纯静态，100 帧）、`E2-A4`（自车运动 + 静止步兵车，GPU 命中步兵 **100/100 帧**）。
- **动态目标**：`E2-B1`（\(1.2\,\text{m/s}\) 往返横穿，GPU 命中 **125/125 帧**）、`E2-B2`（\(1.5\,\text{m/s}\) 正弦横穿 + 自车小陀螺，GPU 命中 **125/125 帧**）、`E2-B3`（\(0.2\,\text{m/s}\) 慢速启停含 3 s 停车，GPU 命中 **150/150 帧**）。

### 4.2 6 组算法汇总配对表

| 算法 | 说明 | 静态 FPR | 静态 FP ID | 移动 Recall | 位置 RMSE (m) | 速度 RMSE (m/s) | 首次延迟 P95 (s) | 耗时 P50 / P95 (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| `L0` | 旧版两帧差分 | \(0.0000\) | 0 | \(0.979\) | \(0.188\) | \(0.460\) | \(0.200\) | \(0.062 / 0.088\) |
| `C0` | 原 `main` 三帧 | \(0.0000\) | 0 | \(0.973\) | \(0.188\) | \(0.461\) | \(0.600\) | \(0.062 / 0.084\) |
| `C1` | `C0` + `MDetector` | \(0.0000\) | 0 | \(0.378\) | \(0.203\) | \(0.578\) | \(5.400\) | \(6.872 / 11.685\) |
| **`R0`（默认）** | **滑窗回归 + 6 点门限** | **\(0.0000\)** | **0** | **\(0.973\)** | **\(0.188\)** | **\(0.461\)** | **\(0.600\)（B1/B2 \(0.400\)）** | **\(0.061 / 0.075\)** |
| `R1` | `R0` + `MDetector` | \(0.0000\) | 0 | \(0.404\) | \(0.205\) | \(0.573\) | \(5.200\) | \(5.058 / 9.115\) |
| `R2` | `R0` + 静态体素支持 | \(0.0000\) | 0 | \(0.973\) | \(0.188\) | \(0.461\) | \(0.600\) | \(0.219 / 0.257\) |

**关键结论**：

1. **`R0` 选为默认**：在保持 \(0.0000\) 静态 FPR（包括 100/100 帧直接命中的静止步兵 `E2-A4`）与 \(97.3\%\) 动态 Recall（`E2-B1` 0.931、`E2-B2` 1.000、`E2-B3` 0.985）的前提下，相比 `C0` 将正常速度首次延迟由 \(0.6\,\text{s}\) 缩短至 \(0.4\,\text{s}\)，P50/P95 计算耗时仅 \(0.061 / 0.075\,\text{ms}\)。
2. **`R2` 默认关闭**：本实验中静态支持率过滤未产生额外抑噪收益（`candidates_suppressed = 0`），却使单帧耗时增加约 \(3.6\times\)，故保留开关但默认关闭。
3. **`MDetector`（`C1`/`R1`）未选为默认**：在稀疏装甲机器人点云下 Recall 仅 \(0.378\)–\(0.404\)（慢速 `E2-B3` 为 \(0.000\)）且耗时高达 \(5\)–\(12\,\text{ms}\)，若未来启用需针对近场稀疏点云单独标定深度图分辨率与遮挡门限。

## 5. `E2-C` 近距回波定位结论（`C_ego_c` 65 帧 vs `C_ego_g` 0 帧）

**[仿真实测]** 针对此前 RMUC 2027 仿真中 `C_ego_c` 出现 65 帧 \(0.1\)–\(1.0\,\text{m}\) 近距回波而 `C_ego_g` 为 0 帧的现象，`scripts/simulation/diagnose_e2c.py` 给出了决定性排查证据：

1. **排除自车掩码错误**：两份 SDF 中 `front_mid360_lidar` 的 `visibility_mask` 均为 `0xfffffffd`，自车 22 个 visual 均为 `visibility_flags = 2`，按位与恒为 0，自车几何已正确对 GPU 雷达隐藏；
2. **排除挂载高度差异**：折算 `gimbal_yaw` 相对 `chassis` 的 \(0.055\,\text{m}\) 高度偏置后，两种安装的雷达高度完全相同（均为 \(0.17505\,\text{m}\)）；
3. **根因确认**：雷达相对底盘中心存在 \(0.202\,\text{m}\) 水平杆臂偏置。在横穿蓝车最接近时段（\(9.8\)–\(14.0\,\text{s}\)），`C_ego_g` 云台稳向保持世界航向 \(\approx 0.101\,\text{rad}\)，而 `C_ego_c` 随底盘转至 \(\approx 1.616\,\text{rad}\)，导致雷达世界位置相差 \(0.277\,\text{m}\)，使雷达到蓝车包围盒表面的最近距离从 \(1.105\,\text{m}\)（\(>1\,\text{m}\)）跨越到 \(0.838\,\text{m}\)（\(<1\,\text{m}\)）。近距回波全部落在蓝车朝向自车一侧表面（距自车底盘中心最小水平距离 \(0.956\,\text{m}\)），属于真实外部目标回波，**无需修改掩码配置**。

## 6. 局限性与后续工作

- 受控仿真夹具中静态背景噪声极低，因此基线 `L0` 在 `E2-A2/A3/A4` 上亦未触发误报；`R0` 对往复抖动与竖直漂移的抑制优势由 `test_dynamic_tracker` 单元测试和 `rmul_2026` 静态回归共同保证。
- 真实赛场下由于点云运动畸变、地面反光与多车贴身对抗，仍需在实车录包（`run/recordings/`）上使用 `dynamic_replay` 做离线回放复核（**[尚待确认]**）。

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 栅格连通聚类与自车包络过滤：\(0.12 \le z - z_{\mathrm{ego}} \le 2.0\,\text{m}\)，\(N_c \ge N_{\min}\)，\(R_c \le R_{\max}\)，水平距自车 \(\ge \frac{1}{2}\sqrt{L^2+W^2} + m_{\mathrm{safe}}\) | \(N_{\min}\) 为 `min_cluster_points`（默认 `6`），\(R_{\max}\) 为 `max_object_radius_m`（`0.6` m），\(L, W, m_{\mathrm{safe}}\) 取自 `input.robot` | [dynamic_tracker.cpp](../../../src/navigation/perception/terrain/dynamic_tracker.cpp) / [dynamic_tracker.hpp](../../../src/navigation/perception/terrain/dynamic_tracker.hpp) | `DynamicTracker::cluster`、`DynamicTrackerOptions`、`Detection` | 按 `cluster_resolution_m`（`0.25` m）分桶后做 8-邻域 BFS 聚类；先聚类再滤除自车包络，防止墙边按距截断造成质心漂移；输出半径追加 `0.25` m。 |
| 可选前景分割与 `kHybrid` 匹配：精确匹配 XYZ 且 \(m \ge 3\)、\(5m \ge N_c\) 置 `moving_support = true` | \(m\) 为簇内命中 M-detector 前景的点数，\(N_c\) 为簇总点数 | [dynamic_pipeline.cpp](../../../src/navigation/perception/terrain/dynamic_pipeline.cpp) / [dynamic_tracker.cpp](../../../src/navigation/perception/terrain/dynamic_tracker.cpp) | `DynamicPipeline::update`、`MotionSegmentationMode`、`DynamicTracker::matchForeground` | `kMDetector` 仅跟踪前景点云；`kHybrid` 跟踪全扫描，匹配到前景证据时仅将确认门槛放宽至 `min_hits <= 2`、`min_span_s <= 0.05`、`min_displacement_m <= 0.06`。 |
| 滑窗最小二乘与六项确认判据：\(\hat{\mathbf v}_{xy} = \frac{\sum \tau_i(\mathbf p_i - \bar{\mathbf p})}{\sum \tau_i^2}\)，\(C = \frac{D}{\max(L,\epsilon)}\)，\(e_{\mathrm{rms}} = \sqrt{\frac{1}{n}\sum\lVert\mathbf p_i-(\bar{\mathbf p}+\hat{\mathbf v}_{xy}\tau_i)\rVert_2^2}\) | \(\tau_i = t_i - \bar t\)，\(D = \lVert\mathbf p_n-\mathbf p_1\rVert_2\)，\(L = \sum\lVert\mathbf p_i-\mathbf p_{i-1}\rVert_2\) | [dynamic_tracker.cpp](../../../src/navigation/perception/terrain/dynamic_tracker.cpp) / [dynamic_tracker.hpp](../../../src/navigation/perception/terrain/dynamic_tracker.hpp) / [dynamic_tracker.yaml](../../../config/perception/dynamic_tracker.yaml) | `evaluateMotionEvidence`、`DynamicTracker::updateWindow`、`TrackCandidate`、`MotionEvidence` | 当时间不严格递增、\(\Delta T \le 0\) 或观测少于 2 帧时直接返回未确认；分母 \(\sum\tau_i^2 \le 10^{-9}\) 时速度置零；晋升前不分配 `track_id` 也不输出。 |
| 静态体素支持率消融（`R2`）：\(R_{\mathrm{static}} = \frac{N_{\mathrm{stable}}}{N_c} > \tau_{\mathrm{support}}\) 时抑制新航迹晋升 | 稳定体素需观测帧数 \(\ge\) `min_observation_frames` 且跨时 \(\ge\) `min_duration_s` | [dynamic_tracker.cpp](../../../src/navigation/perception/terrain/dynamic_tracker.cpp) / [dynamic_tracker.hpp](../../../src/navigation/perception/terrain/dynamic_tracker.hpp) | `DynamicTracker::voxelKey`、`isStableVoxel`、`computeStaticSupport`、`updateStaticVoxels`、`StaticSupportOptions` | 先查历史、后更新本帧，并对已确认/高速候选周边 `radius_m + 0.25` m 内的未建体素作排除防拖尾；YAML 默认 `static_support.enabled: false`。 |
| 匈牙利匹配与常速度卡尔曼跟踪：\(\mathbf x_{k\mid k-1} = \mathbf F\mathbf x_{k-1}\)，\(\mathbf P \leftarrow (\mathbf I-\mathbf K\mathbf H)\mathbf P(\mathbf I-\mathbf K\mathbf H)^\top + \mathbf K\mathbf R\mathbf K^\top\) | \(\mathbf x = [\mathbf p^\top, \mathbf v^\top]^\top \in \mathbb R^6\)，过程噪声 \(\mathbf Q\) 由 `process_noise_mps2` 离散化生成 | [dynamic_tracker.cpp](../../../src/navigation/perception/terrain/dynamic_tracker.cpp) / [dynamic_tracker.hpp](../../../src/navigation/perception/terrain/dynamic_tracker.hpp) | `assignTracks`、`DynamicTracker::predict`、`updateWithMeasurement`、`consistentVelocity`、`output` | `assignTracks` 过滤门限外检测后求最小权匹配；`output` 仅用水平速度 \(\lVert\mathbf v_{xy}\rVert_2 \ge v_{\min}\) 判定静止，一旦 `still_frames > 0` 立即停止输出，超过 `max_static_frames` / `max_lost_frames` / `max_coast_s` 删除。 |
