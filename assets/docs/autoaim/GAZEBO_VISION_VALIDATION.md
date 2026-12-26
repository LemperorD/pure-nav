# 赛场级视觉仿真闭环架构与端到端测评（E3）

## 1. 问题定义与升级目标

早期视觉仿真仅通过单色悬浮校准板（`autoaim_calibration_armor`）配合阈值检测器 `color_detector` 跑通数据通路，存在四类严重失真：装甲板灯条偏白而非高饱和红/蓝自发光、缺乏真实物理关节驱动的旋转前哨站与能量机关、全仓 13 张地图未统一光照与加载入口（部分场景首帧黑屏）、未在 Gazebo 渲染相机上闭环运行真实神经网络模型 `armor_v8` 与 `rune_v8`。

实验组 **E3** 构建了端到端赛场级视觉仿真与独立真值投影评估体系，确保所有检测与跟踪输入严格来自 Gazebo Ogre2/EGL 真实渲染相机与同步观察者状态，**严禁在真实视觉模式下生成合成目标图像或泄露世界真值**。

## 2. 渲染模型、光照与物理旋转机构

### 2.1 高饱和自发光装甲板与官方数字贴纸（`armor_materials.py`）

**[源码事实]** `scripts/simulation/armor_materials.py` 以幂等实例级变换统一处理 `rm21_armor_module` / `rm22_armor_module` 与 5 款机器人模型（`simulation_robot`、`pb2025_infantry_robot`、`pb2025_sentry_robot`、`buaa2026_sentry_robot`、`mujoco_sentry_robot`）：

- **自发光灯条材质**：红方 `emissive = (1.0, 0.035, 0.025)`，蓝方 `emissive = (0.025, 0.18, 1.0)`（并对蓝方 Ogre2/sRGB `ambient/diffuse` 进行色域校正，使 14 mm 真实宽度灯条在 1.5–5.0 m 下保持稳定蓝通道响应）；
- **官方贴纸纹理校验**：自动解析并验证 `small_num1..5`、`large_num{1,3,4,5}`、`large_sentry`、`small_outpost`、`small_base`/`large_base`，避免引用仓库中不存在的 `large_num2.png`；
- **默认移除假蓝块**：真实视觉模式自动删除 `autoaim_calibration_armor`，仅在显式 `--calibration-plate` 时保留以兼容历史契约测试。

### 2.2 全 13 地图统一注册与黑屏检测（`world_catalog.py`）

`scripts/simulation/world_catalog.py` 统一发现并规范化仓库全部 13 个 `<world>` 文件（`empty`、`room_207`、`rmul_2024..2027`、`rmuc_2024..2026`、`rmuc2027_official`、`rmul_2026_embedded`、`default`、`ignition`）：

- 递归展开嵌套 `<include>` 并检测循环与重名；
- 统一补齐 `<scene><ambient>` 与前向补光 `arena_fill`，消除无环境光导致的黑屏；
- 在 `rmuc2027_official` 中自动将红蓝共 6 块静态前哨站装甲板替换为物理旋转模型 `pn_outpost`，保留基地装甲板；
- `AutoAimSimulation` 持续统计帧亮度 `brightness_p99` 与 `brightness_std`，当连续 30 帧有效图像 `brightness_p99 < 8` 或首帧超时时自动发出明确诊断告警。

### 2.3 物理关节旋转目标与解析积分驱动（`RotorControl`）

**[数学推导]** `pn_outpost`（3 装甲板 120° 均布，支持 `equal` 等高与 `tiered` 三层阶梯高度）与 `pn_rune`（固定中心自发光 R 标 + 5 片含同心靶环与 LED 辐条的符叶）均通过真实 Gazebo `revolute` 关节 `spin_joint` 旋转。

`src/simulation/backends/gazebo_sim/rotor_control.{hpp,cpp}` 采用速度前馈加有界相位比例闭环驱动关节，其中：

- **前哨站**：匀速 \(\omega_o(t) = s\cdot 0.8\pi\,\text{rad/s}\)（\(0.4\,\text{r/s}\)，\(s\in\{-1,+1\}\)）；
- **小能量机关**：匀速 \(\omega_s(t) = s\cdot\frac{\pi}{3}\,\text{rad/s}\)；
- **大能量机关**：瞬时角速度 \(\omega_l(t) = s\bigl(a\sin(kt+\phi)+b\bigr)\)（\(b = 2.090 - a\)），理论角度严格使用**解析积分**而非错误乘积 \(\omega_l(t)\cdot t\)：

$$
\theta_l(t) = \theta_0 + s\left[bt + \frac{a}{k}\bigl(\cos\phi - \cos(kt+\phi)\bigr)\right].
$$

## 3. 真实视觉管线与独立真值评分

`src/simulation/bridge/vision_pipeline.{hpp,cpp}` 接入仓库既有真实推理模型与四路并行预测器：

| `AutoAimMode` | 检测后端 | 跟踪/预测后端 |
|---|---|---|
| `vehicle` | `armor_v8`（`onnxruntime`） | `vehicle_ekf`（11 维整车刚体） |
| `outpost` | `armor_v8`（`onnxruntime`） | `outpost_ekf`（7 维旋转前哨） |
| `rune_small` | `rune_v8`（`rune_onnxruntime` 5 关键点） | `rune_small`（圆平面 + 匀速相位） |
| `rune_large` | `rune_v8`（`rune_onnxruntime` 5 关键点） | `rune_large`（频率搜索 + 积分相位） |

所有评估脚本（`scripts/simulation/score_vision.py`）均由 Gazebo 独立输出的世界真值（`actorTruth` 与 `RotorFeedback::links` 各子连杆世界位姿）经相机外参与内参投影生成真值标注，**严禁以检测框自身中心反向自评**。

## 4. E3 全量仿真实测结果

**[仿真实测]** 产物：`run/experiments/vision_sim_20261226/`（含 `worlds/`、`camera_overlay/`、`report.md`、`metrics.json`）。

### 4.1 E3-Map：全 13 地图 × 红蓝出生方（26 组）

- **生成与启动覆盖率**：26/26（\(100\%\)）；
- **持续黑屏次数**：**0 次**（全部 26 组 `brightness_p99` 介于 \(168.86\)–\(255.00\)，像素标准差 \(19.71\)–\(96.98\)）。

### 4.2 E3-Vehicle：红蓝步兵真实相机 + `armor_v8` + `vehicle_ekf`

| 用例 | 距离 (m) | 可见帧 | 检出召回率 | 颜色准确率 | 类别/数字准确率 | 跟踪覆盖率 | PnP 距离误差均值 (m) | 视轴误差 P95 (°) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `vehicle_blue_1.5m` | 1.5 | 60 | \(0.817\) | \(1.000\) | \(1.000\) | \(0.967\) | \(0.0216\) | \(3.94\) |
| `vehicle_blue_3.0m` | 3.0 | 60 | \(1.000\) | \(1.000\) | \(1.000\) | \(0.967\) | \(0.0853\) | \(2.61\) |
| `vehicle_blue_5.0m` | 5.0 | 60 | \(1.000\) | \(1.000\) | \(1.000\) | \(0.967\) | \(0.2604\) | \(1.73\) |
| `vehicle_red_1.5m` | 1.5 | 59 | \(1.000\) | \(1.000\) | \(1.000\) | \(0.966\) | \(0.0322\) | \(3.94\) |
| `vehicle_red_3.0m` | 3.0 | 60 | \(1.000\) | \(1.000\) | \(1.000\) | \(0.967\) | \(0.0603\) | \(3.19\) |
| `vehicle_red_5.0m` | 5.0 | 59 | \(1.000\) | \(1.000\) | \(1.000\) | \(0.966\) | \(0.2355\) | \(1.73\) |

### 4.3 E3-Outpost：物理旋转前哨站 + `armor_v8` + `outpost_ekf`

| 用例 | 高度模式 | 方向 | 角速度 RMSE (rad/s) | 相位 P95 (rad) | 观测面数 | 高度 RMSE (m) | 跟踪覆盖率 |
|---|---|---:|---:|---:|---:|---:|---:|
| `outpost_equal_fwd` | `equal` | \(+1\) | \(2\times 10^{-6}\) | \(0.0025\) | 3 | \(0.0065\) | \(0.6555\) |
| `outpost_equal_rev` | `equal` | \(-1\) | \(2\times 10^{-6}\) | \(0.0025\) | 3 | \(0.0055\) | \(0.7815\) |
| `outpost_tiered_fwd` | `tiered` | \(+1\) | \(2\times 10^{-6}\) | \(0.0025\) | 2 | \(0.0929\) | \(0.5210\) |
| `outpost_tiered_rev` | `tiered` | \(-1\) | \(2\times 10^{-6}\) | \(0.0025\) | 3 | \(0.0608\) | \(0.8000\) |

### 4.4 E3-Rune：物理旋转能量机关 + `rune_v8` + `rune_small`/`rune_large`

| 用例 | 模式 | 方向 | 角速度 RMSE (rad/s) | 相位 P95 (rad) | 5 点检出率 | `motion_ready` 帧 | 预测角误差 P95 (°) |
|---|---|---:|---:|---:|---:|---:|---:|
| `rune_small_fwd` | `rune_small` | \(+1\) | \(2\times 10^{-6}\) | \(0.0010\) | \(0.6866\) | 24 | \(18.41\) |
| `rune_small_rev` | `rune_small` | \(-1\) | \(2\times 10^{-6}\) | \(0.0010\) | \(0.8806\) | 29 | \(34.56\) |
| `rune_large_min` | `rune_large` | \(+1\) | \(5.42\times 10^{-4}\) | \(0.0021\) | \(0.7985\) | 70 | \(18.48\) |
| `rune_large_mid` | `rune_large` | \(+1\) | \(6.48\times 10^{-4}\) | \(0.0021\) | \(0.5926\) | 12 | \(2.52\) |
| `rune_large_max` | `rune_large` | \(+1\) | \(7.54\times 10^{-4}\) | \(0.0021\) | \(0.7537\) | 8 | \(26.73\) |
| `rune_small_bright_baseline` | `rune_small`（亮空场对照） | \(+1\) | \(2\times 10^{-6}\) | \(0.0010\) | \(0.0000\) | 0 | — |

## 5. 域差分析与工程边界

1. **亮背景与暗背景能量机关域差**：`rune_v8` 训练分布为暗场高对比真实能量机关，因此在亮白色空场基线中检出率为 \(0.0000\)，切换至暗场赛场夹具后 5 点检出率提升至 \(59.3\%\)–\(88.1\%\)；该对比已在报告中如实保留。
2. **大符高调频收敛窗口**：`rune_large_mid/max` 在短仿真窗口内 `motion_ready` 帧数偏少（8–12 帧），导致相位预测尾部角误差较高，提示大符拟合对连续无遮挡观测窗与关键点抖动敏感，后续需在更长观测序列与真实海康工业相机视频上验证（**[尚待确认]**）。
3. **Web 诊断工作台**：`ui_autoaim_web` 与 `gazebosim_web_navigation_autoaim` 验证了无检测时持续发布真实相机原图、有检测时叠加检测框/关键点与诊断元数据，不存在黑屏或静默合成回退。
