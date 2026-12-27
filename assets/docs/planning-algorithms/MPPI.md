# 全向 MPPI 局部规划

> **一句话看懂：** MPPI 不求解析梯度，而是每帧在当前参考速度附近**随机撒出几十条带噪速度序列向前推演**，给每条候选轨迹按贴线、避障和平滑度打分，分数越高的权重越大，最后加权平均出一条既绕障又柔顺的速度指令。

## 先读来源：论文与实现关系

采样式模型预测路径积分控制（MPPI）的常见来源包括
[G. Williams 等，Information-Theoretic Model Predictive Control: Theory and Applications to Autonomous Driving (2018)](https://arxiv.org/abs/1707.02342)
和
[Model Predictive Path Integral Control: From Theory to Parallel Computation (2017)](https://arc.aiaa.org/doi/10.2514/1.G001921)。
本仓库实现的是面向全向底盘的简化采样版本，不包含论文中的车辆模型、完整代价设计或参数复现；
它与上述论文共享按采样轨迹代价加权更新参考的基本思想，约束和安全性由本项目的局部地图、
速度上限和发布前复核另行负责。

## 参数概要

在 `config/navigation.yaml` 将 `algorithms.planner` 设为 `grid_esdf_mppi`，或在仿真时使用
`--planner grid_esdf_mppi`。该实验后端随默认 C++ 构建提供，无额外模型或推理依赖。
默认规划器仍为 `grid_esdf_ego`。PID 和 MPC 都能执行
[分段平移速度](../navigation/MOTION_CONTROL.md)。

[后端配置](../../../src/navigation/nav_common/planner/backends/grid_esdf_mppi/config.yaml)
可通过 Web 参数页修改。

| 参数 | 默认值 | 作用 |
| --- | ---: | --- |
| `mppi_samples` | 257 | 每轮 2 至 4096 条，奇数可配成完整镜像对 |
| `mppi_iterations` | 2 | 每帧优化 1 至 10 轮 |
| `mppi_temperature` | 0.25 | 正数，越小越偏向低代价样本 |
| `mppi_noise_std_mps` | 0.12 | 两轴高斯速度噪声的标准差，单位 m/s，须为正 |

### 概括性的调参顺序

先确认局部地形、车体包络和动态障碍预测时效满足要求，再按计算预算调整
`mppi_samples` 与 `mppi_iterations`，最后调整 `mppi_temperature` 和
`mppi_noise_std_mps`。每次只改变一个量，并保留固定随机种子与相同路线。
温度越低越偏向低代价样本，噪声影响采样覆盖；两者都不能替代局部地图和最终碰撞复核。

## 输入输出的数学合同

| 项目 | 内容 |
| --- | --- |
| 输入 | 局部引导折线、当前实测平面速度、局部通行掩码与 ESDF、巡航速度、MPPI 参数和动态障碍预测。 |
| 输出 | 参考系下 20 段各 0.1 s 的平移速度和由当前位置积分得到的 21 个位置；无可行解或复核失败时返回 `kUnsafe` 和空轨迹。 |

### 参数怎样进入计算

- `mppi_samples` 决定每轮生成的速度扰动轨迹数，`mppi_iterations` 决定同一帧内重复优化的轮数。
- `mppi_noise_std_mps` 是每个平移速度轴的高斯扰动尺度；`mppi_temperature` 进入 softmax
  权重，改变相邻代价差异对加权平均的影响。
- 每段平移速度还受巡航速度、车体速度上限和到引导终点距离的限制；每段时长固定为 0.1 s。
  速度变化只有软代价，没有硬加速度约束。

## 每帧如何求解

1. 全局规划沿用二维 JPS 与 ESDF 样条优化。[局部规划](../../../src/navigation/planner/grid_local/src/grid_local.cpp)
   用地表、车体包络、三维占据和按到达时刻预测的动态障碍构造局部通行栅格，搜索并复核 JPS 引导线。
2. [MPPI 求解器](../../../src/navigation/planner/mppi/src/mppi.cpp) 每帧按引导线弧长初始化 20 段参考系 XY 速度。
   每段恒速 0.1 s，速率上限取巡航速度、车体限速和距引导终点的平面距离除以 0.5 s 三者的最小值。
3. 每轮保留无扰动序列，其余样本沿参考方向成对镜像，固定随机种子。轨迹越界或进入禁行格即淘汰。
   代价包括参考位置误差、末点误差、从实测速度开始的速度变化量，以及贴障代价。
   在局部掩码上计算二维 ESDF，双线性插值的距离小于 1.5 个格宽时，按差值平方增加代价。
4. 以引导速度作为高斯先验，按采样中心相对先验的偏移修正代价。
   对每条可行轨迹按 `exp((最低代价 - 轨迹代价) / 温度)` 计算权重，
   逐段对限速后的速度加权平均，供下一轮采样。最后从实测位置积分得到 21 个位置。
5. 加权平均可能切过障碍，发布前复核整条预测和有效期内指令的扫掠。无可行解或复核失败返回
   `kUnsafe` 和空轨迹。移动轨迹有效期最多 0.2 s，控制器只执行当前时间段，航向由当前模式决定。

该运动模型只优化平面平移，对速度变化使用软代价。未建模轮胎打滑、执行延迟或硬加速度限制。
移动规划要求每个动态障碍的预测都覆盖两秒，预测不足会停车。到达后的原地复核也可能因预测过期被拒绝。

## 复现

在启用 Gazebo Sim 的构建中，从仓库根目录执行以下命令。

```bash
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
ctest --test-dir build -R 'grid_esdf_mppi|motion_factories|ui_parameters' --output-on-failure
source scripts/simulation/guganavResources.sh
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --planner grid_esdf_mppi --controller mpc --goal -3.8 3.5 \
  --duration 16 --fast --trace --require-arrival --snapshot /tmp/mppi.json
python3 scripts/experiments/neupan_replay/benchmark.py --planner grid_esdf_mppi
```

在仿真命令中加入 `--spin-rate 0.8` 切换到自转模式，控制器可换为 `omni_pid`。
对比脚本的直线和斜向任务各运行 10 秒，横向任务运行 18 秒。

## Gazebo Sim 实测

Release 构建，RMUL 2026 场景，起点 (−4.8, 3.5) m。直线终点 (−3.8, 3.5) m，
每组各跑一次 16 s。位置容差 0.12 m，普通模式还要求航向误差不超过 0.12 rad。
四组末帧都报告到达。下表的耗时只统计成功返回移动轨迹的局部规划调用。

| 控制器 | 模式 | 首次到达 (s) | 末帧平面误差 (cm) | 移动规划成功 / 调用 | P95 (ms) |
| --- | --- | ---: | ---: | ---: | ---: |
| MPC | 普通 | 8.6 | 11.94 | 35 / 101 | 1.32 |
| PID | 普通 | 8.9 | 11.98 | 43 / 89 | 0.61 |
| MPC | 自转 +0.8 rad/s | 7.0 | 11.40 | 24 / 70 | 1.66 |
| PID | 自转 +0.8 rad/s | 7.0 | 11.40 | 24 / 70 | 3.72 |

普通 MPC 的 66 次移动规划拒绝中，有 62 次记录到剩余动态预测不足两秒。
两组自转各有 26 次原地复核拒绝，期间停车。上述结果包含这些停顿。
仿真使用真值定位与地形，尚未进行实车验证。

同一起点下，用对比脚本单独运行 MPC 普通模式的另外两条路线，末帧均到达。

| 终点 (m) | 首次到达 (s) | 末帧平面误差 (cm) | 移动规划成功 / 调用 | 拒绝时预测不足两秒的次数 |
| --- | ---: | ---: | ---: | ---: |
| 斜向 (−3.8, 3.0) | 5.6 | 11.91 | 33 / 57 | 20 |
| 横向 (−4.8, 1.5) | 8.4 | 11.41 | 44 / 84 | 40 |

## 公式与代码逐项对应

| 原理阶段 / 数学公式 | 符号含义 | 源码文件 | 对应类 / 函数 / 变量 | 实现细节与边界 |
| --- | --- | --- | --- | --- |
| 参考速度序列与先验 \(\mathbf{v}_i^{\mathrm{prior}} = \frac{\mathbf{p}_i^{\mathrm{ref}} - \mathbf{p}_{i-1}^{\mathrm{ref}}}{\Delta t}\) | \(\Delta t = 0.1\,\text{s}\)，共 \(K=20\) 步（2.0 s 时域） | `src/navigation/planner/mppi/src/mppi.cpp` | `referencePath`、`speedLimit`、`sampleMppi` (`prior`, `nominal`) | 沿引导折线按 `speedLimit = min(speed, ||target - pos|| / 0.5)` 推进弧长；第 0 轮采样中心 `nominal` 初始化为 `prior`，`kSteps = 20`、`kDt = 0.1`、`kApproachTime = 0.5` |
| 镜像高斯采样与硬限速投影 \(\mathbf{v}_i = \Pi_{B(0, v_{\lim})}\bigl(\bar{\mathbf{v}}_i + \sigma_v \boldsymbol{\epsilon}_i\bigr)\) | \(\sigma_v\) 为速度噪声标准差，\(\boldsymbol{\epsilon}_i\) 在切向/法向局部基中采样 | `src/navigation/planner/mppi/src/mppi.cpp` | `sampleMppi`、`rollout`、`std::mt19937 rng(42)` | 第 0 条样本无扰动；其余样本沿 `axis`（起点到参考终点）与 `lateral` 成对构造正向 `noise` 与横向翻转 `mirror`；速度经 `speedLimit` 径向裁剪后按 `position += kDt * v` 前向积分 |
| 二维 ESDF 障碍惩罚 \(J_{\mathrm{obs}} = \sum_{i=0}^{K-1} c_{\mathrm{obs}}(\mathbf{p}_{i+1})\)，\(c_{\mathrm{obs}} = 4\max(0,\ 1.5\Delta_{\mathrm{grid}} - d)^2\) | \(d\) 为双线性插值有符号距离，\(\Delta_{\mathrm{grid}}\) 为栅格分辨率 | `src/navigation/planner/grid_local/src/grid_local.cpp`、`src/navigation/planner/mppi/src/mppi.cpp` | `localPlanImpl` (`obstacleCost` lambda)、`perception::signedDistance2D` | 采样点越界或所在格 `costs != 0` 时直接返回 `+\infty` 淘汰整条样本；否则用 `signedDistance2D` 双线性插值得到 `d`，当距离小于 `1.5 * res` 时按平方违约计罚 |
| 轨迹总代价 \(S = J_{\mathrm{obs}} + \sum \bigl(8\lVert\mathbf{p}_{i+1}-\mathbf{p}_i^{\mathrm{ref}}\rVert^2 + 0.15\lVert\mathbf{v}_i-\mathbf{v}_{i-1}\rVert^2 + \lambda(\bar{\mathbf{v}}_i-\mathbf{v}_i^{\mathrm{prior}})\cdot\boldsymbol{\epsilon}_i/\sigma_v\bigr) + 24\lVert\mathbf{p}_K-\mathbf{p}_{K-1}^{\mathrm{ref}}\rVert^2\) | \(\lambda\) 为温度参数（`mppi_temperature`），\(\mathbf{v}_{-1}\) 取实测速度 | `src/navigation/planner/mppi/src/mppi.cpp` | `rollout` | 同时约束路径贴合、首步及相邻速度变化平滑、先验 KL 漂移修正（使用投影前扰动 `noise[i]`）和末端防滞后；仅软惩罚速度变化，无硬加速度限制 |
| 信息论指数加权更新 \(\bar{\mathbf{v}}_i^{\mathrm{new}} = \frac{\sum_m w_m \mathbf{v}_{m,i}}{\sum_m w_m},\ w_m = \exp\bigl(\frac{S_{\min}-S_m}{\lambda}\bigr)\) | \(S_{\min}\) 为本轮有限代价样本的最小值 | `src/navigation/planner/mppi/src/mppi.cpp` | `weightedMean` | 跳过代价为 `+\infty` 的无效样本；减去 `minimum` 防止指数下溢（至少一条权重为 1）；循环执行 `config.iterations` 轮，无有限样本时返回空轨迹 |
| 位姿积分与租约速度指令双复核 \(\mathbf{p}_{i+1} = \mathbf{p}_i + \Delta t\,\bar{\mathbf{v}}_i\) | 输出 21 个位姿点与 20 段分段常速指令 | `src/navigation/planner/mppi/src/mppi.cpp`、`src/navigation/planner/grid_local/src/grid_local.cpp` | `sampleMppi`、`localPlanImpl` (`safe`, `commanded`) | 不仅复核 21 点预测轨迹，还将 `valid_until_ns - now` 租约期内实际执行的分段速度积分得到 `commanded` 再次通过 `VolumeGuard`（`safe`）复核；合格才标记 `TranslationMode::kTimedVelocity`，失败不回退几何路径 |
