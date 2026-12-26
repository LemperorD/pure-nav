# 2026-12-26 仿真与算法闭环实验总索引

本文汇总 `pure-nav` 2026-12-26 周期内完成的四组端到端仿真实验（E1–E4），记录代码基线、产物目录、核心量化指标及剩余实车验收项，保证每一项工程结论均可追溯至原始配置与可复现数据。

> 原始大体积实验产物位于 `run/experiments/`（已由 `.gitignore` 排除，不提交至 Git），对应设计文档与核心源码均已合入本机 `main` 分支。

## 1. 实验总览表

| 编号 | 实验主题 | 主提交（`main`） | 产物目录 | 核心量化结论 | 专题文档 |
|---|---|---|---|---|---|
| **E1** | RMUC 2027 ESDF 局部规划早段拒绝与 `minco_opt` 反转诊断修复 | `42f8cbb` | `run/experiments/e1_esdf_diagnosis_20261226/` | 10 组配对实验由 **2/10 到达**（1567 次拒绝，平均终点误差 \(3.8657\,\text{m}\)）提升至 **10/10 全部到达**（20 次短暂拒绝，平均终点误差 \(0.0887\,\text{m}\)），`ctest` 91/91 通过 | [两级规划](../navigation/GRID_ESDF_EGO.md) |
| **E2** | GPU 雷达真实步兵动态障碍 6×6 配对消融与 `E2-C` 近距回波定位 | `46b3fb3` | `run/experiments/e2_dynamic_obstacle_20261226/` | B1/B2/B3 GPU 命中移动步兵 100%；默认 `R0`（滑窗回归 + 6 点门限）静态 FPR **0.0000**（含静止步兵 100/100 帧）、动态 Recall **0.973**、P50 耗时 **0.061 ms**；证实 `E2-C` 近距差异由 \(0.202\,\text{m}\) 杆臂导致（\(0.838\,\text{m}\) vs \(1.105\,\text{m}\)），非掩码 bug；`ctest` 93/93 通过 | [动态障碍评估](../perception-algorithms/DYNAMIC_OBSTACLE_EVALUATION.md) |
| **E3** | 赛场级红蓝自发光装甲板、旋转前哨站/能量机关与全 13 地图真实视觉闭环 | `0e58a39` | `run/experiments/vision_sim_20261226/` | 13 地图 × 红蓝（26 组）**0 黑屏**；真实 `armor_v8` + `vehicle_ekf` 颜色/类别准确率 **1.000**、跟踪覆盖率 **0.966–0.967**；前哨/大小符物理关节速度 RMSE \(2\times 10^{-6}\)–\(7.5\times 10^{-4}\,\text{rad/s}\)，`rune_v8` 暗场 5 点检出率 \(59.3\%\)–\(88.1\%\)；`ctest` 95/95 通过 | [视觉仿真闭环](../autoaim/GAZEBO_VISION_VALIDATION.md) |
| **E4** | 电控 v5 243B 上行反馈整车坐标链与底盘 vs 云台雷达真实 Point-LIO 对比 | `e1687d5` | `run/experiments/vehicle_frames_20261226/` | 84 组 run；无噪声运动学位置误差 \(\le 10^{-13}\,\text{m}\)；真实 Point-LIO 4 rad/s 自旋云台稳向 ATE **\(0.0028\,\text{m}\)** 优于底盘 **\(0.0125\,\text{m}\)**；故障注入证实底盘定位零 MCU 依赖、云台 50 ms 延迟失定位、断流撤销延迟 **0 周期**；`firmware_snapshot` 精确复现 \(1/1000\) 线速与 \(1/300\) 角速断点；`ctest` 101/101 通过 | [整车坐标系](../architecture/VEHICLE_FRAMES.md)、[电控 v5 集成](../guides/SENTRY_V5_INTEGRATION.md) |

## 2. 复现命令速查

```bash
# 全量构建与自动化测试验收（101 项）
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --no-tests=error --output-on-failure

# 独立验证
python3 src/test/test_driver/sentry_vectors.py --check
python3 scripts/simulation/test_world_catalog.py
python3 scripts/generateApiManual.py --check
python3 scripts/buildDocs.py --check

# 各实验组复现入口
python3 scripts/simulation/run_e2.py
python3 scripts/simulation/run_e3.py
python3 scripts/simulation/run_e4.py
```

## 3. 尚待实车确认清单

以下项目已通过仿真或源码静态审计定位，但必须在真实硬件上完成最终闭环确认（**[尚待确认]**）：

1. **双板电控固件速度链路**：Board 1 `0x11F` 恢复 `AutoAimFlag`/`Total_Or_Partial_Flag`，Board 2 修复全自动分支 `big_yaw_coordinate_*` 赋值与 SI 单位统一，并完成架空轮子四角度台架验证后方可解除 `config/vehicle_frames.yaml` 的 `monitor_only: true`。
2. **实车时间同步与 PTP**：在实车上位机部署并验证 `ptp4l`/`phc2sys`，关闭赛场 WiFi/NTP 自动校时，实测 MID360 `time_type=1` 与 MCU 串口传输延迟 \(\hat\tau_{\mathrm{transport}}\)（参见 [SLAM 实车调试经验](../guides/SLAM_DEBUGGING.md)）。
3. **真实 MID360 滚动扫描畸变与海康实拍域差**：使用实车录包复核高速小陀螺帧内滚动畸变下的底盘 vs 云台 LIO 对比、稀疏动态目标点云下的 `R0` 误检率，以及实拍工业相机下的 `armor_v8`/`rune_v8` 闭环精度。
