# 自瞄接入雷达动态障碍辅助：仿真与结果

2026-12-17。本轮在 `feat/autoaim-lidar-assist` 分支进行。目标不是让雷达替代
视觉检测，而是验证一条低风险的第一版融合：视觉是目标身份、装甲面和几何的
唯一来源；雷达动态航迹只在视觉短时丢失时提供速度辅助，延长可预测时间，
并禁止雷达辅助状态触发 `fire_authorized`。

## 1. 代码接入

- `AutoAimInput` 增加 `lidar_obstacles`，字段类型复用导航感知层的
  `DynamicObstacle`，包含 `header/frame/session/valid_until/track_id/confirmed`、
  位置、速度和半径。参考系须与 `observer` 相同。该字段属于输入合同，真实设备
  后端/跨进程通信还须提供它；仿真在 `AutoAimSimulation` 内直接构造。
- `TargetState` 与 `TargetPrediction` 增加 `lidar_assisted`，表示当前估计是否
  依赖雷达辅助保持。它不刷新最后一次视觉观测时间，也不是目标身份或装甲面的
  新来源。
- `ConstantVelocityTracker` 增加可选 `lidar_assist` 参数块。视觉检测存在时
  仍按原逻辑更新，不使用雷达状态；视觉检测缺失时，在航迹与视觉预测位置的
  关联门限内选择最新、已确认、同参考系、未过期的雷达航迹：
  - 用 `Filter::updateVelocity` 把雷达平移速度作为伪速度量测；
  - 把最大预测期限从 `max_prediction_s=0.3 s` 延长到
    `lidar_max_hold_s=1.2 s`，但最终 `valid_until` 仍受雷达 `valid_until` 限制；
  - 不把雷达簇中心当作装甲点位置量测。速度伪量测会通过状态协方差交叉项
    影响运动状态，但当前实现把雷达航迹视为车体运动速度来源，不假设车体
    中心等于所选装甲板中心；`kTracking` 仍要求新视觉观测，雷达保持期间状态为
    `kPredicting`。
  - 雷达帧不匹配、过期、未确认、老化或超过关联门限时退回原视觉预测；视觉
    超过最长辅助时间后按原逻辑进入 `kLost`。
- `gimbal_ballistic` 的发射许可增加 `!target.lidar_assisted` 条件：纯雷达保持
  期间可以继续跟随，但不能授权发射。
- 其余 tracker（`vehicle_ekf`、前哨/能量机关）本轮没有接入雷达辅助；仿真
  使用 `constant_velocity` 原型。

## 2. 仿真实验

脚本：[`scripts/recordAutoAimLidarAssist.py`](../../../scripts/recordAutoAimLidarAssist.py)。
配置：

- 基准 [`config/simulation/autoaim_visual.yaml`](../../../config/simulation/autoaim_visual.yaml)
- 雷达辅助 [`config/simulation/autoaim_lidar.yaml`](../../../config/simulation/autoaim_lidar.yaml)

两次运行使用相同的理想虚拟相机、目标运动、检测尺寸和视觉遮挡窗口：

- 目标相对初始底盘位置 3 m，横向正弦振幅 0.6 m，竖向振幅 0.05 m，周期 8 s；
- 4.0 s 到 5.0 s 停止绘制目标，模拟视觉遮挡；
- 基准不提供雷达动态航迹；
- 辅助运行每帧生成 9 个世界系点，位置围绕目标真值并加入 0.02 m 噪声，
  交给真实 `DynamicTracker` 生成 `DynamicObstacle` 航迹，再延迟 0.08 s 送入
  `AutoAimInput.lidar_obstacles`；这是对感知输出的仿真替代，不是从原始 MID360
  扫描运行 M-detector 的等价验证。
- 两次运行都使用 `gimbal` 位置模式、颜色检测和恒速跟踪；画面与解算由同一
  仿真循环产生，离线脚本只做并排合成与统计。

脚本自动捕获每次 50 ms 发布的自瞄快照（显示帧约 16.7 Hz），生成
`assets/docs/simulation_render/20261217/` 下的视频、逐帧 CSV、结果 JSON 和
接触表。视频中左侧是纯视觉，右侧是视觉+雷达；黄色十字是仿真真值在虚拟相机
中的投影，绿色框是视觉检测框，下方是云台角误差随时间的曲线。

## 3. 结果

![自瞄视觉遮挡与雷达辅助接触表](../simulation_render/20261217/autoaim_lidar_assist_contact.jpg)

[下载实验视频](../simulation_render/20261217/autoaim_lidar_assist.mp4)；
原始结果见[结果 JSON](../simulation_render/20261217/autoaim_lidar_assist.json)
和[逐帧 CSV](../simulation_render/20261217/autoaim_lidar_assist.csv)。

| 指标 | 纯视觉 | 视觉 + 雷达辅助 |
| --- | ---: | ---: |
| 快照有效解算帧 | 122 / 134 | 134 / 134 |
| 丢失状态帧 | 12 | 0 |
| 遮挡窗口有效解算帧 | 5 / 17 | 17 / 17 |
| 遮挡窗口平均角误差 | 3.26° | 1.34° |
| 遮挡窗口最大角误差 | 6.60° | 1.52° |
| 遮挡后平均角误差 | 0.90° | 0.67° |
| 全程平均角误差 | 1.24° | 0.91° |
| 雷达辅助帧 | 0 | 17 |

更细的计数：纯视觉在遮挡窗口内只有 5 帧仍处于最后视觉观测后的
`max_prediction_s=0.3 s` 有效期内，其余 12 帧状态为丢失、解算无效；雷达
辅助运行在遮挡窗口内始终为 `kPredicting` 且每帧都有雷达航迹，17 帧全部
标记 `lidar_assisted=true`。遮挡结束后两者都重新进入 `kTracking`，但雷达
辅助运行已经保留了运动速度，恢复阶段平均误差更低。

这说明在当前模拟的接口和运动条件下，**雷达速度辅助主要改善的是短时视觉
丢失时的跟踪连续性和期间误差**，而不是在视觉存在时改变目标检测/装甲面
识别。结果不是实车命中率、真实 MID360 噪声或 M-detector 分割精度的证明。

## 4. 验证

```bash
git switch feat/autoaim-lidar-assist
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure \
  -R '^(autoaim_contracts|autoaim_gimbal_control|gazebosim_autoaim_closed_loop|ui_snapshot|ui_parameters)$'
python3 scripts/recordAutoAimLidarAssist.py
```

`autoaim_contracts` 新增了 `lidar assisted visual hold`：

- 视觉检测正常时保持 `kTracking`；
- 超过 `max_prediction_s` 但在 `lidar_max_hold_s` 内，且存在同帧、同参考系、
  已确认雷达航迹时，状态为 `kPredicting` 且 `lidar_assisted=true`；
- 错误参考系的雷达航迹被拒绝；超过最长辅助时间、没有雷达航迹时恢复丢失；
- `TargetPrediction` 保留 `lidar_assisted`；视觉重新出现后恢复 `kTracking`
  并清除该标记。
- `autoaim_gimbal_control` 检查 `lidar_assisted=true` 时弹道模式拒绝发射许可。
- `ui_snapshot` 检查快照中雷达航迹、`prediction.lidar_assisted` 和仿真 `oracle`
  字段的数值/边界编码。
- 新增 `gazebosim_autoaim_lidar_closed_loop`：在 Gazebo Sim 虚拟相机闭环中启用
  带 0.02 m 噪声、80 ms 延迟的模拟雷达航迹，检查遮挡窗口内 `kPredicting`、
  `lidar_assisted=true`、持续有效解算、雷达航迹存在和遮挡后恢复。

最终全量 `ctest --test-dir build --output-on-failure`：**81/81 通过**。

## 5. 未完成边界

1. **跨进程数据链路**：仿真在 `AutoAimSimulation` 内注入航迹；真实运行时
   `pure_nav_navigation_process` 和 `pure_nav_auto_aim_process` 之间还没有共享
   内存环或后端协议把 `TerrainMap::dynamic_obstacles` 送到自瞄进程。设备后端
   需要把同源、同参考系、带时间戳的航迹填入 `AutoAimInput.lidar_obstacles`。
2. **M-detector 端到端**：本轮没有从真实或合成完整扫描启动 M-detector；仿真
   使用实际 `DynamicTracker` 消费合成的目标点簇。要验证 M-detector，应使用
   真实 MID360 或带背景的仿真扫描，并比较其运动点召回、延迟和误报。
3. **整车 EKF**：当前只接入 `constant_velocity` 原型。`vehicle_ekf` 的状态
   包含车心、速度和装甲面几何，下一步需要加入车心/速度的雷达伪量测模型和
   马氏距离门控；不能把雷达球心直接当装甲板中心。
4. **硬件与安全**：没有真实相机、云台、发射延迟、扳机或实车标定；雷达辅助
   期间禁止发射是本轮明确的软件边界，仍需设备端实现和验收。
5. **更精准的静态帧**：本实验的目标运动是已知正弦、视觉检测没有像素噪声，
   且雷达点簇直接来自真值附近；它验证接口、时间轴和丢失保持，不证明真实
   场景下在所有运动/遮挡模式都能提升精度。
