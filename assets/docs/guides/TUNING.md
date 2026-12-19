# 调参指南

先确认传感器、坐标系和时间同步，再调整算法。一次只改变一组参数，并记录相同路线的前后结果。传感器频率、时间同步和实验数据留存的检查见 [SLAM 实车调试经验](SLAM_DEBUGGING.md)。

## 调参顺序

1. **安装与外参**：选择 `config/navigation.yaml` 的 `frames.lidar_mount`，核对 LiDAR → IMU 固定外参。云台安装自主导航还需要同步关节反馈。
2. **数据质量**：检查点云丢包、IMU 时间间隔、扫描完整性；先修复输入，再调滤波器。
3. **定位与地图**：静止、直线、转弯分别验证漂移和地图重影。
4. **地形与规划**：确认车体尺寸、膨胀边界及未知区域处理，再检查路径。
5. **跟踪控制**：低速调平移，再调朝向；最后逐步提高速度。

## Point-LIO

文件：[`config/slam/pointlio.yaml`](../../../config/slam/pointlio.yaml)。下表为当前仓库值，修改后重启。

| 参数 | 当前值 | 如何判断 |
|---|---|---|
| `frames.lidar_in_base` | LiDAR → IMU 外参 | 静止建图正常、转动重影时，先检查外参与时间同步；不要用增大噪声掩盖误差 |
| `imu.max_gap_s` | 0.05 s | IMU 断流上限；超限应排查输入，不应随意放宽 |
| `map.voxel_size_m` | 0.2 m | 较小保留更多细节，同时增加计算与内存开销 |
| `map.max_points` | 200000 | 结合运行时内存和地图范围选择 |
| `matching.max_distance_m` | 1.0 m | 匹配距离；过大可能接纳错误对应，过小可能丢失匹配 |
| `matching.min_matches` | 6 | 最少匹配数；应结合退化场景验证 |
| `state.validity_ms` | 100 ms | 状态有效期；不是定位精度参数，不能靠增大它解决延迟 |

## 输入与调度

文件：[`config/navigation.yaml`](../../../config/navigation.yaml)。

- `input.scan_duration_ms`：扫描窗口，当前 100 ms。减小会提高帧频但减少每帧点数。
- `input.point_stride`：当前 3；增大降低处理量，也会损失几何信息。
- `input.min_range_m / max_range_m`：过滤范围，需要排除自身遮挡并保留有效场景。
- `scheduling` 控制决策与规划调度；控制频率由控制器自身配置提供。

## 全向 PID

文件：[`omni_pid/config.yaml`](../../../src/navigation/nav_common/controller/backends/omni_pid/config.yaml)。

先低速测试，保持积分项为零，调整 `translation_kp` 观察接近目标的速度与超调；
再用 `translation_kd` 抑制变化。出现抖动时先检查定位和周期，不要持续增大微分。
`lookahead_m` 决定前视点距离：较大通常更平滑，但可能切弯。
`position_tolerance_m` 应结合定位精度与任务需求设置。

旋转增益 `rotation_kp/ki/kd` 控制轨迹朝向跟踪。
当前控制器仍输出底盘系速度；持续小陀螺需要独立航向策略和 MCU 实时坐标变换，
不能通过把旋转增益调大实现。

## MPC

文件：[`mpc/config.yaml`](../../../src/navigation/nav_common/controller/backends/mpc/config.yaml)。

| 参数 | 当前值 | 影响 |
|---|---|---|
| `horizon` / `step_s` | 20 / 0.05 s | 当前预测时间 1 s；增大时域增加计算量 |
| `position_weight` | 15 | 位置跟踪代价 |
| `heading_weight` | 4 | 朝向跟踪代价，并非小陀螺速度开关 |
| `velocity_weight` | 0.2 | 速度偏离参考的代价 |
| `slew_weight` | 0.5 | 相邻控制变化的代价 |
| `iterations` | 120 | 迭代上限；结合实际周期耗时验证 |

## 验证与回退

保留修改前的 YAML。运行 `bin/pure_nav_navigation_process --check-config` 检查配置，
然后在相同路线比较跟踪误差、到达稳定性、定位状态和处理耗时。
参数检查通过不代表实车运动已验证。出现失定位、明显振荡或持续超时，回退本次改动并排查输入。

参数完整目录见 [配置规则](CONFIGURATION.md)，接口语义见 [导航 API](../reference/NAVIGATION_API.md)。
