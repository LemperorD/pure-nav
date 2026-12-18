# 自动录包

`pure_nav_recording` 提供独立的 MCAP 写入器和按车辆运动自动启停的后台录包器。
导航进程把状态、命令、规划与传感器记录到 `/pn/*` 主题，文件可直接用
[Foxglove](https://foxglove.dev/) 打开；不依赖 ROS、`rosbag2` 或 Foxglove SDK。

## 组成

| 文件 | 职责 |
|---|---|
| `mcap_writer.hpp/.cpp` | 写入 MCAP magic、Header、Schema、Channel、Message、DataEnd、Footer |
| `auto_recorder.hpp/.cpp` | 后台线程、预录缓冲、运动/事件触发、静止自动停止、大小与时长轮转 |
| `src/navigation/nav_common/runtime/navigation_recorder.*` | 把 `pure::core` 导航数据结构编码为 JSON 与 Foxglove 点云/坐标变换 |

`pure_nav_recording` 只依赖标准库、POSIX 线程和项目日志库，不写 Chunk、Summary、
附件和索引；读取方顺序扫描数据段即可得到全部消息。DataEnd 带完整 CRC32，Footer
的 Summary 偏移为零。单文件主要由 Schema、Channel 和 JSON/Base64 点云组成，
未做压缩，体积可按点数与录制时长估算。

## 自动触发策略

所有时间判断都使用消息时间戳（单调时钟纳秒），不读取系统墙钟，因此仿真
`--fast` 和离线回放也保持确定性。

1. **开始**：水平速度连续 `start_motion_s` 超过 `motion_speed_mps`，或偏航角速度
   绝对值超过 `motion_yaw_rate_rps`（原地小陀螺也算运动），或出现重要事件
   （定位丢失/退化、会话切换、导航恢复动作等）。
2. **预录**：空闲时只保留标记 `pre_roll` 的轻量主题（状态、命令、事件、目标、
   轨迹摘要、障碍物），默认 2 秒；开始录制时按时间排序补写，再写开始事件。
   点云、地图和 ESDF 不进入预录，避免静止时复制大数组。
3. **停止**：速度低于门限持续 `stationary_stop_s`，且距最近事件至少 `event_hold_s`
   时停止并完成文件；默认分别 10 秒和 5 秒。
4. **轮转**：录制中达到 `max_file_bytes` 或 `max_file_duration_s` 后写停止/开始
   事件并切换到下一个文件，不中断连续场景。
5. **事件保持**：重要事件既可在空闲时触发开始，也会延长事件保持时间，避免
   卡滞处理结束后立刻截断上下文。

写盘在独立线程完成：接口只把命令放入有界队列，不等待磁盘。队列满、目录未启用、
已关闭、非预录主题在空闲期提交时丢弃并计入 `Status::dropped`。预录另有
2048 包、8 MiB 上限。开始录制后点云主题才序列化；开始事件经过队列异步处理，
因此开始瞬间的最早几帧点云可能尚未写入，而状态和命令由持续采集补齐。

## 配置与用法

导航进程配置 `config/navigation.yaml` 增加 `recording` 段，`directory` 为空或
整段省略时关闭：

```yaml
recording:
  directory: ../run/recordings   # 相对本配置文件；不能等于任何输入/输出文件
  prefix: pure_nav
  motion_speed_mps: 0.05
  motion_yaw_rate_rps: 0.1
  start_motion_s: 0.3
  stationary_stop_s: 10
  event_hold_s: 5
  pre_roll_s: 2
  max_file_duration_s: 600
  max_file_bytes: 268435456
  queue_capacity: 4096
```

导航进程在 `debug_snapshot` 为 20 Hz 时复用同一个调试快照线程记录状态、地图、
路线与地形；`debug_snapshot` 为空但启用录制时仍会运行该线程。输入线程记录原始
扫描与逐帧 IMU，控制线程记录发布前的底盘命令。接口失败只记一次警告，不改变
导航控制输出。

仿真入口使用命令行开关，并在末尾 JSON 增加 `recording_files`、
`recording_packets`、`recording_dropped`：

```bash
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --goal -3.8 3.5 --duration 13 --fast --require-arrival \
  --snapshot /tmp/nav.json \
  --record /tmp/pure-nav-recording \
  --record-start-motion 0.2 --record-stationary-stop 3 \
  --record-event-hold 0.2
```

未传 `--record` 时不创建录制器，行为与以前一致。目录不能与配置、世界、快照或
目标信箱同路径。`--fast` 使用仿真时间推进，自动启停仍按 0.02 秒控制周期判断。

## 录制文件与主题

文件名 `prefix-YYYYMMDD-HHMMSS-mmm-pid-index.mcap`。`NavigationRecorder` 注册：

| 主题 | 消息 | 说明 |
|---|---|---|
| `/pn/state` | `pure_nav.NavigationState` | 20 Hz；位置、姿态、速度、定位状态 |
| `/pn/pose` | `foxglove.FrameTransform` | 20 Hz；参考系到跟踪对象的位姿 |
| `/pn/command` | `pure_nav.ChassisCommand` | 每次发布；底盘速度与有效性 |
| `/pn/event` | `pure_nav.NavigationEvent` | 状态切换、恢复动作、到达等 |
| `/pn/goal` | `pure_nav.NavigationGoal` | 1 Hz 或每次调用节流；当前任务 |
| `/pn/global_route`、`/pn/local_trajectory` | `pure_nav.Trajectory` | 5 Hz；规划状态与路点 |
| `/pn/global_route_points`、`/pn/local_trajectory_points` | `foxglove.PointCloud` | 5 Hz；点云形式路线，intensity 为相对时间 s |
| `/pn/terrain` | `pure_nav.TerrainSummary` | 2 Hz；地表尺寸、障碍与通道计数 |
| `/pn/surface` | `foxglove.PointCloud` | 1 Hz；地形高程点，intensity 为地形类别 |
| `/pn/dynamic_obstacles` | `pure_nav.DynamicObstacles` | 5 Hz；跟踪身份、位置、速度与预测期限 |
| `/pn/scan` | `foxglove.PointCloud` | 5 Hz；原始扫描，最多 20000 点 |
| `/pn/map` | `foxglove.PointCloud` | 1 Hz；调试地图，最多 20000 点 |
| `/pn/esdf` | `foxglove.PointCloud` | 1 Hz；距离场切片，intensity 为有符号距离 |
| `/pn/imu` | `pure_nav.ImuSample` | 录制期间的逐采样 IMU |
| `/pn/recording` | `pure_nav.RecorderEvent` | 自动录包器写入的开始、停止、轮转事件 |

所有消息使用 `json` 编码与 `jsonschema`；点云和位姿的 Schema 名称对应 Foxglove
内置类型，可直接在 3D 面板选择 `map`/`odom`/`base` 坐标系查看。自定义 JSON
字段中的 64 位时间、会话和任务标识使用字符串，避免浏览器数值精度损失。
点云字段为 `x/y/z/intensity`（FLOAT32，16 字节 stride），Base64 数据与
`point_stride`、`fields` 一致。

## 验证

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R 'common_recording|gazebosim_navigation_recording' --output-on-failure
```

`common_recording` 校验 MCAP 结构、DataEnd CRC、预录内容、静止不启动、运动开始、
静止自动停止、事件触发和停止原因；`gazebosim_navigation_recording` 在 Gazebo 中
运行静止与运动两个闭环，检查静止不产生文件、运动产生文件、主题覆盖和自动停止。
这两项不验证 Foxglove 实际渲染或压缩；当前未写 Chunk/Summary，长时间大文件需自行
评估磁盘与读取性能。
