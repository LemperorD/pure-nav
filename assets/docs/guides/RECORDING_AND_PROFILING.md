# 导航调试：MCAP 自动录包与分阶段性能采样

排查“为什么停下”时，用 MCAP 对齐目标、轨迹、命令和车辆反馈。排查“哪一步变慢”时，用仿真的 `--profile` 查看每个阶段的耗时。两项功能独立开启，默认均关闭。

## 先跑一次可复现的短程仿真

按[仿真快速上手](../getting-started/SIMULATION_QUICK_START.md)构建 Harmonic 后端。在仓库根目录运行下列命令，使用 RMUL 2026 红方出生点附近的目标。换场地时需要重新选择目标。

```bash
out="$(mktemp -d)" && echo "$out" && \
bin/pure_nav_sim_navigation --config config/simulation/gazebosim.yaml \
  --goal -3.8 3.5 --duration 13 --fast --require-arrival \
  --snapshot "$out/nav.json" --record "$out/bags" \
  --record-start-motion 0.2 --record-stationary-stop 3 \
  --record-event-hold 0.2 --profile
```

这里直接调用仿真程序。三个时间参数只为缩短这次实验的触发与等待时间，单位为秒。`--fast` 下仍按仿真时间判断运动和静止。

| 查看位置 | 预期结果 | 如何解释 |
|---|---|---|
| 终端末尾的 JSON | `arrived` 为真，`recording_files` 为 1，`recording_packets` 大于 0 | 到达目标且有数据写入。另查 `recording_dropped` 判断是否发生丢弃 |
| `$out/bags/*.mcap` | 用 Foxglove 打开，检查 `/pn/recording` | 正常应先看到 `started / motion`，停车后看到 `stopped / stationary` |
| `$out/nav.json` | 最新调试快照 | 适合检查最后状态。完整时间序列看 MCAP，耗时统计看终端 |

若程序不识别 `--record` 或 `--profile`，检查 `bin/pure_nav_sim_navigation --help` 并重新构建。若没有文件，先看车辆是否持续运动或出现触发事件，再检查目录权限和剩余空间。全程静止且没有触发事件时，文件数为零符合预期。

## 实车如何开启和停止

在 [config/navigation.yaml](../../../config/navigation.yaml) 中取消已有 `recording` 段的注释。只需启用目录时，可保留其他字段的注释。

```yaml
recording:
  directory: ../run/recordings
```

路径相对 YAML 文件解析，以上配置写入仓库的 `run/recordings/`。省略该段或将目录设为 `""` 即关闭。配置修改后用 `bin/pure_nav_navigation_process --config config/navigation.yaml --check-config` 检查，再按[实车上手](../getting-started/HARDWARE_QUICK_START.md)启动。仿真程序单独读取 `--record DIR`。

| 阶段 | 默认行为 |
|---|---|
| 触发 | 水平速度达到 0.05 m/s 或偏航角速度绝对值达到 0.1 rad/s，持续 0.3 秒。重要事件也可直接触发 |
| 预录 | 补写最近 2 秒的轻量数据。点云、地图和 ESDF 不预录，起始处可能缺少几帧点云 |
| 停止 | 连续静止 10 秒，且距最近一次重要事件至少 5 秒 |
| 分卷 | 单文件达到 600 秒或 256 MiB 时切换文件。总目录仍会增长，需留意磁盘空间 |

## 用时间线定位问题

1. 在 `/pn/event` 找到定位切换、恢复或到达时刻，再看 `/pn/goal` 确认当时的任务。
2. 对照 `/pn/global_route` 和 `/pn/local_trajectory`。全局路线存在但局部轨迹失效时，检查同一时刻的 `/pn/dynamic_obstacles` 和 `/pn/terrain`。
3. 若轨迹有效，比较 `/pn/command` 与 `/pn/state`，区分指令变化与反馈滞后。仿真使用真值位姿，实车还需结合传感器时间戳检查定位。

具体主题取决于输入和运行模式。完整字段、频率和队列限制见[录包模块](../../../src/common/recording/README.md)。

## 如何读性能报告

终端 JSON 中的 `profile.stages` 按阶段统计。先看 `total_ms` 找到累计开销最大的阶段，再用 `calls` 和 `mean_ms` 区分调用频繁和单次耗时高。对照 `p50_ms`、`p95_ms` 与 `max_ms` 判断偶发延迟。

比较规划器时，保持场地、目标、时长、渲染和录包选项一致，只改变 `--planner`。先确认两次都到达，再比较 `local_plan`。若总耗时仍高，继续检查 `physics`、`occupancy_mapper` 和 `debug_snapshot`。各阶段调用频率不同，累计耗时不能直接当作单个控制周期的延迟。跨地图数据见[线程预算实验](../research/THREAD_BUDGET_20261217.md)。

## 回归检查

使用 `--tests` 构建并启用 Gazebo Sim 后执行以下命令，确认两项测试都被选中。

```bash
ctest --test-dir build -R '^(common_recording|gazebosim_navigation_recording)$' --output-on-failure
```

前者检查录包器与文件结构，后者检查静止不录、运动触发、停车停止及实际主题。其他仿真用例见[主线集成报告](../research/INTEGRATION_20261218.md)。
