# Point-LIO 实机测试

当前默认运行 `bin/pure_nav` 即启动 driver、navigation 和 ui。
driver 仅启用 Livox（含内置 IMU），不初始化 Hik 相机或底盘串口。
navigation 为 `mapping + remote`，仅创建 Point-LIO，不创建决策、规划或控制线程，
不发送底盘运动命令。ui 同时运行 Pangolin 三维窗口和局域网 Web 页面。

## 第一步：选择安装坐标链

在 `config/navigation.yaml` 设置 `frames.lidar_mount: chassis` 或 `gimbal`。
两种方式均由 LIO 跟踪雷达内置 IMU；恢复底盘状态所需的固定外参/动态关节反馈不同。
先阅读 [实车上手：安装位置与云台类型](HARDWARE_QUICK_START.md)，再执行以下步骤。

## 启动

首次构建依赖按 [构建说明](BUILD.md) 安装，已有依赖时：

```bash
cmake -S . -B build -DPURE_NAV_UI_VISUAL=ON
cmake --build build -j4
bin/pure_nav --check-config
bin/pure_nav_driver_process --check-config
bin/pure_nav_navigation_process --check-config
bin/pure_nav_ui_process --check-config
bin/pure_nav
```

需要退出当前缓存中的独立构建模式（如 `PURE_NAV_SLAM_ONLY`），才能构建驱动和导航。
也可使用 `scripts/autoBuild.sh project --tests`，该脚本会清除独立模式。
配置和资源不依赖启动工作目录，参数修改后需重启进程。

雷达网络配置在 `config/driver/livox_mid360.json`。当前 `host_ip` 为
`192.168.11.1`，必须对应实际连接雷达的本机网卡地址；仅修改 JSON 不会配置网卡，
也不会修改雷达 IP。若主机未配置此地址，SDK 会在绑定 socket 时失败，主进程随后
回收全部子进程。按实际网卡和雷达地址修改，详见 [Livox 驱动说明](../../../src/driver/livox_driver/README.md)。

Pangolin 正常运行需要图形桌面。局域网浏览器访问
`http://<运行主机的局域网IP>:8080`，无需外网；监听参数为 `config/ui.yaml`
中的 `0.0.0.0:8080`。两端共用 `run/navigation.json`，以 5 Hz 更新。
没有有效输入时显示等待或过期，不会伪造地图。

启动时先将雷达水平、静止放置，再缓慢移动进行测试。当前初始姿态为单位四元数，
不会自动估计重力对齐或静止零偏；倾斜启动需修改 Point-LIO 的 `frames.initial_pose`。
base 定义为 MID360 内置 IMU 坐标系，IMU 以 SI 单位直接输入。
LiDAR 到 IMU 的默认平移为 `[-0.011, -0.02329, 0.04412] m`，旋转为单位阵，
沿用仓库 `faster-lio/config/mid360.yaml` 的 MID360 配置；更换型号或轴定义时需标定。

## 输入与参数

`config/navigation.yaml` 的 `input` 仅为传感器接入参数：

| 参数 | 默认 | 含义 |
|---|---|---|
| type | livox | 内置共享内存输入，不需要额外 `.so` |
| driver_config | driver/livox.yaml | 与驱动读取同一份共享内存配置 |
| scan_duration_ms | 100 | 10 Hz 时间窗口；不依赖循环的 frame_cnt 作为扫描序号 |
| min_range_m / max_range_m | 0.5 / 100 | 距离过滤 |
| point_stride | 3 | 每三个原始点保留一个，保留原始采样时间 |
| max_imu_gap_ms | 50 | IMU 允许的最大间隔，不应高于算法 max_gap_s |
| max_packet_gap_ms | 5 | 点云包时间间隔异常阈值 |

算法参数在 `config/slam/pointlio.yaml`，
包括外参、初始姿态、重力、噪声、匹配及地图。当前重力 `9.80665 m/s²` 与驱动
g 转 SI 的系数一致；地图体素 0.2 m，最多 200000 点。
驱动同时提供 100ms 时间分帧兜底，避免非重复扫描的固定 frame_cnt 导致点云无限累积。
共享内存容量在 `config/driver/livox.yaml` 中为 8192，导航自动读取，不需重复填写。

两路设备时间共用一个映射到主机 steady clock 的固定偏移，保留设备时间差。
点时间由包时间戳和 `time_interval / (dot_num - 1)` 恢复，过滤后仍保留其真实时间位置。
启动时等待共享内存和两路数据；允许丢弃缺少 IMU 覆盖的首个扫描。
扫描只有在 IMU 覆盖当前扫描末端及前次积分边界后才交给算法。
持续保留前次积分所需的边界样本；丢包扫描被丢弃，其间 IMU 历史仍保留。
共享内存溢出、IMU 缺口、时钟回退/切换、设备变化会明确报错，要求修复后重启，
不会继续将不连续的惯性历史作为正常输入。

正常运行会记录首帧及每 50 帧的点数、IMU 数、定位状态和位置。
状态值：0 初始化、1 跟踪、2 退化、3 丢失。超过 5 秒无同步扫描会打印等待提示。
`Ctrl+C` 退出并保存地图到 `maps/site.xyz`；没有至少五个有效地图点时不覆盖文件。
可用 `PURE_NAV_LOG_DIR=run/logs bin/pure_nav` 保留各进程日志。

## 验证边界

`app_livox_input` 测试通过真实 POSIX 共享内存投递 Livox 原包和 SI IMU，验证
延迟启动、逐点时间、跨帧积分边界、丢包扫描拒绝，并启动实际导航可执行程序运行
Point-LIO，检查静态场景跟踪、快照和退出保存地图。
`python3 src/ui/test/test_process.py bin/pure_nav_ui_process` 使用 EGL 离屏渲染
验证 Pangolin 与 Web 同时运行、端口冲突和退出回收。
模拟数据测试不能替代实际雷达连通、外参、初始姿态和运动场景的验收。
