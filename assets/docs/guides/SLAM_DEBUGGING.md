# SLAM 实车调试经验

> 记录人：LemperorD  
> 记录时间：2026-12-20 04:39（Asia/Shanghai）  
> 背景：调试一个无人机巡检 SLAM 项目时的心得  
> 本文位置：pure-nav `assets/docs/guides/SLAM_DEBUGGING.md`（同一经验也整理在 guganav）

**给 AI 代理：** 修改或排查 SLAM、雷达驱动、时间同步、录包、调参相关代码/配置前，先完整阅读本文；分析问题时要给出实测依据（MCAP、日志、配置、命令输出），不要只根据默认参数下结论。排查或修复完成后，还要把新的 bug 结论与调试心得补充到本文（见第 7 节）。根目录 [`AGENTS.md`](../../../AGENTS.md) 也指向本文。

这份文档记录的是我在调试一个无人机巡检 SLAM 项目时得到的经验和习惯。项目对象是无人机巡检，不是地面哨兵；但雷达频率取舍、实验数据留存、传感器与上位机 PTP 时间同步、网页调试和现场 WiFi/NTP 风险这些问题是共通的。本文按 pure-nav 的输入、录包和 Web 调试入口做了对应，供后续做导航/SLAM 的同学参考。重点不是某个参数的具体数值，而是**怎么测、怎么留证据、怎么避免时间基准被破坏**。

## 0. 结论速览

1. **雷达的“实际转动/出帧频率”和“驱动/应用侧组帧频率”是两个量。** 组帧长度和抽稀比例应当实测选取；对 Point-LIO 来说，单帧点云过大容易处理不过来，过小又会让状态更新与感知点云不足。
2. **实验数据一定要留下来。** 录包、配置、日志、代码版本和实验条件缺一不可。AI 时代离线回放和批量调参的成本很低，真正稀缺的是可复现的数据。
3. **雷达和上位机要做时间同步，优先用 PTP。** 如果时间基准不一致，采集过程中会出现雷达时间戳调变；PTP 让传感器使用内部时间戳，不再依赖数据到达上位机的时间，对网口相机同样适用。
4. **网页端调试很好用，但上赛场前要关掉 WiFi/NTP 自动校时。** 主机时间一旦在运行中被 NTP 校正，PTP 会把传感器时间一起带跳，SLAM 会出大问题。

## 1. 雷达频率：先把两个频率分开，再实测组帧长度和密度

### 1.1 两个频率不是一回事

有些雷达自身的转动频率或出帧频率是固定的，应用侧还可以决定多久组一帧、每帧取多少点。前者是传感器真实出数据/转动的速度，后者决定 SLAM 每次拿到多长时间、多少点的数据。两者不能互相替代，也不能直接拿应用侧参数当传感器实际频率。

在 pure-nav 中，相关的入口是：

| 位置 | 参数/行为 | 当前值 | 含义 |
| --- | --- | --- | --- |
| `config/navigation.yaml` | `input.scan_duration_ms` | `100` ms | `LivoxInput` 按这个时间窗把共享内存里的原始点云包组成一帧 |
| 同上 | `input.point_stride` | `3` | 每 3 个原始点保留 1 个，保留原始采样时间 |
| `src/driver/livox_driver/src/livox_types.cpp` | `FrameAssembler` | 100 ms 兜底 | 驱动回调/重建帧时，按 `frame_cnt` 或 100ms 设备时间窗分帧 |
| `config/navigation.yaml` | `algorithms.slam` | `pointlio` | 选择 SLAM 算法；Point-LIO 参数在 `config/slam/pointlio.yaml` |

注意这两条组帧路径不要混淆：导航里的 `LivoxInput` 直接消费共享内存里的原始包，按 `input.scan_duration_ms` 组帧；驱动内部的 `FrameAssembler` 供驱动回调/重建帧使用，按 `frame_cnt` 或 100ms 设备时间窗兜底。只改 SLAM 的帧长时改前者；如果也要让驱动回调统一换帧长，后者才需要一起改。

`input.scan_duration_ms` 和 `input.point_stride` 决定的是“交给 SLAM 的一帧有多长、多密”，不是雷达自身的出帧/转动频率。当前 pure-nav 没有单独的 `publish_freq` 和 `lidar_time_inte` 参数，不要照搬其他 ROS 仓库的名字；在本仓库里对应的是上述输入组帧参数和 `config/slam/pointlio.yaml` 内部的滤波参数。

Point-LIO 是逐点更新状态的：每个被保留的点都会进入滤波更新。单帧点云越大（时间窗变长或抽稀变小），单次处理时间越长，容易产生队列积压；单帧点云越小，每帧有效点变少，状态更新和下游感知拿到的点云也会减少。因此不能在不知道传感器实际能力和处理器耗时的情况下拍一个值。

### 1.2 怎么实测选组帧参数

1. **固定条件。** 同一场景/路线、同一传感器安装、同一 `point_stride` 和 Point-LIO 参数、同一启动方式；尽量关闭额外渲染和录包以外的负载。每种组合至少跑 2~3 次。
2. **先测两个频率。** 传感器实际转动/出帧频率用厂商工具或驱动状态确认；应用侧实际交付帧率看 `LivoxInput` 周期日志中的 `scans` 变化，或从录包中的扫描时间戳统计。当前实现会每 5 秒打印类似：

   ```text
   [INFO] Livox input packets=... imu=... scans=... rejected_scans=... packet_gaps=... buffered_imu=... waiting_scans=...
   ```

   `scans` 的变化率是交付给 SLAM 的扫描频率，`rejected_scans`、`packet_gaps` 和 `waiting_scans` 用来判断是否有丢包、缺口或积压。不要拿线程到达时间当作传感器采样时间。
3. **扫 `scan_duration_ms` 和 `point_stride`。** 每次只改一个或一组明确相关的参数，其他不动。记录：单帧点数、单帧头尾时间跨度、Point-LIO 每帧处理耗时（或日志中的耗时）、交付帧率/积压、CPU/内存、里程计漂移和跳变。
4. **看下游感知。** Point-LIO 给导航用的点云和地形输入都在同一条链路上，调参时不能只看 LIO 自己的耗时；如果帧太小导致感知点云不够，导航侧一样会变差。
5. **根据数据定参数。** 目标是处理能力跟得上、延迟稳定、不积压，同时单帧点数足以支撑下游；不要照抄一个“看起来常用”的值，也不要只看单帧点数不看帧长。

建议把结果记成下面这样，并和数据一起保存：

| 传感器实际频率 (Hz) | `scan_duration_ms` | `point_stride` | 单帧点数 | Point-LIO 单帧耗时 (ms) | 交付帧率/积压 | 漂移、抖动、下游表现 | 结论 |
| --- | ---: | ---: | ---: | ---: | --- | --- | --- |
| 实测填写 | 实测填写 | 实测填写 | 实测填写 | 实测填写 | 实测填写 | 实测填写 | 保留/放弃 |

## 2. 实验数据：录下来，才有资格离线调参

### 2.1 为什么必须留数据

调参时最容易发生的事是：当时看轨迹感觉对了，过两天想复现，参数、配置、代码版本和场景已经对不上；或者一次现场只改一个参数，没法做多组对照。**记录本文时，pure-nav 当前上位机的 `run/` 下没有看到成体系的 SLAM MCAP 实验数据**，这是目前最需要补的一环。

AI 时代，把数据留下来比过去更有价值：可以离线批量回放、自动提取指标、扫描参数组合、让 AI 帮助分析日志。但这些的前提都是**有数据**。只留下一个“感觉不错”的结论，下次只能重新猜。

### 2.2 一次实验至少保存什么

pure-nav 已有 MCAP 自动录包和分阶段性能采样，见 [`RECORDING_AND_PROFILING.md`](RECORDING_AND_PROFILING.md) 和 [`录包模块`](../../../src/common/recording/README.md)。复盘时优先使用这套格式，不要另起一套：

1. **MCAP 录包**：实车在 `config/navigation.yaml` 的 `recording` 段启用 `directory`；仿真用 `--record DIR`。录包器按运动/事件自动启停，主题包括 `/pn/state`、`/pn/command`、`/pn/event`、`/pn/goal`、路线/轨迹、地形、动态障碍、扫描、地图、IMU 和录包事件等，完整列表见录包模块说明。
2. **当次配置**：`config/navigation.yaml`、`config/pure_nav.yaml`、`config/slam/pointlio.yaml`、`config/driver/livox.yaml`、`config/driver/livox_mid360.json`，以及实际启动参数。
3. **时间和运行日志**：节点 stdout/stderr、`[INFO] Livox input ...` 周期日志、CPU/内存、PTP/时间同步状态、是否连接 WiFi、是否开启自动校时。`PURE_NAV_LOG_DIR=run/logs` 可保留各进程日志（见[Point-LIO 实机测试](../getting-started/POINTLIO_LIVE_TEST.md)）。
4. **代码版本**：`git rev-parse HEAD`、`git status`、未提交的 `git diff`。没有代码版本，回放结果无法归因。

注意现有 MCAP 里的 `/pn/scan` 是 5 Hz、最多 20000 点的调试扫描，不是全量原始雷达包。做导航/控制参数回放时通常够用；如果要复现 Point-LIO 的完整输入，需要另行保存全量点云/IMU 或使用仓库支持的离线扫描文件，不能默认现有 MCAP 足够。

### 2.3 建议的目录和录制方式

`run/` 已被 `.gitignore` 忽略，适合放录包和日志，但不会进 Git，记得拷走备份。建议一次实验一个目录：

```text
run/recordings/
└── 20261220_051234_slam_room207/
    ├── *.mcap        # MCAP 录包
    ├── config/       # 当次 yaml / json / 启动参数
    ├── logs/         # 节点日志、周期统计、系统指标
    └── README.md     # 场景、操作、现象、结论、复现方法
```

配置和代码状态的保存示例（录包本身由自动录包器写入对应目录）：

```bash
cd ~/Project/pure-nav
RUN=run/recordings/$(date +%Y%m%d_%H%M%S)_slam
mkdir -p "$RUN/config" "$RUN/logs"

cp config/navigation.yaml config/pure_nav.yaml "$RUN/config/"
cp config/driver/livox.yaml config/driver/livox_mid360.json "$RUN/config/"
cp config/slam/pointlio.yaml "$RUN/config/"
git rev-parse HEAD > "$RUN/git_head.txt"
git status --short > "$RUN/git_status.txt"
git diff > "$RUN/git_dirty.patch"
```

录制结束后用 Foxglove 打开 MCAP，确认主题、时长和消息计数正常，并检查 `recording_dropped` 是否为 0（仿真 JSON 或日志）。每个实验目录的 `README.md` 至少写清楚：

- 日期、操作人、场景/地图、是否视觉/导航满载；
- 雷达型号/固件、实际转动/出帧频率、`scan_duration_ms`、`point_stride`、SLAM 算法和参数；
- 主机时间、PTP 是否锁定、`time_type`、WiFi/NTP 状态；
- 代码 commit、是否有未提交改动、实际启动命令；
- 本次运动方式、异常现象、MCAP 时长/大小、是否可复现；
- 本次结论，以及下次应该继续从哪里开始。

### 2.4 离线回放和调参

把 MCAP 和配置拷到自己的电脑上离线分析，不要在装传感器的上位机上做全量扫描和批量回放，避免和采集抢 I/O 和 CPU。回放前先确认代码版本和配置与录制时一致；每次只改一个变量，用同一段数据比较同一组指标。AI 可以帮忙批量解析日志、整理录包指标、枚举参数，但评估必须以真实回放为准，不能把“现场感觉”当成结论。

离线仿真回放和录包触发规则见 [`RECORDING_AND_PROFILING.md`](RECORDING_AND_PROFILING.md)；如果要用 `config/navigation.yaml` 的 `scans` 离线扫描输入重跑 LIO，先确认扫描文件格式和所需的 IMU 数据，具体入口见[参数目录](CONFIGURATION.md)。

## 3. 雷达/上位机时间同步：PTP

### 3.1 为什么必须同步

雷达和上位机时间不同步时，采集过程中会出现雷达时间戳调变：帧间隔忽大忽小、时间回退或大跳，点时间戳和 IMU 对不上。Point-LIO 依赖雷达与 IMU 的时间配准以及帧内运动补偿，时间基准一乱，后面再怎么调滤波参数都无法保证结果。出现这类现象时，应先查时间源，而不是先怀疑 LIO 算法。

pure-nav 目前的 Livox 输入已经做了两件重要的事，见 `src/navigation/nav_common/runtime/livox_input.cpp`：

- 两路设备时间共用一个映射到主机单调时钟的固定偏移，保留设备时间差，不按各自到达时间打戳；
- 检测设备/`time_type` 变化和点云、IMU 时钟回退，异常时明确报错并要求重启，而不是继续使用不连续的惯性历史。

这些机制避免了“用到达时间凑时间戳”的问题，但**不等于传感器与上位机的绝对时钟同步**。如果还要接网口相机、多个传感器，或者需要绝对时间对齐，仍然要用 PTP 把设备统一到同一时基。

### 3.2 推荐做法

- 雷达和上位机做 PTP 同步。雷达在传感器内部打时间戳，PTP 把传感器时钟校准到上位机时间；这样驱动和算法不需要用“数据到达上位机的时间”去近似采样时刻，网络和接收延迟也不影响时间戳。
- 对网口相机同样适用：用相机内部时间戳配合 PTP，比按上位机收到图像的时间估计曝光时刻更可靠。视觉和激光雷达一起使用时，统一到同一时间基准尤其重要。
- 验收时检查雷达原始包或驱动状态里的 `time_type`：按 Livox SDK 的定义，`0` 为无同步，`1` 为 gPTP/PTP，`2` 为 GPS。实际使用 PTP 时，期望看到稳定的 `time_type=1`；如果日志出现 `Livox device/time_type changed; restart SLAM`，先查时间源。

另外，PTP 只解决“传感器和上位机是否使用同一个时钟”。pure-nav 的 `config/slam/pointlio.yaml` 里没有独立的 `time_diff_lidar_to_imu` 参数；如果需要标定雷达与 IMU 的固定时间差，仍要按当前传感器和驱动的实际约定处理，不要把 PTP 当成外参/安装标定的替代品。

### 3.3 上线前检查

1. **主机时间先设对。** 开机先看 `date`/`timedatectl`；如果主机自己的系统时间就是错的，雷达 PTP 同步后也会跟着错。
2. **配置 PTP。** Linux 上位机侧通常使用 `linuxptp` 的 `ptp4l` + `phc2sys`（或对应的系统服务）；按当前雷达/相机的 PTP 角色配置主机为 master 或 slave，并确认网卡支持硬件时间戳。**记录本文时，pure-nav 这台上位机上还没有安装 `ptp4l`/`phc2sys`**，说明 PTP 不能只停留在口头约定，需要先安装、配置并验证。
3. **只保留一个时间权威。** PTP 运行期间，关闭 WiFi 和 NTP/chrony 等自动校时（见第 4 节），避免主机时钟被另一路时间源改动。
4. **PTP 先锁定，再开始采集/SLAM。** 确认锁定后记录主机时间、PTP 状态和雷达 `time_type`；启动 `bin/pure_nav` 前先看 `--check-config` 和驱动/导航日志。
5. **回放时检查时间连续性。** 相邻帧时间间隔是否稳定，有没有回退或大跳。日志里出现 `Livox point clock regressed/duplicated`、`IMU clock regressed/duplicated` 或 `device/time_type changed` 时，先查时间源，不要先改 LIO 参数。

为什么 WiFi/NTP 会影响已经做了时间映射的 pure-nav？因为 pure-nav 的固定偏移映射依赖设备时间本身连续。如果雷达通过 PTP 跟随主机墙钟，而主机墙钟又在运行中被 NTP 校正，雷达内部时间戳会跟着跳，固定偏移映射就会看到时间跳变，轻则数据出现缺口，重则触发时钟回退/切换错误，SLAM 结果直接不可用。

## 4. 网页端调试与赛场 WiFi/NTP 风险

### 4.1 网页端调试

pure-nav 的导航与自瞄都有浏览器调试工作台，启动 `bin/pure_nav` 后访问 `http://<主机IP>:8080`（导航）和 `http://<主机IP>:8081`（自瞄），参数页面在对应端口的 `/parameters`；监听地址和端口在 `config/ui.yaml`。完整说明见 [`src/ui/README.md`](../../../src/ui/README.md)。

调试阶段很推荐使用：看实时快照、目标、轨迹、地形和参数，比在终端里反复改配置和重启快很多。使用前注意：

- 默认 `config/ui.yaml` 面向可信局域网，无登录；不要把端口暴露到不可信网络。
- Web 是调试快照和参数界面，不等于全量原始传感器流；需要高频原始数据时用 MCAP/离线分析。
- 修改共享配置后注意默认 `web_goals` 和 `motion` 的组合，避免在遥控建图时误发目标。

### 4.2 为什么上赛场要禁 WiFi

上位机连上可访问 NTP 的网络（例如 WiFi）后，系统里的 NTP 客户端会联网校准主机时间。如果雷达正在通过 PTP 跟主机对时：

1. 雷达已经同步到主机当时的时间（可能是一个不正确的本地时间）；
2. WiFi 连上后，NTP 把主机时间校正到另一个时间；
3. PTP 再把雷达内部时间戳跟着拉到新的主机时间；
4. 采集中雷达时间戳出现很大跳变，SLAM 内部的时间顺序和帧间隔被破坏，定位容易直接发散，或者触发 pure-nav 的时钟回退/切换错误。

所以比赛和正式采集时不要依赖“连着 WiFi 自动校时”。正确顺序是：**先确认主机时间正确 → 关闭 WiFi 和自动 NTP → 再让雷达 PTP 同步 → 开始采集**。

记录本文时，在这台上位机上检查到：WiFi 已连接，`systemd-timesyncd` 处于 `enabled` 且 `active`，`timedatectl` 显示 NTP 已启用、系统时间已同步。这正是会触发自动校时的配置，不能一边保持它，一边把主机时间当作 PTP 的稳定基准。

### 4.3 现场操作注意

- 关闭 WiFi 前确认自己不是通过 WiFi SSH 登录；优先用有线网口或本地终端，避免把自己断开。用网页端调试时也要准备有线/本地显示等替代链路。
- 常见检查/操作（按实际系统选择）：

  ```bash
  timedatectl
  systemctl is-active systemd-timesyncd chrony ntp
  nmcli radio wifi off          # 或 sudo rfkill block wifi
  sudo timedatectl set-ntp false  # 先确认主机时间正确；按实际 NTP 服务确认已停
  ```

  对 `ntp`/`chrony` 服务，必要时用 `systemctl disable --now <service>`。操作后再次用 `timedatectl` 和 `systemctl is-active` 确认。
- 关闭的不是“连网工具”本身，而是**会自动改主机时钟的服务**。如果确实需要裁判系统等绝对时间，请在场外先统一好时间基准并记录，采集过程中不要让主机时钟自动校正。
- 如果之后重新启用 WiFi，要重新走一遍时间检查流程，不要以为上次关过就一直有效。

## 5. 一次 SLAM 实验的最小检查清单

- [ ] 主机时间已核对；WiFi 已断；NTP/chrony/timesyncd 不会在运行中触发
- [ ] PTP 已配置并锁定（或明确记录本次不使用 PTP）；雷达 `time_type` 稳定，传感器时间戳连续
- [ ] `input.scan_duration_ms` 与 `input.point_stride` 已记录，本次参数有之前的实测依据
- [ ] MCAP 录制已开启，配置、代码版本、日志同步保存
- [ ] 记录起止时间、场景和现象；结束后用 Foxglove/日志校验，并把 MCAP 和配置拷贝到本地

## 6. 记录本文时 pure-nav 上位机的现状（2026-12-20）

- 当前上位机为 Ubuntu 22.04；pure-nav 当前工作分支为 `codex/vision-replay`（有与本记录无关的本地改动）。
- `run/` 下没有找到成体系的 SLAM `.mcap` 实验数据。
- 主机 WiFi 已连接；`systemd-timesyncd` 为 `enabled` 且 `active`，`timedatectl` 显示 NTP 已启用、系统时间已同步。
- 未安装 `ptp4l`/`phc2sys`（未安装 `linuxptp`），PTP 尚未配置。

以上几项正好对应后面的待办：先把 PTP 和时间基准固定下来，把 WiFi/NTP 禁止自动校时的配置固化，再开始攒可回放的实验数据。建议在完成这些之前，不要依赖长时间 SLAM 采集结果下结论。

## 7. 持续维护：把新的 bug 和心得补进来

这份文档是活文档，不是一次性的总结。后续同学调 SLAM、雷达、时间同步、录包或导航参数时，遇到 bug、找到根因、形成新的调参结论，都要把可复用的部分补到这里；不要只留在聊天记录、提交信息或脑子里。

**给 AI 代理：** 在完成 SLAM/雷达/时间同步相关的排查或修复后，应主动把新的现象、排查路径、根因、修复方式和验证数据追加到本文；如果结论尚未验证，明确标注“待验证”，不要写成定论。追加前先搜索本文是否已有同类条目，有则补充或合并，避免重复。

每条新增记录至少包含：

- 日期和触发条件（场景、传感器、代码分支/commit）；
- 现象（时间戳跳变、漂移、积压、丢帧等）和可复现方式；
- 排查路径（是怎么一步步缩小范围的，而不是只写最后结论）；
- 根因、修复或参数变化；
- 验证数据和证据位置（MCAP、日志、指标、命令输出）；
- 还没解决的问题。

如果产生了新的实验数据，按第 2 节保存到 `run/recordings/`，在条目里留索引，不要把大包提交到 Git。修改本文后运行 `python3 scripts/buildDocs.py` 重新生成文档门户，再用 `python3 scripts/buildDocs.py --check` 检查是否过期。

### 新增条目模板

```markdown
### YYYY-MM-DD 标题

- 场景 / 版本：
- 现象：
- 排查路径：
- 根因：
- 修复或参数：
- 验证证据：
- 遗留问题：
```


### 2026-12-26 GPU 雷达动态步兵 E2 实验与 C_ego 近距回波定位

- 场景 / 版本：pure-nav `main` `42f8cbb`（未提交工作区）；Gazebo Sim 8 + GPU MID360（`render_sensors: true`、`lidar_link: front_mid360`），自车 `mujoco_sentry_robot.sdf`，动态目标真实 `pb2025_infantry_robot.sdf`（去除传感器、保留完整几何，`ScenarioControl` 物理速度闭环，禁止逐帧 teleport）；实验产物见 `run/experiments/e2_dynamic_obstacle_20261226/`。
- 现象：原 `run/rmuc_20261226` 的 20 Hz GPU 原始扫描中 `C_ego_c` 有 65 帧 0.1–1.0 m 近距回波（峰值 441），`C_ego_g` 始终为 0；E2 动态障碍实验需确认 GPU 雷达确实命中移动步兵并比较 L0/C0/C1/R0/R1/R2 六组确认模式。
- 排查路径：先对比 `C_ego_c/g.sdf` 发现唯一差异是 `front_mid360` 父坐标系分别为 `chassis` 与 `gimbal_yaw`；核对 `visibility_mask=4294967293`（`0xfffffffd`，清除 bit 1）与自车 22 个 `visibility_flags=2` visual 的按位与为 0（自车正确隐藏），目标/场地 flags=1 可见；把 `gimbal_yaw` 相对 chassis 的 0.055 m z 偏移折算后两安装挂载高度均为 0.17505 m；最后用相同场景重新 GPU 采集 15 s，把近距回波投回世界系与 `models.csv` 蓝车包围盒比对，发现近距点位于横穿蓝车朝向自车一侧表面、到自车中心 XY 最小 0.956 m（非自车几何），且近距时段 9.8–14.0 s 正好是蓝车贴近自车而非 0–4 s 自旋段。
- 根因：雷达相对底盘中心有 0.202 m XY 偏置。`C_ego_g` 的雷达在 `gimbal_yaw` 上由云台稳向保持世界 yaw≈0.10 rad；`C_ego_c` 随底盘旋转到 yaw≈1.62 rad，使雷达世界位置相对蓝车横穿路径偏移约 0.28 m，雷达到蓝车包围盒表面最小距离从 1.105 m（>1 m）变为 0.838 m（<1 m），恰好跨过 0.1–1.0 m 统计阈值。不是 `visibility_mask`/`visibility_flags` 或挂载高度 bug，无需修改掩码配置。
- 修复或参数：E2 默认将 `config/perception/dynamic_tracker.yaml` 的 `confirmation` 设为 `window`（R0），`static_support.enabled=false`，`min_cluster_points: 6`，`config/navigation.yaml` 通过 `dynamic_tracker_file: perception/dynamic_tracker.yaml` 引用；旧内联 `dynamic_tracker` 配置缺省仍回退 `current` 保持兼容。GPU 扫描采集按 `source_sequence` 去重，离线同源重放 L0/C0/C1/R0/R1/R2。默认切换 window 后，既有 `gazebosim_navigation_recording` 回归在 rmul_2026 CPU 静态扫描中发现 3–4 点墙面边缘离散小簇被 R0/R2 两帧确认（C0 四帧未确认）；E2 动态步兵目标聚类最少 10 点（中位数 22–27），故新增 6 点聚类质量门限，重放同一 rmul 静态采集后 L0/C0/R0/R2 均 0 输出、回归通过。
- 验证证据：`run/experiments/e2_dynamic_obstacle_20261226/` 下 `report.md`、`metrics.json`、`comparison.csv`、`e2c_diagnosis.json`；B1/B2/B3 评分窗 GPU 命中目标 125/125、125/125、150/150；A2/A3/A4 六算法静态 `FPR_frame=0.0000`、误检唯一 ID=0（A4 静止 RoboMaster GPU 命中 100/100 帧仍无误检）；R0/R2/C0 汇总 Recall 0.9734（L0 0.9787），R0 B1/B2 延迟 0.4 s、B3 0.6 s，P50/P95 耗时 0.061/0.075 ms；MDetector 组合 C1/R1 Recall 仅 0.378/0.404 且耗时 5–12 ms，未选默认。
- 遗留问题：受控夹具中 L0 两帧确认的静态 FPR 亦为 0%，未复现足以越过 0.15 m/s 的静态质心漂移；R0 的静态鲁棒性目前由 `test_dynamic_tracker` 抖动/静态体素单测与 rmul_2026 静态扫描 6 点聚类门限覆盖。MDetector 在稀疏装甲点云下召回偏低，如需启用需单独做参数标定，不能直接替换默认聚类跟踪。

### 2026-12-26 电控 v5 反馈闭环与底盘/云台雷达真实 Point-LIO 对比（E4）

- 场景 / 版本：pure-nav 工作区基于 `0e58a39`（未提交 E4 实现）；Gazebo Sim 8 + `simulation_robot`，`front_mid360` 分别刚体挂载在 `chassis` 与 `gimbal_yaw`；统一 `SimMcu` 生成 243B v5 上行帧与 77B 下行解码，反馈链路为 `SimMcu -> SentryFrameParser -> decodeFeedback -> VehicleFrameState -> VehicleAdapter::trackingFromBase -> applyTrackingFromBase`；实验产物在 `run/experiments/vehicle_frames_20261226/`（84 组 run，`manifest.json` / `metrics.json` / `report.md` / `raw/` / `scenes/`）。
- 现象：需要验证纯运动学、真实 Point-LIO、MCU 故障注入、运行时静态安全切换和当前双板固件断点在仿真中是否与设计一致；重点风险是大 Yaw 连续多圈/零位误差、反馈延迟/丢帧/断流、云台安装的坐标耦合以及旧固件 `0x11F` 缺标志、`big_yaw_coordinate_*` 未赋值与 `-vw/300`、`mm/s` 量纲断点。
- 排查路径：先以 1000 组随机关节状态、h=1e-5 s 数值中心差分核对 `VehicleFrameState` 多关节刚体相对运动学（平移/角速度误差均 <1e-5）；再用 `imu_fixture` 把 Gazebo `front_mid360` 世界刚体真值经 243B 上行帧/双板运动学与 `applyTrackingFromBase` 还原底盘，验证 0/直线/2/4 rad/s/平移+自旋/云台扫动/6.876° 坡面；随后用真实 `makeFactoryFor("pointlio")` 输入雷达局部系原始扫描（CPU SDF 射线、32×360、stride=3、100 ms、0.01 m 距离噪声、3 种子）与同刚体 `front_mid360_imu` 1 kHz 样本，按初始 IMU 位姿固定对齐世界系；最后逐项注入 20/50 ms 延迟、5/20% 丢帧、1° 大 Yaw 零位误差和 1.0 s 断流，以及运行时切换与 `firmware_snapshot` 画像。
- 根因/实现结论：
  - `decodeFeedback` 统一执行 `q = s(q_raw - q0)`、`qdot = s qdot_raw` 并只接受 `s=±1`，大 Yaw 保持连续多圈；`mark` 仅用于模 256 丢帧统计，不作为采样时间；全零/非法底盘 IMU 清除 `kChassisImuValid` 且不伪造单位四元数。
  - 底盘固连构型的 `T_IB` 是标定常量，定位不依赖关节反馈；但下行速度变换仍依赖实时大 Yaw 角，因此 `VehicleAdapter::fillChassisCommand` 对 `monitor_only`、新鲜度和 `|theta_dot|(age+sigma_t) <= epsilon_theta` 做门控，E4 注入断流时仿真程序在同一周期强制将诊断包清零，实际反馈超时和制动时间待验证。
  - 云台安装直接依赖大 Yaw 关节反馈与时间同步；延迟 20 ms 引入约 2.85° 瞬时姿态误差且触发角度误差预算拒绝命令，延迟 50 ms 超过 `max_age=30 ms` 后定位失效；1° 零位误差直接进入底盘航向；5/20% 丢帧造成插值/陈旧反馈角度误差。切换状态机要求平移 <0.02 m/s、角速度 <0.05 rad/s 连续静止 ≥0.5 s，切换后 session 从 1 递增到 2 并重置反馈历史与 LIO。
  - 当前固件 `firmware_snapshot` 复现：Board 1 `0x11F` 缺 `AutoAimFlag`/`Total_Or_Partial_Flag`（全自动分支不可达），Board 2 回退分支把线速度按 `mm/s` 缩放（实测 1/1000）且 yaw 除以 300（实测 1/300）；`si_contract` 下同命令正常驱动 0.4055 m，`firmware_snapshot` 下仅 0.00044 m。
- 验证证据（`metrics.json` / `report.md`）：E4-Kin 14 组位置最大误差 ≤1e-13 m、姿态最大误差 0°、跟踪率 100%（坡面最大倾角 6.876°）；E4-LIO 3 种子汇总：直线两挂载 ATE 0.0126 m，2 rad/s 自旋云台 0.0029 m vs 底盘 0.0120 m，4 rad/s 云台 0.0028 m vs 底盘 0.0125 m，RMUC 2027 绕行云台 0.0044 m vs 底盘 0.0075 m，LIO 有效率约 0.95–0.975，IMU 饱和率 <0.5%；扫描时间戳提前 10/20 ms 时底盘 ATE 增至 0.0246/0.0322 m、云台航向 RMSE 增至 2.27°/4.55°；E4-Fault 底盘定位在所有延迟/丢帧/1°零偏/断流下误差 0，云台在延迟 50 ms 与断流一半时长后失效，两者断流注入到诊断包清零均为 0 周期（见下文复核）；E4-Switch 4 组均在连续静止 0.500 s 后完成 `1→2` 会话重建，运动中完成标志为 false，重置后 LIO 0.16 s 恢复跟踪（位置 RMSE 0.0030 m）。
- 修复或参数：新增 `config/vehicle_frames.yaml`（实车默认 `monitor_only: true`），`prepareGuganavSimulation.py --lidar-mount chassis|gimbal` 生成与 SDF 一致的 `vehicle_frames.yaml`；`--localization truth|imu_fixture|lio`、`--mount-log` 与故障注入参数接入 `sim_navigation`；Point-LIO 仅使用 `front_mid360_imu`，不使用 `chassis_imu`，原始扫描保持雷达局部系。
- 遗留问题：本次 Gazebo CPU 回退雷达为瞬时扫描（`scan_instantaneous=true`、`scan_subscan_bias_s=0`、逐点 `offset_ns=0`），不含真实 MID360 100 ms 滚动子扫描畸变；结果主要揭示运动学、配准与电控/时间同步影响，后续需用 GPU/真实 MID360 带逐点时间偏置数据复核小陀螺下滚动畸变。实车 `vehicle_frames.yaml` 仍为占位外参且 `monitor_only: true`，Board 1/2 标志与量纲断点修复前禁止下发速度命令。

#### E4 复核（2026-12-26，`main` / `ed86309`）定位跟踪、目标导航与断流制动

- **现象与复现**：在 E4 的 `scenes/chassis/rmul/rmul.yaml` 以 `--goal -3.8 3.5 --planner grid_esdf_ego --controller mpc --duration 8 --fast` 运行，从 (-4.8, 3.5) 出发。只改变 `--localization truth|lio`，不指定运动脚本。真值组 2.6 s 到达，局部规划调用 26 次，终点误差 0.0963 m。LIO 组 400 个周期中 397 个 `tracking_valid=true`，局部规划调用和有效导航指令均为 0，位移 0 m。复现命令、配置、快照与日志见本机 `run/recordings/20261226_1942_sim_goal/`。
- **排查路径与原因**：先比较 `tracking_valid`、`local_calls`、`valid_commands` 和真值位移。再查 `src/app/sim_navigation.cpp`，非真值定位会把默认 `ego_pattern=none` 改为零速直行。脚本分支调用 `setVelocity` 后步进并 `continue`，跳过恢复、规划和控制。非真值模式未开采集时也跳过地形更新。E4 的 `raw/*/*/*.stdout.log` 共 84 份均为 `local_calls=0`，其中 `rmuc_route` 是 2 s 圆弧脚本。上述 ATE 评价给定运动下的定位，不能推断自主到达率。
- **断流证据**：逐帧核对 E4 的 `raw/fault/*/*disconnect*.jsonl`。四组在 1.00 s 注入断流时反馈年龄仍为 0 ms，仿真入口在 `fillChassisCommand` 之后根据 `mcu_disconnected` 强制清零。四组均为 `drive_from_mcu=false`，从 1.00 到 1.98 s 真值平面位移仍约 0.489 m，末帧角速度约 2.49 rad/s。该运动由脚本维持，无法由此推断真实底盘断流后的行为。
- **待验证**：本次只复核，未改运行逻辑。将定位源与运动脚本分开后，用同目标验证有规划、有控制且真值到达。断流试验应仅中断上行反馈，让被测链路自行判断超时，并用解码命令驱动物理模型，分别记录最后反馈、命令清零、实际停稳时间与制动距离。

### 2026-12-26 双车型赛场的雷达挂载、点云坐标与渲染视觉

- **现象与定位**　分别核对 SDF 固定关节、`vehicle_frames.yaml` 和第一人称图像。旧生成器会将两台车的雷达都挂到底盘，且大 Yaw 模型缺少独立的相机光学坐标变换。渲染相机沿 +X 看，光学系沿 +Z 看。关节相对位姿解析和相机轴向不一致会使画面、跟踪角和安装参数互相矛盾。重复图像周期若沿用相对角指令，底盘转动还会把目标带出视野。
- **修复**　赛场按车型将 BUAA 的 MID360 固连到 chassis，将另一台车的 MID360 固连到大 Yaw，俯仰不改变雷达挂载。两车 camera_from_optical 四元数 xyzw 均为 (-0.5, 0.5, -0.5, 0.5)。重复帧或暂无解时保持最近的世界系朝向。逐面检查四块装甲，只对原有 DAE 灯条设置红蓝材质，删除叠加灯条。
- **地图**　先看轴向和范围。旧 RMUL 点云的高度变化在第二轴，包围盒约为 (0,0,0) 到 (12.6,0.52,8.6)，无法直接叠到世界系 PGM。新入口按场地静态 STL 和 link 平移生成 `rmul_2026_world.pcd`，共 557700 点。与 0.05 m 栅格比对 XY 边界，容差两格，并检查起点、目标位于自由区。该检查不验证逐像素配准。点云和栅格不包含活动目标或可选限高门。
- **联合验证**　按[快速上手](../getting-started/SIMULATION_QUICK_START.md)录制 11 s，随机种子 27。检查本机 `run/arena/{chassis_final,gimbal_final}/` 的 `navigation.log`、`vision.jsonl` 与双视角视频。BUAA 和大 Yaw 车分别在 5.2、7.0 s 首次到达，结束时距目标 0.0633、0.0851 m。去掉 duplicate 后，分别有 235/264、209/264 帧至少检出一块蓝色装甲。缺少逐帧真值标注，这个统计只描述有检出的帧数。三台蓝车分别移动约 4.44、3.21、3.89 m。前哨站与能量机关反馈平均角速度分别为 2.513 和 1.047 rad/s。
- **限高对照**　0.64 m 测试门下，底盘车和未低头的大 Yaw 车均在起点无可行路径。开启 duck 并确认俯仰反馈在 0.42 ± 0.025 rad 后，采用 0.40 m 低姿态包络，仍保留 0.10 m 安全余量。单车录像组 `run/arena/duck_final/` 在 8.2 s 到达，结束误差 0.0856 m。净高和包络均为仿真参数，未测量实车。以上导航使用真值位姿和地形，未验证 LIO 闭环。
- **运行环境**　MuJoCo 3.6.0 读取 STL 报错时检查对应 wheel 的 STL 解码插件是否随 SDK 安装并加载。修复后两种底盘的运动学导航均在 6.8 s 到达。无桌面的 Gazebo 进程如报 Qt xcb 连接失败，检查 DISPLAY、WAYLAND_DISPLAY 或指定 `--no-gui`。无窗口录像仍需可用的 EGL 渲染。

### 2026-12-27 MuJoCo 哨兵在限高通道与横向起步时的定位和录包

**场景与范围**　代码 `5907bfc`，MuJoCo 4.1.1，Point-LIO 输入模型。场地固定，已知出生位姿，雷达和 IMU 同址装在大 yaw 上。模拟 500 Hz IMU、10 Hz 瞬时扫描（360 × 12 束），控制周期 20 ms。所有比较均为本地仿真单次结果。实车雷达配置、驱动时钟、PTP 和导航参数均未改动。

**现象与排查**　先用 `--truth` 对照排除规划和折臂问题，再让 Point-LIO 的平面位置参与跟踪。相同的五点路线能到达，但在线建图时最大平面误差为 0.142459 m。缩小体素和索引后为 0.104024 m。用场地射线先验、归一化射线后为 0.040599 m。随后从出生点分别点选八个目标，在 (7, 1)、(10, −5.9)、(−10, −6.4) 三条路线出现定位漂移或导航中断。仅看巡航录像会漏掉这类起步方向相关的失败。

**定位原因与处理**　已知初始位姿、无人工偏置的理想 IMU 仍沿用实机配置中 1.0 的初始协方差，起步时对早期匹配误差过于敏感。固定先验和观测方差 0.01，仅把初始协方差降到 0.001 后八条路线都到达。比较四组参数后，在 [Odometry](../../../src/simulation/sentry/odometry.cpp) 实例内设初始协方差和观测方差各 0.001、体素 0.10 m、索引分辨率 0.25 m、雷达到 IMU 外参为单位变换。先验来自场内 98 个固定采样点。帧间用模拟底盘速度积分，位置修正超过 1.5 个栅格（0.12 m）时制动，避免只依据跟踪标志继续行驶。此阈值和协方差仅用于这套训练场。

**时序与录包**　MuJoCo 的 implicitfast 步保留本次积分使用的传感器值，[LioSlam::advance](../../../src/navigation/nav_common/slam/lio_product.cpp) 用右端样本传播刚结束的区间。实验中将中间样本改按左端标时且用周期末 `mj_forward` 重算的读数补齐右端，会把受力切换附近的输入配错区间，48 s 仅完成 2 个点，峰值误差 4.43721 m。恢复每步零阶保持并以步末标时后恢复通行。另查 MCAP 发现 43 s 包内有 429 个重复 IMU 时间戳，首帧点云早于对应状态 100 ms。原因是定位输入包含相邻帧公共边界，扫描头时间为帧起点，但调试点云不携带点内偏移。写出时只保留一次公共样本，按帧末瞬时测距时间记录扫描，不改变估计器输入。

**验证与复现**　按[哨兵仿真快速上手](../getting-started/SIMULATION_QUICK_START.md)构建后运行以下命令。

```bash
ctest --test-dir build -R '^sentry_(course|recording)$' -V
out=$(mktemp -d)
./bin/pure_nav_sentry --video "$out/sentry.mp4" --seconds 43 --record "$out/bag"
```

- 五点巡航在 41.22 s 完成，412 次定位，累计 59.1368 m，峰值平面误差 0.0288232 m，终点偏差 0.0506204 m。通过两根横梁，障碍接触为 0。带本地 CAD 的全车最小净空采样值 0.028025 m。八个独立目标均到达，最大平面误差 0.0374958 m。
- 本机证据目录为 `run/recordings/20261227_sentry/`。版本及参数在 `config/`。对照见 `logs/testfeedback.log`、`testfine.log`、`test_endpoint.log`、`testsynced.log`、`targets_lio.log`、`tune_*_extra.log`。修复后见 `logs/test_control.log`、`targets_final.log`、`course.log` 和 `sentry-course.mp4`。录包对比见 `logs/mcap_before.log`、`logs/mcap_final.log` 和 `bag/*.mcap`。最终 43 s 调试包含 21,501 个间隔 2 ms 的 IMU 样本、430 个状态和 215 帧扫描，首帧与首状态同在 0.1 s。
- 限制包括已知静态场地、理想传感器、简化接触和真实速度反馈。调试包的扫描为 5 Hz，无法无损重放 10 Hz 输入。以上数据不能证明实车同步、定位精度或实际折臂净空。

### 2026-12-27 FAST-LIO2 学习版的半角与稀疏更新

- 环境为 pure-nav 的 `main` 分支，参考 FAST_LIO `7cc4175`，学习版见 `60a5f41` 和 `f2d054c`。以下证据来自合成数值测试，未接入车辆。
- 静止预测能通过，但仅给姿态误差 X 轴单位方差、绕 Z 轴转 0.5 rad 后，Y 轴方差仍为 0。按右扰动基底变换，应为 sin²(0.5)，约 0.229849。检查 `predict` 的旋转、球面分支和 `S2_Mx`，发现三处把整数除法 `1/2` 的结果转成浮点数，导致指数映射的半角比例为零。学习版改为 0.5。注意此处检查的是协方差基底，不能据此断言名义姿态没转。
- 另用 `USE_sparse` 实例化点面更新，原分支引用未声明的 `K_`、`P_inv` 和 `HTH`。改由两种存储格式共用 12×12 正规矩阵和增益计算。
- 复现代码见 [filter_test.cpp](../../../src/navigation/slam/fastlio/test/filter_test.cpp)。加载 ROS Humble 环境，运行 `bash scripts/autoBuild.sh project --tests`，再执行 `ctest --test-dir build -R '^fastlio_(filter|sparse)$' -V`。两种构建的 Y 轴方差均为 0.229849。扰动 (0.2, −0.1)、中心差分步长 1e−6 时，球面雅可比差值范数从 2.18879 降为 1.1321e−10。1 行与 32 行合成观测的后验均通过检查。未验证实车轨迹影响。


### 2026-12-27 FAST-LIO2 逐点时间、杆臂与点面更新的离线验证

- 排查时先看预处理后的 `curvature`（毫秒）、帧首末时间和 IMU 时间（秒），再看 `Pose6D.offset_time`（相对帧首的秒数）。抽稀会丢掉尾点，按线提取特征也会改变点序，因此能取得原始帧末就显式传入，否则取保留点的最大偏移。跨帧右侧 IMU 只借用作插值，避免下一帧少一个样本。
- 原版 `FAST_LIO/src/preprocess.cpp` 构造函数连续赋值两次 `disA`，而判面使用 `disA * range + disB`。学习版显式采用 `0.01 * range + 0.1` 米，合成直线能提取面点。截距是依照原注释作出的推定，未用实车标定。
- `fastlio_pipeline` 用 0.3 米杆臂、0.1 秒内按区间中点角速度 1 rad/s 积分的三点扫描，帧末最大坐标误差为 2.69×10⁻⁹ 米。将 2 米高的合成平面抬高 4 厘米，关闭外参估计后 121 个匹配给出位置 z 为 −0.0399995 米。无重叠帧仅保留预测。这些数值只验证合成输入下的坐标、符号与时间处理，不能用于判断实车同步精度或定位精度。

### 2026-12-27 M-Detector 赛场标定、混合融合、分层日志与本地/Web RViz 调试升级

- 场景 / 版本：pure-nav `main`（基于 `0c90fd0`）；覆盖 `M-detector`、`DynamicPipeline`、`pure::common::log`、`src/app/*` 及 `src/ui/{web,visual}`。
- 现象：1）原 `m_detector.yaml` 沿用 KITTI 室外参数，在 RoboMaster 室内低矮目标上召回偏低（0.378–0.404）且 P95 耗时 3.2–12 ms，导致默认未启用；2）仿真运行期无模块执行结果日志且默认不落盘全量日志；3）Web/本地调试端缺乏动态障碍、M-Detector 前景点与真三维选点能力。
- 排查路径与根因：检查 `DynObjFilter.cpp` 与 `m_detector.yaml` 发现深度图窗口过长（`depth_map_dur=0.4s`、`occluded_map_thr1=3` 需 >1.2s 预热）、深度门限 0.5m 过大且单帧未复用稀疏复位导致耗时高；此外纯 `kMDetector` 串联 `DynamicTracker` 双重门控，单帧漏检会造成航迹断裂。
- 修复或参数：
  - 标定 `config/perception/m_detector.yaml` 并优化 `DynObjFilter` 稀疏复位；
  - 在 `DynamicPipeline` 新增 `MotionSegmentationMode::kHybrid`（`algorithms.dynamic_obstacles: hybrid`），用 M-Detector 前景加速目标确认同时由全扫描维持航迹连续性，并暴露 `lastMovingPoints()`；
  - 升级 `pure::common::log::configureForApp()` 与 `recentRecords()`，终端仅显示带 `[模块]` 标签的 `INFO+` 执行结果，全量 `DEBUG` 日志自动落盘到 `run/logs/<process>-<ts>-<pid>.log`（含 `-latest.log`）；
  - 重构全部 `src/app/*.cpp` 将精简 `main()` 置于文件顶部，参数与 CLI 覆盖解析移至 `main()` 后或 `app_common/`；
  - 新增 Qt5 + OpenGL 本地 RViz 视图 `bin/pure_nav_rviz` 并升级 Web 端为真三维透视 WebGL RViz 工作台。
- 验证证据：`test_m_detector` 静态夹具 P95 从 3.19–3.23 ms 降至 0.78–0.80 ms，0.30 m 遮挡检出通过；`test_dynamic_pipeline` 覆盖 `kNone`/`kMDetector`/`kHybrid` 与单帧漏检保持；`test_log`、`test_ui_snapshot`、`ui_web`、`ui_web_client` 及全项目构建 `bash scripts/autoBuild.sh project --tests` 验证。
- 遗留问题：本次 M-Detector 标定与 `kHybrid` 融合基于室内夹具与单元测试验证，实车 MID360 真实动态对抗场景下的召回/误报待后续录制实车 MCAP 后复核。

### 2026-12-27 仿真 Mid-360 雷达改为非重复扫描（GPU / CPU / MuJoCo 统一接入）

- 场景 / 版本：pure-nav `main`（基于 `e71c757`）；覆盖 `src/simulation/common/mid360_scan_pattern.{hpp,cpp}`、`lidar_projection.{hpp,cpp}`、`gazebo_sim.cpp`、`mujoco.cpp`、`scripts/simulation/arena.py`。
- 现象：原 Gazebo/MuJoCo 仿真 Mid-360 采用规则等间隔水平机械扫描环（GPU `1875×32`/`900×32`、CPU `16×360`/`32×360`），每帧重复相同俯仰层，与真实 Livox Mid-360 非重复花瓣/螺旋扫描特性不符。
- 排查路径与根因：Gazebo Sim 8 原生 `gpu_lidar` 输出的是固定角网格 `gz::msgs::LaserScan`；此前 `projectLidarScan()`、`GazeboSim::rawScan()` 及 CPU/MuJoCo 射线后端均直接按行列规则展开，缺少跨帧连续推进的双频不可通约棱镜扫描模型。
- 修复或参数：
  - 新增 `Mid360ScanConfig` 与 `sampleMid360Ray()`（水平 360°、俯仰 `[-7°, +52°]`，方位 373.29 Hz、俯仰 289.17 Hz、棱镜进动 19.73 Hz），按全局仿真时间连续推进相位，单帧 0.1 s 形成连续花瓣扫描线并携带逐点 `offset_ns`，多帧互补加密（1°×1° 视场覆盖率：0.1 s 约 45%、0.5 s 约 96%、1.0 s 达 99.8%）。
  - 在 `SimulationConfig` 中新增 `lidar_scan_pattern`（默认 `non_repetitive`，可配置回退 `repetitive`）。
  - GPU 路径在 `projectLidarScanNonRepetitive()` / `extractRawLidarScanNonRepetitive()` 中对球面深度图做保边 `1/r` 双线性插值（深度跳变处退回最近有效栅格，杜绝前景-背景飞点），并将 `arena.py` 交互深度图调整为 `450×64`（总 GPU 射线数不变、纵向分辨率提升 2 倍至 0.92°）；CPU 回退和 MuJoCo 后端直接沿非重复射线方向求交。
- 验证证据：`simulation_lidar_projection`（验证视场边界、0.1 s→1.0 s 非重复覆盖率及 2 m/10 m 台阶零飞点）、`gazebosim_contracts`、`mujoco_contracts`、`gazebosim_navigation_arrival`、`guganav_asset_scenarios` 全部通过；实测 GPU Ogre2 渲染测试 `bin/test/test_gazebo_sensors` 通过。
- 遗留问题：Gazebo 单帧 GPU 球面深度图仍属于瞬时快照（`instantaneous_scan=true`），尚未模拟真实 Mid-360 在 100 ms 窗口内随底盘高速小陀螺滚动采集导致的帧内运动畸变；高转速 LIO 抗畸变仍需以实车或分段子扫描数据复核。

### 2026-12-27 FAST-LIO2 去 ROS 依赖并注册为原生 SLAM 算法（`fastlio2`）

- 场景 / 版本：pure-nav `main`（基于 `2366c95`）；覆盖 `src/navigation/slam/Fast-LIO2/`、`src/navigation/nav_common/slam/`、`config/slam/fastlio2.yaml`、`src/ui/web/{parameters,parameter_fields}.py` 及 SLAM/运行时/UI 测试。
- 现象：原 `Fast-LIO2` 目录仅作为独立学习库构建且保留 `FASTLIO_USE_ROS1`、`ros1_node.cpp`、`ros1_points.cpp` 等 ROS 1 依赖，尚未注册为 `pure_nav_slam` 统一工厂算法；直接与 `faster-lio` 同时链接进 `libpure_nav_slam.a` 时，两套 `MTK` / `esekfom` 头文件存在同名弱符号（如 `MTK::S2<double, 98090, 10000, 1>::S2_Mx` 实现不同）的 ODR 冲突风险；同时 `ikd_Tree.cpp` 线程启停向 stdout 打印调试信息，会污染 CLI 输出。
- 排查路径：对照 `Super-LIO`、`faster-lio`、`Point-LIO` 的 `native/` 适配器与 `LioSlam` 接口，逐一排查 `Fast-LIO2` 内的 ROS 宏/文件、符号命名空间与 `KD_TREE` 线程输出。
- 根因与修复：
  - 删除 `src/navigation/slam/Fast-LIO2/src/ros1_node.cpp`、`ros1_points.cpp` 及 `CMakeLists.txt` / `common_lib.h` / `preprocess.h` / `IMU_Processing.{hpp,cpp}` / `pipeline_test.cpp` 中全部 `FASTLIO_USE_ROS1` 与 `catkin`/ROS 1 依赖；
  - 在 `Fast-LIO2/include/ikfom/` 的 `MTK` 与 `esekfom` 命名空间内引入 `inline namespace fastlio2_ikfom`，保持源码调用兼容并彻底隔离与 `faster-lio` 的链接符号；移除 `ikd_Tree.cpp` 线程启停的两处 stdout `printf`；
  - 新增 `Fast-LIO2/native/{parameters.{hpp,cpp},filter.{hpp,cpp},product.cpp}`，将 `Fast-LIO2` 的 23 维流形 IKFoM 与 `KD_TREE<pcl::PointXYZ>`（ikd-Tree）接入 `LioSlam`，并新增 `config/slam/fastlio2.yaml`（`index_resolution_m: 0.2`），注册到 `factory`、`parameters`、`pure_nav_slam_cli`、Web 参数配置白名单及 `navigation.yaml` 选项。
- 验证证据：未加载 ROS 环境下完整构建 `bash scripts/autoBuild.sh project` 与 `--tests` 通过；`ldd bin/tools/pure_nav_slam_cli bin/pure_nav_navigation_process` 确认零 ROS 动态库依赖；`nm -C build/lib/libpure_nav_slam.a` 确认 `MTK::fastlio2_ikfom` 符号隔离；`ctest` 中 `slam_products`、`slam_configuration`、`fastlio_mtk`、`fastlio_filter`、`fastlio_map`、`fastlio_pipeline`、`fastlio_sparse`、`rog_map_runtime`、`app_slam_replay`（设置 `PURE_NAV_LOG_DIR`）、`app_runtime`、`ui_parameters` 全部通过；`./bin/tools/pure_nav_slam_cli --algorithm fastlio2` 与 `./bin/pure_nav_config_check slam:fastlio2 config/slam/fastlio2.yaml` 验证通过。
- 遗留问题：本次验证覆盖合成扫描/多帧回放/先验定位/ROG-Map/Web 校验与离线管道单测，尚未在实车 Mid-360 数据或 Gazebo 长距离小陀螺录包中对比 `fastlio2` 与 `pointlio`/`fasterlio` 的轨迹 ATE 与耗时（待实测补充）。

### 2026-12-28 恢复旧 Point-LIO、共享 IKFoM 与命名整理

- 场景 / 版本：pure-nav `refactor/repo-cleanup`；覆盖 `src/navigation/slam/{Point-LIO,Point-LIO-new,faster-lio,Fast-LIO2}`、`src/navigation/nav_common/slam/`、相关测试与文档。
- 背景：当前启用的 `pointlio` 是自研模板 `Ikfom` 的 `Point-LIO-new`；旧 `Point-LIO` 使用上游 Point-LIO 的 C 宏 IKFoM 与 iVox。Faster-LIO 和 Fast-LIO2 各自带一份同源 IKFoM，曾通过 `inline namespace fastlio2_ikfom` 隔离 ODR；共享代码中的 `MTK` / `esekfom` 命名空间与 `P_`、`x_`、`h_x_` 等缩写不利于阅读。
- 排查结论：
  - 旧 Point-LIO 的 IKFoM 是独立 fork：`esekfom::dyn_share_modified`、`init_dyn_share_modified_2h/3h`、输出模型的 `update_iterated_dyn_share_IMU`、矩阵型 `SO3` 和 `SEn` 均不存在于 Fast-LIO2 ikfom，不能直接替换；强行合并需要重写状态、传播和输出观测路径。
  - Faster-LIO 与 Fast-LIO2 的 IKFoM 接口兼容，唯一编译差异是观测回调类型（旧 `std::function`，新普通函数指针）；两者合并后共享一份头文件。`ikd-Tree` 仍只有 Fast-LIO2 一份。
- 修复或参数：
  - 删除 `Point-LIO-new` 及其专用测试，恢复旧 `Point-LIO` 进入构建；`config/slam/pointlio.yaml` 无需改动，Point-LIO 的 30 维输出模型与饱和屏蔽仍由 `slam_products` 覆盖。
  - 删除 Faster-LIO 的 `IKFoM_toolkit`，`faster_lio_state.hpp` 包含 Fast-LIO2 的共享头文件，观测回调改为静态函数 + `thread_local`；新增共享 CMake 目标 `pure_nav_ikfom` 统一 Eigen/Boost/OpenMP。
  - 共享 IKFoM：命名空间 `MTK` → `ikfom::manifold`、`esekfom` → `ikfom` 并移除内联命名空间；类/类型 `esekf` → `IteratedEkf`、`vect` → `Vector`、`vectview` → `VectorView`、共享数据结构改名；`P_`、`x_`、`h_x_`、`K_`、`dx_`、`seg_SO3` 等内部变量改为完整词；保留 `state_ikfom/input_ikfom/process_noise_ikfom` 字段和 `MTK_BUILD_MANIFOLD` 兼容别名；`vect.hpp`、`vect_view.hpp`、`mtkmath.hpp` 分别改名 `Vector.hpp`、`VectorView.hpp`、`manifold_math.hpp`。
  - 旧 Point-LIO 暂时保留自己的 IKFoM fork（编译宏隔离），已在 `nav_common/slam/README.md` 和 Point-LIO 文档中注明；后续如需统一，按上述接口差异逐项移植。
- 验证证据：`bash scripts/autoBuild.sh project --tests` 通过；`ctest` 中 `slam_products`、`slam_configuration`、`pointlio_product`、`fastlio_manifold`、`fastlio_filter`、`fastlio_map`、`fastlio_pipeline`、`fastlio_sparse`、`rog_map_runtime`、`sentry_course` 全部通过；在无显示环境并设置 `PURE_NAV_LOG_DIR` 时完整 CTest 109/109 通过。`app_slam_replay` 在根目录运行时需要该环境变量（当前环境 `/run/logs` 无写权限）。
- 遗留问题：旧 Point-LIO 的 IKFoM 尚未与 Fast-LIO2 共享实现合并；Point-LIO 与 Faster-LIO 的 iVox 副本尚未合并；Faster-LIO 采用 Fast-LIO2 的半角修正后，实车轨迹差异仍需用同一 MCAP 与 `fastlio2`/`pointlio` 做 ATE 对照。

### 2026-12-28 将 IKFoM 提取为独立公共模块

- 原因与路径：检查 `pure_nav_ikfom` 的导出路径发现，Faster-LIO 为使用滤波器会同时获得 Fast-LIO2 的私有头文件，Fast-LIO2 自身也依赖该路径寻找 `common_lib.h`。
- 调整：公共目标只公开 `src/navigation/slam/common/ikfom/include` 与 Eigen、Boost、OpenMP 依赖。Fast-LIO2 直接声明自己的头文件目录。保留 Point-LIO 的专用输出模型与宏隔离。
- 独立验证：在工程外仅添加公共模块的 CMake 子目录并链接 `pure_nav_ikfom`，编译 `ikfom/esekfom/esekfom.hpp` 和流形测试并运行通过。检查 Faster-LIO 的 `flags.make`，可见共享目录及自身 include，未引入 Fast-LIO2 的 include。移动的 11 个头文件与提取前逐字节相同。
- 主分支验证：加载 ROS 2 Humble 后，默认与 `--tests` 完整构建均通过。设置临时 `PURE_NAV_LOG_DIR`，CTest 筛选 `slam|fastlio|pointlio|rog_map|app_runtime|ui_parameters`，12 项直接通过，Web 参数测试因沙箱拒绝 127.0.0.1 套接字创建，单独在沙箱外重跑通过。四种 SLAM 的 CLI 初始化和 fastlio2 配置检查均通过。未做实车或同录包轨迹比较，默认仍为 pointlio。

### 2026-12-31 PCT 仿真足底与射线地面的高度差

- 在 pure-nav 的 MuJoCo 场景使用真值定位和 MPC，从 (−4.8, 3.5) 前往
  (−3.8, 3.5)。初版 PCT 返回 unsafe。对照状态和地表快照，足底 Z 为
  0.474 m，射线地面约 0.500 m。端点匹配要求足底不低于支撑面，误拒了
  0.026 m 偏差。改为按车辆上台阶和下落差能力限制端点高度偏差，保留净空检查。
  `nav_pct` 验证在上台阶限制 0.05 m 时接受 0.026 m，拒绝 0.06 m。
- 代码 `357f0a1`，复现见[规划模块](../../../src/navigation/nav_common/planner/README.md)。
  首条命令改用 `config/simulation/mujoco.yaml` 可复测直线。MuJoCo 直线和
  Gazebo 分别在 2.4 s 和 2.6 s 首次到达，10 s 结束时误差分别为 0.0934 m
  和 0.0964 m。Gazebo 首次到达后触发了一次后退恢复，终态仍在容差内。
  MuJoCo STEP 底盘绕障场景在 18.4 s 首次到达，25 s 行驶 8.85857 m，
  终点误差 0.0929 m，局部规划可用 184/184 次。
- 本机证据在 `run/pct/` 的 `final-mujoco.log`、`final-gazebo-ui.log` 和
  `final-ctest.log`。均为单层地形真值闭环，跨层搜索仅在合成体素上验证。
  未验证实车、在线点云建图或跨层控制。

### 2026-12-31 RMUC 2027 前哨站附近的跨台阶误规划与手动选点

- 现场为 `rmuc2027_mjarena`、底盘雷达车、Gazebo Sim、真值定位、
  `grid_esdf_ego`、MPC。末帧足底约在 (−4.085, −2.815, −0.078) m。
  旧会话的信箱文件被拒绝，但旧启动脚本仍注入了目标 (−3, −1.5)。
  两次后退后进入 blocked。用以下命令单车复测，关闭渲染并手动指定同一目标。

  ```bash
  bash scripts/runSimulation.sh --world rmuc2027_mjarena --blue-count 0 \
    --no-autoaim --no-web --no-gui --goal -3 -1.5 --duration 14 --fast --trace --trace-poses
  ```

- 复测在第 417 个控制周期（8.34 s）进入 blocked。检查运行中的路径快照，
  在 y = −2.70 m，x 从 −3.90 到 −3.70 m 时，地面从 −0.07138 m
  跳到 0.22906 m，两格都标为平地。局部轨迹也越过边缘，该帧没有动态障碍。
  沿同一截面对碰撞 STL 进行 1 mm 间隔的竖向求交，x 在 −3.896 至
  −3.895 m 之间出现约 0.400 m 的窄边缘高差。20 cm 栅格中心漏采了边缘。
- [地形采样](../../../src/simulation/backends/gazebo_sim/terrain_truth.cpp)
  将上下台阶字段置零，连通扩展时的 14 cm 邻差只约束扩展过程。
  两侧分别成为可通行格后，[地形检查](../../../src/navigation/nav_common/terrain_guard.hpp)
  沿 XY 逐点判定，没有复核相邻格间的有向高度变化。车体长宽高为
  0.56、0.52、0.60 m，额外安全余量 0.10 m，底盘原点比足底高
  0.079 m。净空合格不能替代 0.05 m 上下台阶和 0.15 rad 坡度检查。
  本次仿真静态地形来自碰撞射线，体素由地表生成。雷达用于动态障碍和
  占据图等，不能假定工作台的占据切片会覆盖规划地形。
- 外参复核使用现场快照的底盘逆变换乘雷达世界位姿，再与 SDF 固定关节、
  生成的车体到 IMU 变换串联 IMU 到雷达变换对照。相对位移为
  (0.0912, −0.0912, 0.148) m，滚转、俯仰、偏航为 (−15°, 0°, −135°)，
  三种结果平移差小于 1 微米。调试帧 imu 与 lidar 重合，物理采样另行使用
  (0.011, 0.02329, −0.04412) m 偏移，二者相距 51.09 mm。
  真值定位不依赖该调试帧。未验证实车标定或 LIO 闭环。
- 后续方案为对边界加密采样，区分连续坡面与突变台阶，按车体能力构建
  有方向的可通行边。全局搜索、平滑、局部轨迹与后退恢复共用跨边检查，
  目标高度按可达支撑面确定。需回归平地、连续坡、5 cm 边界、30 cm
  台阶和窄沿，确保能绕行时走坡道、无路时停车。以上地形修改尚未实施。
- 现场快照把累计仿真时差计入状态年龄，达到 201950 ms。现按控制帧采样的
  主机单调时间及帧内定位滞后计算快照年龄，保留原始时间戳。测试将仿真
  子进程暂停 4 s，Web 正确标为过期。恢复后旧目标没有生成路径，手动发送
  (−5, −3.89) m 获得新路径，结束误差 0.0978 m。记录见本机
  `run/diagnose_2027/` 的 `original.log`、`repro/trace`、`verify.txt`、
  `height.txt` 和 `pause.out`。
