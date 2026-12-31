# 仿真快速上手：先分清引擎与验证链路

第一次接触本仓库，建议先运行 **Gazebo Sim 8 / Harmonic 导航演示**。它可以在没有真实雷达、相机和底盘的条件下，观察环境表示、规划、底盘控制与 Web 调试。先明确引擎版本和输入来源，再解释运行结果。

## 直接体验哨兵自旋、收拢过梁和点选导航

从仓库根目录运行以下命令。左侧为 MuJoCo 跟车画面，右侧显示点云、规划路径、定位轨迹和关节状态。启动后自动巡航五个目标，依次走过两侧坡道和限高梁，最后回到起点。

```bash
bash scripts/autoBuild.sh project
./bin/pure_nav_sentry
```

完整构建需要发现 MuJoCo C++ SDK（本次验证为 4.1.1）、Qt 5 Widgets 和 EGL。没有 Qt 或 EGL 时可运行下方的无窗口测试。构建时若有 `assets/simulation/models/mujoco_sentry_robot/360_asm.urdf`、配套 STL 和 NumPy，会在构建目录简化显示网格。缺少整套 CAD 或 NumPy 时改用几何体显示，碰撞模型保持一致。换模型后重新构建。中文界面建议安装 Noto Sans CJK。

| 操作 | 效果 |
|---|---|
| 点击右侧地图 | 替换当前任务并用 A* 规划，墙体、膨胀区和场外目标会被拒绝 |
| WASD、Q / E | 按地图方向平移、手动旋转，接管时取消自动任务 |
| 空格或 Esc、P、R | 取消并制动、暂停或继续、复位重跑 |
| 左侧拖动、滚轮、F、V | 旋转观察、缩放、恢复跟车、切换全场俯视 |
| G、L | 切换导航自旋、切换雷达点云 |

接近横梁时先停止自旋和移动，等折臂、俯仰和大 yaw 实际到位再低速放行。梁下取消、停车或反向选点时仍保持收拢。定位中断时制动，持续无法恢复可按 R 重置。

### 无桌面导出和回归

导出使用相同的物理步长和绘制代码。需要可用的 EGL 上下文，允许 Mesa 软件渲染。MP4 需要带 libx264 的 ffmpeg。文件路径须为新文件。

```bash
out=$(mktemp -d)
./bin/pure_nav_sentry --snapshot "$out/passage.png" --seconds 8.6
./bin/pure_nav_sentry --video "$out/sentry.mp4" --seconds 43 --record "$out/bag"
printf '输出目录 %s\n' "$out"

bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R '^sentry_(course|recording)$' --output-on-failure
```

### 这条链路验证什么

- [训练场生成器](../../../scripts/simulation/prepareSentryArena.py)搭建 28 m × 15 m 的简化对称场地。底盘由受限力和扭矩驱动，四点低摩擦接触近似全向轮。折臂与俯仰关节执行联动，轮转角用于显示。场地和连杆均有简化，不能据此推断实车净空或电机负载。
- [定位](../../../src/simulation/sentry/odometry.cpp)在已知出生位姿和场地先验上运行 Point-LIO，使用 10 Hz 瞬时射线和 500 Hz 同址 IMU。两次定位之间用模拟底盘速度积分。可加 `--truth` 对照真值定位，只有 Point-LIO 模式支持 `--record`。录包中的扫描按 5 Hz 抽样，细节见[调试记录](../guides/SLAM_DEBUGGING.md)。
- [控制](../../../src/simulation/sentry/course.cpp)按 50 Hz 执行，规划栅格、横梁位置和净空由静态场地几何生成。地图点选使用仓库 A*，三维画面和地图共用一个进程。该入口独立于下文的 Gazebo、Web 和 MuJoCo 运动学演示，不启动实机驱动或 ROS。

## 第一步：选择引擎，核对当前能力

Gazebo Classic、Ignition Gazebo 和 Gazebo Sim 不是本项目同一个可执行后端的三个别名。仓库分别编译对应 C++ SDK；YAML 中选择后端，并不会下载引擎或切换已链接的 SDK。

| 路线 | 本项目使用的 SDK / CMake 开关 | 配置与当前用途 |
|---|---|---|
| **首次导航演示：Harmonic** | Gazebo Sim 8，`PURE_NAV_WITH_GAZEBO_SIM=ON` | `backend: gazebosim`；`config/simulation/arena.yaml` 默认 RMUL 2026；可运行现有导航、Web、GUI 与渲染雷达链路 |
| **独立同步后端：Fortress** | Ignition Gazebo 6，`PURE_NAV_WITH_IGNITION_GAZEBO=ON` | `backend: ignition`；`config/simulation/ignition.yaml`；当前验证同步步进、刚体速度与真值反馈 |
| **已有兼容路线：Classic** | Gazebo Classic 11，`PURE_NAV_WITH_GAZEBO_CLASSIC=ON` | `backend: gazebo_classic`；`config/simulation/classic.yaml`；保留已有后端，不是 `runSimulation.sh` 的默认路线 |
| **运动学验证：MuJoCo** | `PURE_NAV_WITH_MUJOCO=ON` | [simulation/mujoco.yaml](../../../config/simulation/mujoco.yaml) 使用速度注入和真值扫描，适合导航运动学验证。见[后端说明](../../../src/simulation/README.md#mujoco-运动学导航后端) |

原迁入仿真资源来自使用 Fortress 的工程，当前完整导航演示的适配目标是 Harmonic。资源来源、当前 C++ 后端和你机器上安装的 GUI 版本应分别确认。

**Fortress 必须使用独立构建目录并关闭 Harmonic / Classic。** 项目对此有显式检查，避免混用不同 SDF 等依赖。SDK 可以安装在同一台机器上；构建产物和输出目录仍须隔离，防止互相覆盖。Harmonic 需要 `gz-sim8` 开发库，Fortress 需要 `ignition-gazebo6` 开发库；只有运行程序或 GUI，不足以编译 C++ 后端。

## 第二步：先理解正在验证哪条链路

现有导航演示的主链路是：

<div class="flow"><span>仿真世界与机器人<br><small>碰撞 / 刚体 / 安装关系</small></span><b>→</b><span>导航输入<br><small>真值位姿 / 地形 / 扫描</small></span><b>→</b><span>地图与规划控制<br><small>ROG-Map / 默认 Grid ESDF + EGO / MPC</small></span><b>→</b><span>仿真底盘与反馈<br><small>速度跟踪 / 状态快照</small></span></div>

这条链路由 `pure_nav_sim_navigation` 在单进程中执行，直接调用规划/控制工厂并按固定
仿真周期重新规划；它不经过真实 `NavigationRuntime` 的输入、线程和有效期检查。
规划器可用 `--planner` 选择，完整差异和调用顺序见
[导航流程](../navigation/NAVIGATION_FLOW.md)。

- **定位与地形**：当前使用仿真真值位姿与地形信息，不经过实车 LIO 和完整实车地形感知链。
- **无渲染传感器模式**：使用静态场景 BVH 的 CPU 瞬时真值扫描，适合先验证规划控制，不依赖 GPU 雷达渲染。
- **开启渲染传感器模式**：使用 Ogre2 生成的雷达扫描并按采样时刻位姿变换到世界系；无有效扫描时不会冒充有效雷达输入。`--gui` 会自动打开这一模式，需要图形与渲染环境。
- **IMU 与渲染相机**：模型保留原生传感器话题，尚未作为本项目实机 LIO / 自瞄设备后端的完整输入。自瞄默认走 Gazebo 渲染相机闭环，也可用 `--virtual-camera` 退回理想虚拟相机闭环：颜色检测 → 恒速跟踪 → 几何解算 → 真实云台关节，输入来源在工作台明确标注。

因此，仿真到达目标可以帮助检查规划、控制与坐标关系；真实传感器同步、LIO 漂移、相机标定、目标预测和云台跟踪还需独立验证。

## 第三步：构建 Harmonic 导航路线

按[构建说明](BUILD.md)准备公共依赖及 Harmonic 开发库。从仓库根目录执行：

```bash
bash scripts/autoBuild.sh project \
  -D PURE_NAV_WITH_GAZEBO_SIM=ON \
  -D PURE_NAV_WITH_IGNITION_GAZEBO=OFF \
  -D PURE_NAV_WITH_GAZEBO_CLASSIC=OFF
bin/pure_nav_sim_navigation --check-config
```

脚本使用默认 `build/` 与 `bin/`，并清除独立构建模式。配置检查结果中的 `backend=gazebosim; available=1` 表示已编译对应 SDK；静态配置通过仍不保证实际世界、渲染驱动或端口可用。若 CMake 找不到 `gz-sim8`，应补齐对应开发库，不能通过将 YAML 改成 `ignition` 解决。

## 第四步　选择车型、运行赛场与录像

[赛场配置](../../../config/simulation/arena.yaml) 默认使用 Gazebo、RMUL 2026、一台红车和三台随机巡逻的蓝色底盘雷达车。蓝车的活动范围和速度受各自巡逻区限制。用 `--seed` 更换轨迹，用 `--blue-count 0` 至 `3` 调整数量。命令行覆盖配置文件。

红车启动后待命，全局路径和局部轨迹为空。打开[导航工作台](http://127.0.0.1:8080)，按 G 选点，拖动设置航向，默认松开即发送。使用“取消并停车”结束当前任务。手动操作请保留 Web 服务并关闭 `--fast`。自动测试可显式传入 `--goal X Y`，坐标以世界系米为单位。

| 红车 | 雷达父坐标系 | 限高门实验 |
| --- | --- | --- |
| `lidar_chassis_robot`（默认） | 底盘 | 常态禁止穿越，拒绝低头指令 |
| `lidar_bigyaw_robot` | 大 Yaw | `--duck` 保持低头，收到俯仰到位反馈后使用低姿态包络 |

```bash
bash scripts/runSimulation.sh
# 已安装本地 RMUC 2027 资源时，红蓝前哨站和双面能量机关自动旋转
bash scripts/runSimulation.sh --world rmuc2027_official
# 新赛场单车手动选点
bash scripts/runSimulation.sh --world rmuc2027_mjarena --blue-count 0
bash scripts/runSimulation.sh --vehicle lidar_bigyaw_robot --no-gui
# 在新目录内录制同一场景的车载相机和第三人称俯视相机
bash scripts/runSimulation.sh --no-gui --no-web --duration 11 --fast --goal 0.48 -0.85 --video-dir run/demo
# 单车限高对照，去掉 --duck 可测常态
bash scripts/runSimulation.sh --vehicle lidar_bigyaw_robot --gate --duck --blue-count 0 --no-autoaim --duration 10 --no-web --no-gui --fast --goal 0.48 -0.85
```

三维窗口默认开启，无显示器时自动跳过。关闭窗口渲染选项后，视觉和录像仍需 Ogre2/EGL。打开[导航工作台](http://127.0.0.1:8080)和[自瞄工作台](http://127.0.0.1:8081)查看状态。可用 `--goal X Y` 指定目标、`--no-autoaim` 关闭自瞄、`--no-web` 关闭工作台。按 Ctrl+C 退出。蓝方单车用 `bash scripts/runSimulation.sh --single --world rmuc_2026 --team blue`。单车入口的 `--virtual-camera` 用于理想相机对照。

RMUC 2027 可加 `--rune-mode large` 启用变速模式。该赛场不加载二维先验地图，模型来源和转向选项见[仿真资源指南](../guides/SIMULATION_ASSETS.md)。

RMUL 2026 默认导航使用真值位姿与地形，起点 (0.48, -3.15)，上述自动测试目标为 (0.48, -0.85)。`--prepare-only` 只生成场景和配置。默认目录 `run/match/` 内的 `arena.yaml` 记录世界文件、世界系静态点云和二维栅格路径。生成时检查点云与栅格边界以及出生点自由空间。栅格用于工作台底图，点云供后续定位实验，均不含动态车辆。限高门是可选的世界碰撞体。

生成器需要系统 Python 的 NumPy、PyYAML、Pillow。录像另需 gz.transport13、gz.msgs10 和 ffmpeg。录像目录内含 `first_person.mp4`、`third_person.mp4`、`poses.csv`、`navigation.log` 及开启视觉时的 `vision.jsonl`。两路视频按共同仿真时间戳采样，包含物理稳定阶段。复跑请换新目录。

### MuJoCo 运动学导航

车型和引擎独立选择。MuJoCo 支持两款车的底盘运动学与零位雷达安装参数，使用同一静态场地，仅验证红车导航。关节低头、多车、机关旋转、渲染与录像使用 Gazebo。若没有已安装的 MuJoCo C SDK，可从 Linux 官方 wheel 提取到项目构建目录。

```bash
python3 -m pip download --only-binary=:all: --no-deps mujoco==3.6.0 -d run/arena/sdk
python3 scripts/simulation/installMujocoWheel.py run/arena/sdk/mujoco-3.6.0-*.whl
bash scripts/autoBuild.sh project -D PURE_NAV_WITH_MUJOCO=ON
bash scripts/runSimulation.sh --backend mujoco --vehicle lidar_bigyaw_robot --no-web --fast --duration 11 --goal 0.48 -0.85
```

## 第五步：如需 Fortress，单独构建同步后端

这条路线用于研究 `ISimulation` 的同步步进与反馈，当前不能替代上述导航演示。项目尚未为 Fortress 提供导航所需的雷达和地形扩展，`pure_nav_sim_navigation` 会明确拒绝 `backend: ignition`。

```bash
cmake -S . -B build/ignition \
  -DPURE_NAV_SIMULATION_ONLY=ON \
  -DPURE_NAV_BUILD_TESTS=ON \
  -DPURE_NAV_WITH_IGNITION_GAZEBO=ON \
  -DPURE_NAV_WITH_GAZEBO_SIM=OFF \
  -DPURE_NAV_WITH_GAZEBO_CLASSIC=OFF \
  -DPURE_NAV_BIN_DIR="$PWD/build/ignition/bin"
cmake --build build/ignition \
  --target pure_nav_simulation_cli test_ignition_gazebo -j4
ctest --test-dir build/ignition \
  -R '^ignition_gazebo_contracts$' --output-on-failure
./build/ignition/bin/tools/pure_nav_simulation_cli \
  --config config/simulation/ignition.yaml --steps 1000 --fast
```

这里配置的小世界、受控模型和 link 与默认比赛场地不同。速度命令在配置的 `chassis_link` 中表达，位姿与速度反馈在世界系表达。不要将这个独立输出目录的程序复制覆盖 Harmonic 的 `bin/`。

## 常见现象怎样定位

| 现象 | 先检查什么 |
|---|---|
| 配置通过，启动提示后端未编译 | 编译开关、SDK 和实际运行二进制是否一致；仅改 YAML 不会重新编译 |
| GUI 有场景，但 Web 等待或不更新 | 导航进程、`run/navigation.json` 的时间与状态、Web 服务是否属于同次启动 |
| 无 GUI 正常，`--gui` 无扫描或渲染失败 | Harmonic GUI 版本、Ogre2 / 显示环境、模型是否包含 MID360 |
| Web 端口被占用 | 结束旧实例，或设置 `PURE_NAV_SIM_PORT` 后重新运行脚本 |
| 从 `bin/pure_nav` 启动后找不到 Gazebo | 默认总入口加载实机进程组，Gazebo 导航演示使用 `bash scripts/runSimulation.sh` |
| 自瞄工作台中有检测框，但 GUI 中没有目标 | 自瞄使用 `--virtual-camera` 时目标矩形只绘制在工作台画面中；默认渲染相机检测的是场景实体目标车 |

完成后进入[导航模块](../navigation/NAVIGATION_OVERVIEW.md)理解各层模型；需要真实传感器与云台时，转到[实车快速上手](HARDWARE_QUICK_START.md)。
