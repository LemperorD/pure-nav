## 6. 仿真 API

入口 `simulation/simulation.hpp`，链接 `pure_nav_simulation`；命名空间
`pure::simulation`。该模块提供进程内同步物理接口，不把 ROS 话题作为本工程 API。
原场地、模型及传感器来源见 [仿真说明](../../../src/simulation/README.md)。

### 6.1 配置、能力与工厂

| API | 返回与失败 |
|---|---|
| `defaultConfigPath()` | `config/simulation.yaml` 的绝对路径 |
| `loadConfig(path=default)` | `SimulationConfig`，严格读取 YAML，并解析 world 路径；不初始化引擎 |
| `validateConfig(config)` | 校验 world 文件、模型名、步长和足底偏移；失败抛异常 |
| `gazeboSimAvailable()/gazeboClassicAvailable()` | noexcept，表示当前构建是否包含对应 SDK，不保证世界能运行 |
| `makeFactory(config)` / `makeFactory(path=default)` | 配置快照工厂，每次创建独立未初始化产品 |

`SimulationConfig` 字段：`world` 为解析后的 SDF 路径，`model` 被控模型名，
`step_size_s` 物理步长，`backend` 为 gazebosim/gazebo_classic，`base_height_m`
模型原点到足底偏移，`chassis_link` 被控刚体名，`render_sensors` 是否启用 GPU
传感器，`lidar_link` 扫描挂载；别名为 GazeboClassicConfig/GazeboSimConfig。

### 6.2 ISimulation 调用合同

| 方法 | 行为 |
|---|---|
| `init()` | 加载/重置世界，清速度命令；SDK 缺失、世界/几何不支持等抛异常 |
| `start()` | 允许推进；要求 init，重复调用保持运行 |
| `stop() noexcept` | 暂停并清速度目标，允许重复调用 |
| `running()/backend()/getFreq()` | 当前推进许可、后端枚举、物理步频 Hz |
| `setVelocity(linear,angular)` | 持续的车体系目标，单位 m/s、rad/s；输入必须有限，stop/init 清除 |
| `step()` | 调用线程推进一步并返回真值；未运行抛 logic_error |
| `state() const` | 最近真值；init 前抛 logic_error |

所有调用在同一仿真线程串行执行，不能由 Web/传感器回调线程直接访问物理世界。
Classic 11 在一个进程内只允许一个服务器。`SimulationBackend` 为 Classic=0、Sim=1。
`SimulationState` 包含 `time_s,pose,linear_velocity,angular_velocity`，位姿及两类
速度均为世界系；仿真秒数不能直接写入导航的主机单调纳秒字段。

```cpp
#include "simulation/simulation.hpp"

auto factory = pure::simulation::makeFactory();
auto sim = factory->createTypedProduct();
sim->init();
sim->start();
sim->setVelocity(pure::core::Vec3d(0.1,0,0), pure::core::Vec3d::Zero());
auto truth = sim->step();
sim->stop();
```

### 6.3 Gazebo Sim 扩展接口

`GazeboSim` 继承 ISimulation。底盘对指定 chassis link 施力/力矩，云台是独立
关节伺服；setVelocity 不隐式把底盘坐标改成云台坐标。

| API | 数据与限制 |
|---|---|
| `setGimbal(yaw_rad,pitch_rad)` | 相对底盘角度，pitch 截断至模型关节范围 |
| `controlState()` | `RobotControlState`：chassis/canonical link 名、云台 yaw/pitch、底盘力及 yaw 力矩 |
| `lidar(header)` | header 为主机时间及 Map 身份，返回 Map 点云；仅仿真线程调用 |
| `terrainTruth(header)` | 静态场地碰撞包围盒内的 0.2 m 地形真值，单轴最多 1024 格；未知/高差/坡度超限阻塞 |

CPU 模式通过静态碰撞网格 BVH 生成瞬时扫描，360 方位×16 俯仰、0.4–20 m，
无随机噪声和滚动扫描畸变。渲染模式且模型有 MID360 时订阅真实 GPU LaserScan，
按扫描时刻的物理雷达位姿投影，不使用处理时刻的最新位姿代替。
扫描/对应位姿缺失或扫描过旧会返回 incomplete。无 MID360 的模型采用虚拟挂载；
不能据 CPU 真值扫描认定存在真实设备数据。具体场景选择逻辑以实现为准。

`RobotControlState.chassis_force` 为底盘坐标系 N，`chassis_torque_nm` 为 N·m，
这是物理控制诊断，与用于导航的状态消息分开。

### 6.4 仿真内核扩展与位姿历史

以下声明受 `PURE_NAV_HAS_GAZEBO_SIM` 条件保护，并依赖 Gazebo SDK；它们是模块
实现扩展点，不是独立跨进程协议。

| API | 作用 |
|---|---|
| `RobotControl(config)` | Gazebo System；`velocity/gimbal` 更新目标，`truth/feedback` 读最近反馈 |
| `RobotControl::sensorPose()/sensorPoseAt(time_s)/ready()` | 扫描挂载世界位姿、按仿真时间插值、实体绑定状态 |
| `PreUpdate/PostUpdate` | 物理前施力和关节伺服、物理后读取反馈；由引擎调度 |
| `LidarPoseHistory::record(time_s,pose)` | 记录最近 2 s，最多 8192 步；重复时间覆盖，时间倒退清空 |
| `LidarPoseHistory::at(time_s)` | 平移线性插值、姿态 slerp；不外推，无覆盖返回 optional 空 |
| `projectLidarScan(scan,map_from_lidar,header)` | LaserScan 球坐标 → Map 点云，使用完整雷达世界位姿；坏扫描返回 incomplete |
| `SceneRay(world)` | 从静态 SDF 碰撞构造三角形 BVH；排除动态模型 |
| `SceneRay::SetPoints(from,to)/GetIntersection(distance,entity)` | 世界系有限线段与最近交点；无交点 entity 为空 |
| `SceneRay::minimum()/maximum()` | 静态场地世界系包围盒 |

导航演示中的定位、地形来自仿真真值。原 IMU/相机 Gazebo 话题可用于查看传感器，
当前并未因此接入本工程实车 LIO 或自瞄设备后端；不能把演示闭环当成真实 LIO 验证。

### 6.5 启动、资源与诊断

`PURE_NAV_WITH_GAZEBO_SIM=ON` 需要 Sim 8；Classic 11 使用
`PURE_NAV_WITH_GAZEBO_CLASSIC=ON`。默认配置使用原 RMUL 2026 世界。
`scripts/runSimulation.sh` 转交 `scripts/simulation/runGazeboSim.sh`，支持 world/robot/team/gui 等资源选择。
`--gui` 同时启用渲染传感器，需要 Ogre2 和可用图形环境。

```bash
bash scripts/runSimulation.sh --world rmuc_2025 --robot pb2025_sentry_robot --team blue --gui
bin/tools/pure_nav_simulation_cli --config config/simulation.yaml --steps 100 --fast
bin/tools/pure_nav_sim_robot --vx 0.1 --gimbal-yaw 0.5 --duration 5 --output /tmp/robot.csv
bin/pure_nav_sim_navigation --duration 10 --fast --snapshot /tmp/pure-nav-sim-check.json
```

`pure_nav_sim_robot` 用于底盘/云台控制诊断和 CSV；`pure_nav_sim_navigation` 使用
真实规划/控制产品构成真值导航闭环。fast 模式必须有时长且禁用 Web 目标。
模型/场地生成、视觉网格缓存和原资源许可见仿真模块 README；不会加载原 ROS
导航的 PCD/二维地图。本手册不将原 guganav 启动参数当作本工程稳定 API。
