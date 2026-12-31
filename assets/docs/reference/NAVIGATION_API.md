# 导航 API 参考

适用范围：本仓库 C++17 原生导航接口、进程配置、调试 HTTP、Gazebo Sim / Classic 仿真。
接口以源代码声明为准；第三方算法内部接口不属于稳定公共入口。
本文件和同目录 `NAVIGATION_API.html` 一起维护，后者可离线搜索和打印。

## 1. 数据与调用约定

| 项目 | 约定 |
| --- | --- |
| 距离、速度、角度 | m、m/s、rad、rad/s；不在接口边界使用度 |
| 时间 | `Timestamp=int64_t`，主机单调纳秒；`published_ms`/请求 `issued_ms` 是 Unix 毫秒 |
| 姿态 | Eigen `Quaterniond(w,x,y,z)` 构造；JSON 四元数顺序 `[x,y,z,w]` |
| 参考系 | `Frame`：Unknown=0、Map=1、Odom=2、Base=3、Lidar=4、Camera=5、Gimbal=6 |
| 速度参考系 | NavigationState.linear_velocity 为参考系；angular_velocity 为车体系；ChassisCommand 均为车体系 |
| 消息身份 | DataHeader.stamp_ns、sequence、session、frame；来源重启更换 session |
| 有效期 | `valid_until_ns` 不能代替来源时间及格子年龄检查；过期/未知/无效输入不允许运动 |
| 所有权 | 工厂 `unique_ptr` 转移产品；可共享占据快照为 `shared_ptr<const GridMap3D>` |
| 并发 | 每个可变产品由单线程独占；全局/局部规划各自创建实例；Runtime 快照方法可并发读取 |
| 初始化与失败 | 先 `init()` 再算法调用；未初始化通常抛异常；坏的运行输入返回无效结果/零速 |

`DataStatus`：Unavailable=0、Valid=1、Stale=2、Invalid=3。
`LocalizationState`：Initializing=0、Tracking=1、Degraded=2、Lost=3。
`PlanStatus`：Unavailable=0、Ready=1、Arrived=2、Unreachable=3、Unsafe=4。
`NavigationTask`：Hold=0、GoTo=1、Patrol=2、ReturnToSupply=3、TraversePassage=4。

## 2. 产品与工厂

声明：`src/core/factory/abstract.hpp`、`src/core/factory/navigation_factory.hpp`。

| API | 行为 |
| --- | --- |
| IProduct::init() | 装配线程初始化/重置，不启动业务线程 |
| IProduct::getFreq() | 建议 Hz；算法返回 0 表示事件触发 |
| IFactory::createProduct() | 创建独立未初始化产品，返回 unique_ptr；不返回空指针 |
| `ITypedFactory<T>::createTypedProduct()` | 保留产品族类型的创建入口 |
| `ConcreteFactory<Product,Factory>::create()` | 创建具体类型，可注入构造回调 |
| INavigationProduct::module() | Slam=0、Terrain=1、Planner=2、Controller=3 |
| `NavigationFactory<Product>` | ConcreteFactory 的导航族别名 |

导航算法工厂返回 `unique_ptr<INavigationFactory>`。产品公共类型是
`INavigationProduct`，调用者检查 `dynamic_cast<ISlam/IPlan/IControl*>` 后转交所有权。
工厂创建时校验并保存 YAML 快照，之后修改文件不影响已创建工厂。
每次 `createTypedProduct()` 创建独立状态，可在同一工厂创建多份产品。

```cpp
#include "nav_common/controller.hpp"

auto factory = pure::controller::makeFactoryFor("mpc");
auto product = factory->createTypedProduct();
auto& controller = dynamic_cast<pure::core::IControl&>(*product);
product->init();
// 周期线程使用实际 dt；input 必须具有新鲜定位、同版地形及轨迹。
pure::core::ControlInput input;
const auto command = controller.control(input); // 无效输入返回零速。
```

## 3. SLAM

入口：`src/navigation/nav_common/slam.hpp`；链接 `pure_nav_slam`。

| API | 参数与返回 |
| --- | --- |
| pure::slam::defaultConfigPath(algorithm="superlio") | 模块绝对参数路径；支持 superlio / pointlio / fasterlio / fastlio2 |
| pure::slam::makeFactoryFor(algorithm, mode=kMapping, prior_map={}) | 按名称选择后端，用进程模式及地图覆盖算法参数 |
| pure::slam::makeFactory(config_path=defaultConfigPath()) | 校验内部参数并创建工厂 |
| pure::slam::makeFactory(config_path, mode, prior_map) | 指定算法文件并覆盖模式/先验 |
| ISlam::getMode() / setMode(mode) | kMapping / kLocalization；切换重置相关历史 |
| ISlam::setPriorMap(prior) | 安装本进程拥有的已完成地图；产品拷贝所需数据 |
| ISlam::localize(input) | 同步扫描+IMU → NavigationState |
| ISlam::registeredScan() const | `optional<TerrainInput>`；最近定位对应的去畸变配准扫描和传感器位姿；只在定位线程调用 |
| ISlam::map(input) | 建图模式融合扫描并返回 PointCloudMap；纯定位不调用 |

Point-LIO 使用 `config/slam/pointlio.yaml`。IMU 历史须覆盖扫描区间和前次积分边界；
不能把不同扫描的最近位姿当作该帧配准位姿。传感器时间必须转换至同一时钟域。
详细外参与实机限制见 [Point-LIO 测试](../getting-started/POINTLIO_LIVE_TEST.md)。

## 4. 地形与三维占据

| API | 输入、输出和限制 |
| --- | --- |
| ITerrain::analyze(TerrainInput) | 配准扫描、传感器位姿、同帧定位、机器人能力 → TerrainMap |
| pure::perception::RogMap(config={}) | 加载原生 ROG-Map 默认配置或指定 YAML；实例不可复制 |
| RogMap::update(input) | 返回独立只读 GridMap3D；同一定位会话内扫描严格递增 |
| GridMap2D::valid() | 校验宽高、分辨率、原点和 cells 长度 |
| GridMap2D::at(x,y) | 行主序 y*width+x；非法布局或越界抛 out_of_range |

`TerrainMap.surface` 只表达每个 XY 位置的一层支撑面；`volume` 表达三维占据，
`passages` 表达洞口证据。占据与可通行性是两个不同结论：没有回波不是平地，
占据 free 也不能证明地面支撑。三维索引为 `(z*height+y)*width+x`。

TerrainCell 包含 type/support/traversal、ground_z、normal、slope_rad、roughness_m、
step_up_m、drop_down_m、clearance_m、confidence、traversal_cost、observed_ns。
未测量值默认 NaN/Unknown，不能直接放行。RobotCapability 必须 configured，
包含完整碰撞包络、余量、坡度/台阶/落差/间隙能力与平移/角速度上限。

RogMap 需 `registered_scan.complete`、Map/Odom 坐标、同帧 sequence/session、
`scan.end_ns == state.header.stamp_ns` 及合法传感器位姿。重复/乱序/坏参数抛
`invalid_argument`；失定位清空历史并返回空；新会话自动清图。默认配置
`config/perception/rog_map.yaml`。链接 `pure_nav_perception`。

目前 ITerrain 的实车通行语义由设备后端提供，不能用 ROG-Map 的占据输出替代。

## 5. 全局与局部规划

入口：`src/navigation/nav_common/planner.hpp`；链接 `pure_nav_planner`。

| API | 行为 |
| --- | --- |
| pure::planner::defaultConfigPath(algorithm="grid_esdf_ego") | 支持 grid_esdf_ego / grid_esdf_minco / grid_esdf_minco_opt / grid_esdf_neupan / grid_esdf_mppi / astar / astar_bspline / jps / jps_bspline |
| pure::planner::makeFactoryFor(algorithm) | 按模块默认参数创建工厂 |
| pure::planner::makeFactory(config_path=defaultConfigPath()) | 显式调参文件工厂 |
| IPlan::globalPlan(PlanningInput) | 最新定位、任务、地形、能力 → 几何全局路线 |
| IPlan::localPlan(PlanningInput, global_route) | 校验任务和地图会话，在最新地形重规划并生成短期有效轨迹 |

`astar` 使用禁止切角的八邻域 A*，按几何长度搜索并保留逐格路径点。
`astar_bspline` 在局部 A* 路径至少 8 点时进行 B 样条优化；平滑结果未通过
连续足迹检查则回退到原路径。参数位于规划模块 `backends/astar*/config.yaml`。
通过导航配置 `algorithms.planner: astar_bspline` 或仿真参数
`--planner astar_bspline` 启用；默认算法为 `grid_esdf_ego`。
`grid_esdf_minco_opt` 在局部引导上执行两阶段 MINCO 优化，参数位于
`backends/grid_esdf_minco_opt/config.yaml`；优化失败、超限或复核失败时回退到
固定引导点 MINCO 与 EGO，不改变控制接口。

未知、无支撑、坡度/台阶/净空超限会拒绝。全局几何路线不是底盘运动授权；
局部轨迹期限受最新定位、地形、任务限制，控制端再复核地形版本。
当前平面后端支持 Hold、GoTo、ReturnToSupply；Patrol 的点位切换和
TraversePassage 的多层穿行须由适配器显式实现，不隐式当成 GoTo。

TrajectoryPoint 包含 pose、参考系 linear_velocity、yaw_rate_rps、严格递增的
`time_from_start_s` 和 terrain。Trajectory 包含任务编号、地形 sequence/session、
status 和有效期。零点路径不能表示成功。

`Trajectory::translation` 默认使用 `TranslationMode::kTrackTrajectory`，速度仅作跟踪参考。
`grid_esdf_neupan` 和 `grid_esdf_mppi` 的移动轨迹通过复核后使用 `kTimedVelocity`，并填写真实任务终点 `goal_position`。
按轨迹头的单调时间起算，在 `[t_i, t_{i+1})` 执行第 i 点的参考系 XY 速度（m/s）。
首点时间为零，末点后禁止外推，命令不得延续到下一段。
`PlanningInput::motion` 用于到达判定，`ControlInput::motion` 决定本周期的航向策略。
[NeuPAN 适配和仿真](../navigation/NEUPAN.md)给出了控制示例。

## 6. 控制与 MPC

入口：`src/navigation/nav_common/controller.hpp`；链接 `pure_nav_controller`。

| API | 行为 |
| --- | --- |
| pure::controller::defaultConfigPath(algorithm="omni_pid") | 支持 omni_pid / mpc |
| pure::controller::makeFactoryFor(algorithm) | 校验模块参数，创建 IControl 产品 |
| pure::controller::makeFactory(config_path=defaultConfigPath()) | 指定内部参数文件 |
| IControl::getCtrlAlg() | kPid=0、kMpc=1、kMppi=2、kOther=3；后两项只是预留枚举 |
| IControl::control(ControlInput) | now_ns、真实 dt_s、定位、轨迹、地形、能力 → ChassisCommand |
| mpc::Solver(Options={}) | 创建原生约束优化器，非法参数抛 invalid_argument |
| mpc::Solver::reset() | 清除上一控制量和热启动 |
| mpc::Solver::solve(initial, reference, max_speed, max_yaw_rate) | horizon 个连续 yaw 世界系参考 → Solution |

`0 < dt_s <= 1`；重复/倒退控制时间、过期输入、定位退化、轨迹/地形版本不匹配、
足迹或预测碰撞均返回无效零速。到达后停止平移，小陀螺模式可继续自转。控制线程独立，默认 50 Hz。
命令期限不超过定位、轨迹、地形及模块配置期限，设备输出端还必须实现看门狗。

MPC 模型 `x[k+1]=x[k]+step_s*u[k]`，状态 x/y/yaw，输入世界系 vx/vy/wz。
轨迹跟踪使用位置、航向、速度及相邻输入变化二次代价，终端状态加权。
acados 通过部分凝聚 HPIPM 优化增广状态，平移采用圆内接正 32 边形，角速度受上下限约束。
分段平移指令模式下，普通模式只取 MPC 的航向解，小陀螺模式直接使用受限自转角速度。
控制器每周期通过实测 yaw 把参考系速度转为车体系。
`Solution.valid` 表示有限可行近似解，`residual` 是 KKT 残差各分量无穷范数的最大值。
默认 20×0.05 s 预测、120 次迭代。完整 Options 字段见附录。
模型未包含轮胎或执行器动力学。

## 7. Runtime 与设备后端

入口：`src/navigation/nav_common/runtime/navigation_runtime.hpp`；链接 `pure_nav_runtime`。

| API | 行为与调用线程 |
| --- | --- |
| loadNavigationConfig(path) | 严格校验模式/路径/频率；路径相对 YAML 所在目录 |
| readMap(path) / writeMap(path,map) | XYZ/XYZI 地图；复用 pure::navigation 地图工具 |
| readScan(path) | 读取离线扫描+IMU，拒绝未知、重复或截断记录 |
| NavigationRuntime(config, slam_factory, modules={}) | 装配并初始化独占产品、可选先验；不创建线程 |
| process(input) | 顺序跑各阶段，仅用于离线；不能和分阶段调用混用 |
| localize(input) | 更新定位与可选建图；定位丢失清空下游 |
| preprocess(input) | 可选同帧预处理，不允许改变扫描身份/时间 |
| perceive(input,state) | 同帧定位与预处理汇合、配准、地形；检查异步结果上下文 |
| decide() | 10 Hz 决策；启用时读取 Web 目标覆盖后端任务 |
| planGlobal() | 5 Hz 全局规划，使用独立产品 |
| planLocal() | 50 Hz 局部规划，复核最新地形与模式，全局到达后仍刷新 |
| setChassisMotion(motion) / chassisMotion() | 设置或查询普通路径法线与小陀螺模式，自转角速度单位 rad/s |
| control(now,dt) | 独立控制线程；过期、Hold、旧任务/地形返回停车 |
| controllerFrequency() / workerCount() | 控制目标 Hz / 应用线程数 |
| debugSnapshot() const | 锁内生成有界副本；地图至多 20000 点，路径各 2000 点；占据只读共享 |
| occupancySnapshot() const | 只读三维占据快照；未就绪/失定位为空 |
| saveMap() const | 等待工作线程退出后保存；纯导航不写地图 |

`AutonomousModules`：terrain、planner、local_planner、controller、preprocess、
decide、register_scan、robot。自主模式须有完整地形、决策、配准、能力适配。
应用入口按配置创建 planner/controller，替换设备后端原有同名产品。

`NavigationBackend`：modules、next(input)、publish(command)。next 必须 50 ms 内返回，
结果为 kWaiting/kScan/kFinished；publish 可能并发调用，后端负责同步与命令看门狗。
`loadNavigationBackend(library_path,config_path)` 返回绑定析构和 dlclose 生命周期的句柄。

```cpp
extern "C" pure::app::NavigationBackend* pure_nav_create_backend(const char* config);
extern "C" void pure_nav_destroy_backend(pure::app::NavigationBackend* backend);
```

这是同编译器的 C++ ABI，不是跨语言稳定协议；改动结构后需重编译插件。
销毁函数不得抛异常；回调所有捕获对象必须在卸载动态库前销毁。

`makeLivoxInput(LivoxInputConfig)`：等待驱动共享内存并同步 MID360 点云与 IMU，
只提供 SLAM 输入，不提供自主地形/底盘输出。只允许遥控建图，与 backend/scans 互斥。

## 8. 地图文件与调试快照

`pure::navigation::readPointMap(path)` 和 `writePointMap(path,map)` 位于
`nav_common/map_io.hpp`，链接 `pure_nav_navigation_tools`。
XYZ/XYZI 文本，允许空行和整行 # 注释；至少五个有限点；格式不保存时间及会话。
写入用同目录临时文件原子替换，失败保留旧文件；不承诺断电持久化。

`pure::ui::writeDebugSnapshot(path,state,map,global_route,trajectory,extras={})`，
链接 `pure_nav_ui_snapshot`。Extras 为 occupancy、goal、accepts_goals、goal_status。
JSON 版本 1；64 位时间/标识编码为字符串，非有限数为 null。输出端负责传入有界
点云/轨迹；占据层内部抽样最多 20000 个 occupied 体素。每个路径只允许一个发布者。

## 9. Web HTTP 与目标信箱

| HTTP | 返回 |
| --- | --- |
| GET / | 调试界面；同源本地 JS/CSS，无 CDN |
| GET /app.js /style.css | 固定静态资源；其他路径 404 |
| GET /api/snapshot | 200：有效版本 JSON，含 age_ms/stale；未就绪/坏帧 503；上限 8 MiB |
| POST /api/goal | 202 queued：已写入固定信箱；400 坏字段，403 来源/请求头不符，409 运行状态不允许，503 文件不可用 |

目标请求例子：

```json
{"action":"go","x":4,"y":0,"z":0,"yaw":0,"frame":1,"session":"当前快照中的session"}
```

请求头 `Content-Type: application/json`、`X-Pure-Nav: 1`，浏览器 Origin 须匹配 Host。
`action` 可 go/cancel；frame 数字 1/2，session 十进制字符串；坐标必须有限，
XYZ 绝对值 <=100000 m，yaw 绝对值 <=100 rad。请求最多 4096 字节。
必须自主模式 `web_goals: true`、定位 Tracking、快照未过期、session/frame 匹配。
HTTP 服务不直接发布底盘速度。

服务生成 task_id 字符串、issued_ms、expires_ms，原子写入 `<snapshot>.goal.json`。
后写覆盖，单操作者。导航决定是否接收，快照 goal.task_id/status 是回执。
GoalMailbox::poll(path,state,wall_ms,now_ns) 只由决策线程调用：启动前签发或超过
30 秒未消费的请求拒绝，任务最多 300 秒；重复 id 不改几何；刷新短 lease。
已接管后取消、过期、损坏或会话变化保持 Hold，不恢复后端旧任务。

状态：idle、accepted、cancelled、expired、rejected、session_changed；disabled 表示
不允许 Web 控制，stopped 表示仿真已停止。HTTP queued 不等于已规划或可达。
服务面向可信局域网，没有账号认证；跨来源保护不能代替身份鉴别。

## 10. 仿真 API 与命令行

`pure::simulation::makeFactory(config_path)`、loadConfig、defaultConfigPath、
validateConfig、gazeboSimAvailable、gazeboClassicAvailable 位于 `src/simulation/simulation.hpp`。
ISimulation 产品接口：init/getFreq/backend/start/stop/running/setVelocity/step/state。
所有物理调用在同一线程串行执行；Classic 每进程仅允许一个服务器。

| API | 行为 |
| --- | --- |
| setVelocity(linear,angular) | 持续底盘系 vx/vy/wz；有界 PI 力/力矩速度环，不直接改云台关节 |
| step() | 调用线程同步推进一个物理时间步，返回 SimulationState |
| state() const | 真值三维位姿、世界系线速度/角速度及仿真秒数；不可直接当主机时间 |
| GazeboSim::lidar(header) const | 启用渲染时使用真实 MID360 GPU LaserScan 转换 Map 点云；CPU 模式使用静态碰撞 BVH 真值扫描 |
| GazeboSim::terrainTruth(header) const | 原场地碰撞包围盒内的 0.2 m 地形真值，单轴最多 1024 格 |

默认 `config/simulation.yaml` 使用原 guganav 的 RMUL 2026 + simulation_robot 红方，
不加载原导航的 PCD 或二维地图。`base_height_m` 配置模型原点到足底的偏移，
`lidar_link` 指定扫描挂载，`chassis_link` 明确绑定底盘刚体；PB 步兵没有 MID360，使用虚拟扫描挂载。
`--gui` 自动启用 `--render-sensors`；`setGimbal(yaw,pitch)` 提供独立云台相对角度控制，
`controlState()` 返回底盘/云台物理反馈。独立程序 `pure_nav_sim_robot` 支持控制诊断与 CSV。
完整模型清单、源启动关系、适配范围见 [仿真说明](../../../src/simulation/README.md)。

```bash
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
bash scripts/runSimulation.sh
bash scripts/runSimulation.sh --single --world rmuc_2026 --robot lidar_chassis_robot --team blue --gui
bin/pure_nav_sim_navigation --goal -3.8 3.5 --duration 10 --fast \
  --require-arrival --snapshot /tmp/sim.json
```

可通过 `--spin-rate 0.8` 指定自转，负值为顺时针，省略时使用普通模式。
二进制支持 --config、--snapshot、--planner、--controller、--goal X Y、--duration、--fast、--trace、
--require-arrival、--check-config；fast 必须有时长且禁止 Web 目标。
`pure_nav_simulation_cli --steps N --fast` 为基础物理入口。
保留 Classic 11 工厂及 `config/simulation/classic.yaml` 最小 fixture；
两个后端须分别启用对应 SDK，未启用的后端在 init 明确报错。
定位、地形和扫描使用仿真真值；未验证真实 LIO、动态障碍感知、麦轮/电机动力学或旧裁判插件。

## 11. 接入与验证索引

| 功能 | 测试/说明 |
| --- | --- |
| 工厂、路径、PID/MPC 合同 | motion_factories、motion_factories_astar、motion_factories_astar_bspline、nav_astar、nav_jps、nav_pid、mpc_tracking |
| 占据与运行时 | rog_map、rog_map_runtime、app_runtime、app_backend |
| Web 与任务 | ui_snapshot、ui_web、ui_web_client、goal_command |
| 原场地网格与闭环 | simulation_mesh_rays、gazebosim_contracts、gazebosim_navigation_arrival、guganav_asset_scenarios |
| Classic 兼容测试 | simulation_contracts、app_simulation、sim_navigation_config、sim_navigation_arrival、sim_web_navigation |
| 实机验证 | [Point-LIO 测试](../getting-started/POINTLIO_LIVE_TEST.md)、[线程拓扑](../architecture/NAVIGATION_THREAD_TOPOLOGY.md) |
| 构建 | [BUILD](../getting-started/BUILD.md)、[参数体系](../guides/CONFIGURATION.md) |

实际执行默认完整 `bash scripts/autoBuild.sh project`，测试构建用 `--tests`，
再运行 `ctest --test-dir build --output-on-failure`。HTTP/Gazebo 需允许本机 socket，
Pangolin/gzclient 需图形环境；单元测试不能替代真机和 GUI 验证。

## 12. 精确声明附录

运行 `python3 scripts/generateApiManual.py` 可重新生成下面的公共头文件附录
及离线 HTML（文档生成脚本需要 `python3-markdown`，运行程序不依赖它）。
附录完整保留声明和 Doxygen，涵盖数据字段、所有公开方法和默认值；
内部实现头、第三方代码不属于公共导航接口。

<!-- API_HEADERS_BEGIN -->

### src/core/data/type_alias.hpp

[查看源文件](../../../src/core/data/type_alias.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>

namespace pure::core {
  using Mat3f = Eigen::Matrix3f;           ///< 三阶浮点矩阵。
  using Vec3f = Eigen::Vector3f;           ///< 三维浮点向量。
  using Vec3d = Eigen::Vector3d;           ///< 三维双精度向量。
  using Quaterniond = Eigen::Quaterniond;  ///< 姿态四元数，使用前须归一化。
  using Timestamp = std::int64_t;          ///< 本机单调时钟时间，单位 ns。

  /// @brief 数据坐标系；变换由应用层提供，禁止仅改标识冒充变换。
  enum class Frame : std::uint8_t {
    kUnknown,
    kMap,
    kOdom,
    kBase,
    kLidar,
    kCamera,
    kGimbal,
    kImu
  };
  /// @brief 一次观测的身份；时间 0 合法，业务字段显式表达有效性。
  struct DataHeader {
    Timestamp stamp_ns{0};         ///< 采样时刻，不是处理完成时刻。
    std::uint64_t sequence{0};     ///< 会话内递增序号。
    std::uint64_t session{0};      ///< 来源重启后更换的会话号。
    Frame frame{Frame::kUnknown};  ///< 数据坐标系。
  };
  /// @brief 三维位姿；orientation 将局部坐标旋转到消息头参考系。
  struct Pose3D {
    Vec3d position{Vec3d::Zero()};                     ///< 位置，m。
    Quaterniond orientation{Quaterniond::Identity()};  ///< 单位四元数。
  };
  /// @brief 数据健康状态；有效期限由调度方按单调时钟检查。
  enum class DataStatus : std::uint8_t {
    kUnavailable,
    kValid,
    kStale,
    kInvalid
  };
}  // namespace pure::core
```

### src/core/data/nav_ds.hpp

[查看源文件](../../../src/core/data/nav_ds.hpp)

```cpp
#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 平面位置，用于区域边界与网格原点。
  struct Point2D {
    double x{0};  ///< m。
    double y{0};  ///< m。
  };
  /// @brief 带逐点时间的雷达点，坐标系来自点云消息头。
  struct LidarPoint {
    Vec3f position{Vec3f::Zero()};  ///< m。
    float intensity{0};             ///< 反射强度。
    std::uint32_t offset_ns{0};     ///< 相对扫描开始的时间。
  };
  /// @brief 一次扫描；不完整帧由算法明确决定是否接收。
  struct PointCloudMap {
    DataHeader header;               ///< 扫描开始时间和点坐标系。
    Timestamp end_ns{0};             ///< 扫描结束时间。
    bool complete{false};            ///< 是否确认扫描完整。
    std::vector<LidarPoint> points;  ///< 本进程拥有的点数组。
  };
  /// @brief 原始激光雷达扫描点云的兼容别名。
  using LidarScan = PointCloudMap;
  /// @brief 惯性测量，序列按时间严格递增。
  struct ImuSample {
    DataHeader header;                      ///< 测量时间和传感器坐标系。
    Vec3d acceleration{Vec3d::Zero()};      ///< 比力，m/s²，包含重力影响。
    Vec3d angular_velocity{Vec3d::Zero()};  ///< rad/s。
  };
  /// @brief 定位输入；惯性历史应覆盖扫描区间和前次积分边界。
  struct LocalizationInput {
    PointCloudMap scan;          ///< 原始扫描及逐点时间。
    std::vector<ImuSample> imu;  ///< 同步后的惯性测量序列。
  };
  /// @brief 定位健康状态，失定位时不能继续使用旧位姿行驶。
  enum class LocalizationState : std::uint8_t {
    kInitializing,
    kTracking,
    kDegraded,
    kLost
  };
  /// @brief 三维状态估计，保留坡面上的俯仰与横滚。
  struct NavigationState {
    DataHeader header;  ///< 位姿参考系和估计时刻。
    std::uint64_t scan_sequence{0}, scan_session{0};  ///< 关联输入扫描身份。
    Frame tracked_frame{
        Frame::kBase};  ///< pose 所描述的对象；显式安装配置建图时为 IMU。
    Pose3D pose;        ///< tracked_frame 在参考系中的位姿。
    Vec3d linear_velocity{Vec3d::Zero()};   ///< 参考系速度，m/s。
    Vec3d angular_velocity{Vec3d::Zero()};  ///< 车体系角速度，rad/s。
    LocalizationState state{LocalizationState::kInitializing};  ///< 定位状态。
    Timestamp valid_until_ns{0};  ///< 位姿有效期限。
  };
  /// @brief 地形语义；洞口是通道，坑洞是地面支撑缺失。
  enum class TerrainType : std::uint8_t {
    kUnknown,
    kFlat,
    kSlope,
    kStep,
    kDropOff,
    kHole,
    kPassage,
    kOverhang,
    kObstacle
  };
  /// @brief 支撑证据；缺少回波只表示未知，不能直接判定坑洞或平地。
  enum class GroundSupport : std::uint8_t { kUnknown, kSupported, kMissing };
  /// @brief 几何证据到通行决策的结果，默认未知且不放行。
  enum class Traversability : std::uint8_t {
    kUnknown,
    kBlocked,
    kRestricted,
    kTraversable
  };
  /// @brief 一个地表层的几何与语义证据；未测量数值为 NaN。
  struct TerrainCell {
    TerrainType type{TerrainType::kUnknown};             ///< 地形类别。
    GroundSupport support{GroundSupport::kUnknown};      ///< 地面支撑证据。
    Traversability traversal{Traversability::kUnknown};  ///< 本车通行结论。
    double ground_z{
        std::numeric_limits<double>::quiet_NaN()};  ///< 地面高程，m。
    Vec3d normal{Vec3d::Zero()};  ///< 向上单位法向，零表示未知。
    double slope_rad{std::numeric_limits<double>::quiet_NaN()};  ///< 最大坡角。
    double roughness_m{
        std::numeric_limits<double>::quiet_NaN()};  ///< 地面拟合残差。
    double step_up_m{
        std::numeric_limits<double>::quiet_NaN()};  ///< 最大上台阶。
    double drop_down_m{
        std::numeric_limits<double>::quiet_NaN()};  ///< 最大下降落差。
    double clearance_m{
        std::numeric_limits<double>::quiet_NaN()};  ///< 到顶棚净空。
    double confidence{0};  ///< 证据置信度，[0,1]，不等于可通行概率。
    double traversal_cost{
        std::numeric_limits<double>::infinity()};  ///< 非负代价。
    Timestamp observed_ns{0};                      ///< 本格最新观测时刻。
  };
  /// @brief 带高程的平面地形网格，同一平面位置只表达一层地表。
  struct GridMap2D {
    DataHeader header;               ///< 网格参考系与生成时刻。
    std::size_t width{0};            ///< 列数。
    std::size_t height{0};           ///< 行数。
    double resolution_m{0};          ///< 每格边长，m。
    Point2D origin;                  ///< 左下角，网格轴与参考系平行。
    Timestamp valid_until_ns{0};     ///< 整图期限，仍需检查格子观测年龄。
    std::vector<TerrainCell> cells;  ///< 行主序，y * width + x。
    /// @brief 检查尺寸、分辨率、原点和存储长度是否一致。
    bool valid() const noexcept {
      return width > 0 && height > 0 && std::isfinite(resolution_m)
          && resolution_m > 0 && std::isfinite(origin.x)
          && std::isfinite(origin.y)
          && width <= std::numeric_limits<std::size_t>::max() / height
          && cells.size() == width * height;
    }
    /// @brief 按格坐标读取地形；非法布局或越界抛 out_of_range。
    /// @param x 列号。
    /// @param y 行号。
    const TerrainCell& at(std::size_t x, std::size_t y) const {
      if (!valid() || x >= width || y >= height) {
        throw std::out_of_range("invalid terrain grid or cell index");
      }
      return cells[y * width + x];
    }
  };
  /// @brief 三维体素占据证据，未知与空闲分开。
  enum class Occupancy : std::uint8_t { kUnknown, kFree, kOccupied };
  /// @brief 三维占据网格，用于多层结构、顶棚和通道体积查询。
  struct GridMap3D {
    DataHeader header;                          ///< 网格坐标系和生成时间。
    std::size_t width{0}, height{0}, depth{0};  ///< 三轴格数。
    double resolution_m{0};                     ///< 体素边长，m。
    Vec3d origin{Vec3d::Zero()};                ///< 最小角点，轴与参考系平行。
    std::vector<Occupancy> cells;  ///< 下标 (z * height + y) * width + x。
  };
  /// @brief 车体几何与实测通行能力，默认未配置，不能直接规划。
  struct RobotCapability {
    bool configured{false};                       ///< 尺寸和能力已按本车标定。
    double length_m{0}, width_m{0}, height_m{0};  ///< 完整碰撞包络尺寸。
    double safety_margin_m{0};                    ///< 障碍物与洞口边界余量。
    double max_uphill_rad{0}, max_downhill_rad{0};  ///< 纵向上下坡限制。
    double max_cross_slope_rad{0};                  ///< 横坡抗侧翻限制。
    double max_step_up_m{0}, max_drop_down_m{0};    ///< 台阶与下降限制。
    double max_gap_m{0};  ///< 实测可越过的地面间隙，0 表示禁止跨越。
    double max_speed_mps{0}, max_yaw_rate_rps{0};  ///< 速度上限。
  };
  /// @brief 可穿行洞口或窄通道，还需地面支撑和扫掠体碰撞检查。
  struct Passage {
    std::uint64_t id{0};  ///< 当前地图内标识。
    Pose3D entrance;      ///< 洞口中心，局部 x 穿行、y 宽度、z 高度。
    Pose3D exit;          ///< 出口中心，与入口同一地图参考系。
    double width_m{0}, height_m{0}, length_m{0};  ///< 最小净宽、净高及长度。
    Traversability traversal{Traversability::kUnknown};  ///< 通行结论。
    GroundSupport support{GroundSupport::kUnknown};      ///< 通道内支撑证据。
    Timestamp observed_ns{0};                            ///< 最近一次确认时刻。
  };
  /// @brief 动态障碍跟踪结果，位置为世界系包围球中心，单位 m、m/s。
  /// @note 感知层只输出已跟踪对象；预测帧由 nav_common 的时间轴构造，避免
  ///       不同消费者各自套用不同的外推规则。
  struct DynamicObstacle {
    DataHeader header;              ///< 观测时刻、参考系和定位会话。
    Vec3d position{Vec3d::Zero()};  ///< 包围球中心，m。
    Vec3d velocity{Vec3d::Zero()};  ///< 常速度预测，m/s。
    double radius_m{0};             ///< 包围球半径，包含检测误差。
    Timestamp valid_until_ns{0};    ///< 预测可信期限，超期禁止沿用。
    std::uint64_t track_id{0};      ///< 跟踪身份，0 表示数据源未提供。
    bool confirmed{true};  ///< 是否经多帧确认；false 只按当前位置处理。
  };
  /// @brief 地形处理结果，区分地面坑洞与可穿行洞口。
  struct TerrainMap {
    GridMap2D surface;  ///< 地面、坡面、台阶、坑洞和落差。
    std::shared_ptr<const GridMap3D>
        volume;  ///< 可选的只读三维快照，空表示无证据。
    std::vector<DynamicObstacle> dynamic_obstacles;  ///< 当前跟踪目标。
    std::vector<Passage> passages;                   ///< 通道及洞口几何。
    DataStatus status{DataStatus::kUnavailable};     ///< 数据健康状态。
  };
  /// @brief 哨兵自主导航任务类别。
  enum class NavigationTask : std::uint8_t {
    kHold,
    kGoTo,
    kPatrol,
    kReturnToSupply,
    kTraversePassage
  };
  /// @brief 上层任务，目标与巡逻点位于消息头参考系。
  struct NavigationGoal {
    DataHeader header;                           ///< 任务生成时间和坐标系。
    std::uint64_t task_id{0};                    ///< 防止旧路径用于新任务。
    NavigationTask task{NavigationTask::kHold};  ///< 默认原地保持。
    Pose3D target;                               ///< 目标位姿。
    std::vector<Pose3D> patrol_points;  ///< 有序巡逻点，重复策略由决策决定。
    std::uint64_t passage_id{0};        ///< 穿行任务的洞口标识。
    double position_tolerance_m{0.1};   ///< 位置容差。
    double heading_tolerance_rad{0.1};  ///< 航向容差。
    Timestamp valid_until_ns{0};        ///< 任务有效期限。
  };
  /// @brief 带坡面姿态、速度和相对时间的轨迹点。
  struct TrajectoryPoint {
    Pose3D pose;                           ///< 期望车体位姿。
    Vec3d linear_velocity{Vec3d::Zero()};  ///< 路径参考系速度，m/s。
    double yaw_rate_rps{0};                ///< 绕局部竖轴角速度。
    double time_from_start_s{0};           ///< 相对轨迹头时刻，非负递增秒数。
    TerrainType terrain{TerrainType::kUnknown};  ///< 对应地形。
  };
  /// @brief 规划状态，空路径不能表示规划成功。
  enum class PlanStatus : std::uint8_t {
    kUnavailable,
    kReady,
    kArrived,
    kUnreachable,
    kUnsafe
  };
  /// @brief 局部规划早退的可观测拒绝原因，供诊断日志区分失败阶段。
  enum class PlanRejectReason : std::uint8_t {
    kNone,
    kInvalidInput,
    kInvalidRoute,
    kTerrainGuardStart,
    kTerrainGuard,
    kVolumeGuardInput,
    kVolumeGuardStart,
    kVolumeGuardBounds,
    kVolumeGuardOccupied,
    kVolumeGuardUnknown,
    kDynamicGuard,
    kJpsFailed,
    kGuideUnsafe,
    kOptimizerFailed,
    kTrajectoryKinematics,
    kTrajectoryTerrain,
    kTrajectoryVolume,
    kTrajectoryDynamic,
    kEmptyTrajectory
  };
  /// @brief 返回拒绝原因的稳定 ASCII 名称，用于 trace 日志和测试。
  /// @param[in] reason 拒绝原因枚举。
  /// @return 非空静态字符串。
  inline const char* planRejectReasonName(PlanRejectReason reason) noexcept {
    switch (reason) {
      case PlanRejectReason::kNone:
        return "none";
      case PlanRejectReason::kInvalidInput:
        return "invalid_input";
      case PlanRejectReason::kInvalidRoute:
        return "invalid_route";
      case PlanRejectReason::kTerrainGuardStart:
        return "terrain_guard_start";
      case PlanRejectReason::kTerrainGuard:
        return "terrain_guard";
      case PlanRejectReason::kVolumeGuardInput:
        return "volume_guard_input";
      case PlanRejectReason::kVolumeGuardStart:
        return "volume_guard_start";
      case PlanRejectReason::kVolumeGuardBounds:
        return "volume_guard_bounds";
      case PlanRejectReason::kVolumeGuardOccupied:
        return "volume_guard_occupied";
      case PlanRejectReason::kVolumeGuardUnknown:
        return "volume_guard_unknown";
      case PlanRejectReason::kDynamicGuard:
        return "dynamic_guard";
      case PlanRejectReason::kJpsFailed:
        return "jps_failed";
      case PlanRejectReason::kGuideUnsafe:
        return "guide_unsafe";
      case PlanRejectReason::kOptimizerFailed:
        return "optimizer_failed";
      case PlanRejectReason::kTrajectoryKinematics:
        return "trajectory_kinematics";
      case PlanRejectReason::kTrajectoryTerrain:
        return "trajectory_terrain";
      case PlanRejectReason::kTrajectoryVolume:
        return "trajectory_volume";
      case PlanRejectReason::kTrajectoryDynamic:
        return "trajectory_dynamic";
      case PlanRejectReason::kEmptyTrajectory:
        return "trajectory_empty";
    }
    return "unknown";
  }
  /// @brief 规划早退诊断：公开阶段原因、底层触发原因与位置/索引。
  /// @note `position` 为拒绝检查点或失败地形格中心（m），`index` 为失败
  ///       地形格/体素/障碍的线性下标，`sample_index` 为引导点或轨迹点下标。
  ///       仅在 `PlanStatus` 非成功时写入。
  struct PlanDiagnostic {
    PlanRejectReason reason{PlanRejectReason::kNone};  ///< 阶段级拒绝原因。
    PlanRejectReason detail{PlanRejectReason::kNone};  ///< 底层守卫/检查原因。
    Vec3d position{Vec3d::Zero()};                     ///< 触发位置，m。
    std::size_t index{0};         ///< 地形格、体素或障碍下标。
    std::size_t sample_index{0};  ///< 引导点或轨迹点下标。
  };
  /// @brief 平移执行方式，航向始终由当前控制周期的运动模式决定。
  enum class TranslationMode : std::uint8_t {
    kTrackTrajectory,  ///< 跟踪位置，速度仅为参考。
    kTimedVelocity     ///< 在 [t_i, t_{i+1}) 执行第 i 点的参考系 XY 速度。
  };
  /// @brief 全局或局部轨迹，关联任务与地形地图版本。
  struct Trajectory {
    DataHeader header;                              ///< 路径参考系和起始时间。
    std::uint64_t task_id{0}, terrain_sequence{0};  ///< 输入任务与地图序号。
    std::uint64_t terrain_session{0};               ///< 地图重启后旧序号失效。
    Timestamp valid_until_ns{0};                    ///< 路径有效期限。
    bool recovering{false};  ///< 限速脱困直线，必须由控制器重新验证退出方向。
    PlanStatus status{PlanStatus::kUnavailable};  ///< 规划结论。
    std::vector<TrajectoryPoint> waypoints;       ///< 有序轨迹点。
    /// @brief 分段速度指令从零时刻开始，末点仅作区间边界，禁止外推。
    TranslationMode translation{TranslationMode::kTrackTrajectory};
    /// @brief 参考系中的实际任务终点（m），分段速度模式必填，区别于预测末点。
    std::optional<Vec3d> goal_position{};
    PlanDiagnostic diagnostic{};  ///< 最近一次局部规划早退诊断。
  };
  /// @brief 地形输入，扫描已去畸变并变换到位姿参考系。
  struct TerrainInput {
    PointCloudMap registered_scan;  ///< 与状态对应同一扫描。
    Pose3D sensor_pose;  ///< 雷达在参考系中的位姿，提供射线原点和可见性依据。
    NavigationState state;  ///< 对应扫描时刻的车体姿态。
    RobotCapability robot;  ///< 通行约束。
  };
  /// @brief 位置轨迹跟踪时使用的底盘航向策略。
  enum class ChassisMotionMode : std::uint8_t {
    kPathNormal,  ///< 车头朝向路径左法线，终点使用任务航向。
    kSpin         ///< 沿路径移动并持续绕底盘竖轴自转。
  };
  /// @brief 独立于导航目标的运动模式请求。
  struct ChassisMotion {
    ChassisMotionMode mode{ChassisMotionMode::kPathNormal};  ///< 航向策略。
    double spin_rate_rps{0};  ///< 小陀螺角速度，rad/s，正值逆时针。

    /// @brief 校验模式及角速度。路径法线要求零，小陀螺要求有限非零。
    bool valid() const noexcept {
      switch (mode) {
        case ChassisMotionMode::kPathNormal:
          return spin_rate_rps == 0;
        case ChassisMotionMode::kSpin:
          return std::isfinite(spin_rate_rps) && spin_rate_rps != 0;
      }
      return false;
    }
  };
  /// @brief 规划快照，调用方保证时间、坐标系、会话一致。
  struct PlanningInput {
    NavigationState state;   ///< 当前状态。
    NavigationGoal goal;     ///< 有效任务。
    TerrainMap terrain;      ///< 有效地形。
    RobotCapability robot;   ///< 通行能力。
    ChassisMotion motion{};  ///< 用于到达判定，控制周期可独立切换航向策略。
  };
  /// @brief 控制结果，默认零速，只有有效命令可以被驱动执行。
  struct ChassisCommand {
    DataHeader header;                     ///< 生成时刻，坐标系必须为车体系。
    Vec3d linear_velocity{Vec3d::Zero()};  ///< 车体系速度，m/s。
    double yaw_rate_rps{0};                ///< rad/s。
    Timestamp valid_until_ns{0};           ///< 命令有效期限。
    DataStatus status{DataStatus::kUnavailable};  ///< 无效或过期必须停车。
  };
  /// @brief 控制输入，控制周期独立于规划周期。
  struct ControlInput {
    Timestamp now_ns{0};     ///< 当前单调时钟时间。
    double dt_s{0};          ///< 本次控制间隔，s，必须有限且为正。
    NavigationState state;   ///< 有效位姿。
    Trajectory trajectory;   ///< 当前任务的有效轨迹。
    TerrainMap terrain;      ///< 碰撞及地形复核依据。
    RobotCapability robot;   ///< 速度及通行限制。
    ChassisMotion motion{};  ///< 本周期航向策略，轨迹须来自有效移动任务。
    std::optional<double>
        goal_position_tolerance_m{};  ///< 缺省使用控制器容差。
  };
}  // namespace pure::core
```

### src/core/factory/abstract.hpp

[查看源文件](../../../src/core/factory/abstract.hpp)

```cpp
#pragma once

#include <functional>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace pure::core {

/// @brief 产品生命周期；初始化由装配线程串行调用。
class IProduct {
public:
  /// @brief 释放产品资源。
  virtual ~IProduct() = default;

  /// @brief 初始化或重置产品；失败抛异常，不启动业务线程。
  virtual void init() = 0;

  /// @brief 频率，单位 Hz；算法返回建议调度频率，驱动返回实测输出频率。
  /// @note 算法返回 0 表示事件触发，驱动返回 0 表示尚无频率数据。
  virtual double getFreq() const noexcept = 0;
};

/// @brief 创建独立算法实例，所有权交给装配层。
class IFactory {
public:
  /// @brief 释放工厂配置。
  virtual ~IFactory() = default;

  /// @brief 创建非空产品；失败抛异常，调用方随后调用 init。
  virtual std::unique_ptr<IProduct> createProduct() const = 0;
};

/// @brief 保留产品类别的工厂接口。
/// @tparam Product 导航、自瞄或驱动产品基类。
template <typename Product>
class ITypedFactory : public IFactory {
public:
  using ProductType = Product;  ///< 允许创建的产品类别。
  /// @brief 创建类型明确的非空实例；失败抛异常。
  virtual std::unique_ptr<Product> createTypedProduct() const = 0;
  /// @brief 向通用装配层返回产品，拒绝空结果。
  std::unique_ptr<IProduct> createProduct() const final {
    auto product = createTypedProduct();
    if (!product) {
      throw std::runtime_error("factory returned an empty product");
    }
    return product;
  }
};

/// @brief 使用默认构造或注入的回调创建具体算法。
/// @tparam Product 非抽象的具体算法类。
/// @tparam Factory 导航或自瞄工厂接口。
template <typename Product, typename Factory>
class ConcreteFactory final : public Factory {
  static_assert(std::is_base_of_v<typename Factory::ProductType, Product>,
                "product does not belong to this factory family");
  static_assert(!std::is_abstract_v<Product>, "product must be concrete");

public:
  using Creator = std::function<std::unique_ptr<Product>()>;  ///< 构造回调。
  /// @brief 使用产品的默认构造函数。
  ConcreteFactory()
      : ConcreteFactory([] { return std::make_unique<Product>(); }) {
  }
  /// @brief 注入配置或依赖，捕获的数据须保持有效。
  /// @param creator 每次创建新实例的回调；空回调抛 invalid_argument。
  explicit ConcreteFactory(Creator creator) : creator_(std::move(creator)) {
    if (!creator_) {
      throw std::invalid_argument("factory creator is empty");
    }
  }
  /// @brief 创建具体类型实例，直接调用其算法接口；空结果抛 runtime_error。
  std::unique_ptr<Product> create() const {
    auto product = creator_();
    if (!product) {
      throw std::runtime_error("factory creator returned an empty product");
    }
    return product;
  }
  /// @brief 向类型化装配层返回未初始化的独立实例。
  std::unique_ptr<typename Factory::ProductType> createTypedProduct()
      const final {
    return create();
  }

private:
  Creator creator_;
};

}  // namespace pure::core
```

### src/core/factory/navigation_factory.hpp

[查看源文件](../../../src/core/factory/navigation_factory.hpp)

```cpp
#pragma once

#include <optional>

#include "data/nav_ds.hpp"
#include "factory/abstract.hpp"

namespace pure::core {

  /// @brief 导航算法模块类别。
  enum class NavigationModule : std::uint8_t {
    kSlam,
    kTerrain,
    kPlanner,
    kController
  };

  /// @brief 导航产品公共接口
  class INavigationProduct : public IProduct {
  public:
    /// @brief 返回模块类别，便于装配和诊断。
    virtual NavigationModule module() const noexcept = 0;
  };

  /// @brief 导航工厂接口，只接受导航产品。
  class INavigationFactory : public ITypedFactory<INavigationProduct> {};
  /// @brief 用具体导航算法创建工厂，也支持构造回调注入配置。
  /// @tparam Product 具体导航产品类。
  template <typename Product>
  using NavigationFactory = ConcreteFactory<Product, INavigationFactory>;

  /// @brief 同步定位与建图接口。
  class ISlam : public INavigationProduct {
  public:
    /// @brief 建图或使用已有地图定位。
    enum class SlamMode : std::uint8_t { kMapping, kLocalization };
    /// @brief 返回定位模块类别。
    NavigationModule module() const noexcept final {
      return NavigationModule::kSlam;
    }
    /// @brief 返回当前工作模式，由具体算法保存模式状态。
    virtual SlamMode getMode() const noexcept = 0;
    /// @brief 切换模式；失败抛异常，成功后应重置相关地图和历史状态。
    /// @param mode 请求的工作模式。
    virtual void setMode(SlamMode mode) = 0;
    /// @brief 安装已知地图，失败抛异常；地图坐标系和外参须与定位配置一致。
    /// @param prior 由调用方拥有的先验地图快照，算法须拷贝需要长期保存的数据。
    virtual void setPriorMap(const PointCloudMap& prior) = 0;
    /// @brief 输入同步扫描及惯性历史，输出带健康状态的三维位姿。
    /// @param input 时间递增且时钟、外参明确的输入。
    virtual NavigationState localize(const LocalizationInput& input) = 0;
    /**
     * @brief 返回最近一次定位使用的去畸变扫描和雷达位姿，供占据建图使用。
     * @note 仅在定位线程内调用。未实现此接口的外部产品返回空值。
     */
    virtual std::optional<TerrainInput> registeredScan() const {
      return std::nullopt;
    }
    /// @brief 在建图模式融合一次观测，返回地图快照；其他模式应报错。
    /// @param input 同步观测。
    virtual PointCloudMap map(const LocalizationInput& input) = 0;
  };
  /// @brief 提取地面、坡面、负障碍与洞口几何，并评估本车通行性。
  class ITerrain : public INavigationProduct {
  public:
    /// @brief 返回地形模块类别。
    NavigationModule module() const noexcept final {
      return NavigationModule::kTerrain;
    }
    /// @brief 使用完整三维姿态分析扫描；无回波区域保持未知。
    /// @param input 已配准点云、对应位姿和车体约束。
    virtual TerrainMap analyze(const TerrainInput& input) = 0;
  };
  /// @brief 按去畸变雷达观测维护局部三维占据和距离场。
  class IOccupancyMap : public INavigationProduct {
  public:
    /// @brief 返回感知模块类别。
    NavigationModule module() const noexcept final {
      return NavigationModule::kTerrain;
    }
    /// @brief 融合当前扫描，返回可跨线程只读共享的占据快照。
    virtual std::shared_ptr<const GridMap3D> update(
        const TerrainInput& input) = 0;
    /// @brief 返回指定世界系高度（m）的有符号距离切片，距离存入点强度。
    virtual PointCloudMap distanceSlice(double height_m) const = 0;
  };
  /// @brief 从当前配准扫描中分割运动点，保持输入坐标系和扫描身份。
  class IMotionSegmentation : public INavigationProduct {
  public:
    /// @brief 返回感知模块类别。
    NavigationModule module() const noexcept final {
      return NavigationModule::kTerrain;
    }
    /// @brief 按时间顺序接收含雷达位姿的扫描，调用方串行访问实例。
    virtual PointCloudMap movingPoints(const TerrainInput& input) = 0;
  };
  /// @brief 地形约束规划接口，分别表达全局路线与局部轨迹。
  class IPlan : public INavigationProduct {
  public:
    /// @brief 返回规划模块类别。
    NavigationModule module() const noexcept final {
      return NavigationModule::kPlanner;
    }
    /// @brief 规划任务路线；未知、支撑缺失或能力超限区域不得默认放行。
    /// @param input 有效状态、任务、地形及车体约束。
    virtual Trajectory globalPlan(const PlanningInput& input) = 0;
    /// @brief 根据新地形更新局部轨迹，复核洞口净空和方向性坡度约束。
    /// @param input 当前规划快照。
    /// @param global_route 与当前任务一致的全局路线。
    virtual Trajectory localPlan(const PlanningInput& input,
                                 const Trajectory& global_route) = 0;
  };
  /// @brief 控制所用算法类别。
  enum class ControlAlgorithm : std::uint8_t { kPid, kMpc, kMppi, kOther };
  /// @brief 底盘轨迹跟踪接口，异常输入或预测碰撞时输出无效零速命令。
  class IControl : public INavigationProduct {
  public:
    /// @brief 返回控制模块类别。
    NavigationModule module() const noexcept final {
      return NavigationModule::kController;
    }
    /// @brief 返回控制后端类别。
    virtual ControlAlgorithm getCtrlAlg() const noexcept = 0;
    /// @brief 在本周期执行轨迹跟踪，输出车体系速度及有效期限。
    /// @param input 不依赖规划线程唤醒的最新输入快照。
    virtual ChassisCommand control(const ControlInput& input) = 0;
  };
}  // namespace pure::core
```

### src/navigation/nav_common/slam.hpp

[查看源文件](../../../src/navigation/nav_common/slam.hpp)

```cpp
#pragma once
#include <filesystem>
#include <string>

#include "factory/navigation_factory.hpp"

namespace pure::slam {
  /// @brief 返回所选定位算法的内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的算法名称。
  std::filesystem::path defaultConfigPath(
      const std::string& algorithm = "superlio");
  /// @brief 按算法名创建工厂，并应用进程模式及先验地图。
  /// @param algorithm 已支持的算法名称。
  /// @param mode 建图或定位模式。
  /// @param prior_map 可选先验地图文件。
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm,
      core::ISlam::SlamMode mode = core::ISlam::SlamMode::kMapping,
      const std::filesystem::path& prior_map = {});
  /// @brief 校验内部参数并创建持有只读配置快照的工厂。
  /// @param config_path 算法内部参数文件。
  /// @note 工厂创建独立产品，调用方随后执行 init。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path = defaultConfigPath());
  /// @brief 校验前用进程模式和地图覆盖内部配置的对应字段。
  /// @param config_path 算法内部参数文件。
  /// @param mode 进程选择的建图或定位模式。
  /// @param prior_map 进程选择的先验地图文件。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path, core::ISlam::SlamMode mode,
      const std::filesystem::path& prior_map);
}  // namespace pure::slam
```

### src/navigation/nav_common/planner.hpp

[查看源文件](../../../src/navigation/nav_common/planner.hpp)

```cpp
#pragma once
#include <filesystem>
#include <string>

#include "factory/navigation_factory.hpp"

namespace pure::planner {
  /// @brief 返回模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的算法名称。
  std::filesystem::path defaultConfigPath(
      const std::string& algorithm = "grid_esdf_ego");
  /// @brief 按名称选择算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的算法名称。
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm);
  /// @brief 校验参数并创建持有只读配置快照的工厂。
  /// @param config_path 算法内部参数文件。
  /// @note 每次创建独立产品，调用方随后执行 init。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path = defaultConfigPath());
}  // namespace pure::planner
```

### src/navigation/planner/astar/include/astar_planner/astar_algorithm.hpp

[查看源文件](../../../src/navigation/planner/astar/include/astar_planner/astar_algorithm.hpp)

```cpp
#pragma once

#include <utility>
#include <vector>

namespace astar_planner {
  /**
   * @brief 在八邻域栅格上搜索最短几何路径，保留每个经过的格元中心。
   * @param[in] costs 行优先代价图，0..252 可通行，253..255 不可通行。
   * @param[in] width 地图宽度，单位为格，必须为正。
   * @param[in] height 地图高度，单位为格，必须为正。
   * @param[in] sx 起点列索引。
   * @param[in] sy 起点行索引。
   * @param[in] gx 终点列索引。
   * @param[in] gy 终点行索引。
   * @param[out] path 栅格坐标路径（索引 + 0.5），包含首尾；失败时清空。
   * @return 输入有效且存在路径时返回 true，否则返回 false。
   * @note 对角步的两个正交邻格必须均可通行。直行代价为 1，对角代价为
   * sqrt(2)，不使用软代价值加权；地图膨胀与连续足迹复核由调用方负责。
   */
  [[nodiscard]] bool generatePath(const std::vector<unsigned char>& costs,
                                  int width, int height, int sx, int sy, int gx,
                                  int gy,
                                  std::vector<std::pair<double, double>>& path);
}  // namespace astar_planner
```

### src/navigation/nav_common/controller.hpp

[查看源文件](../../../src/navigation/nav_common/controller.hpp)

```cpp
#pragma once
#include <filesystem>
#include <string>

#include "factory/navigation_factory.hpp"

namespace pure::controller {
  /// @brief 返回模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的算法名称。
  std::filesystem::path defaultConfigPath(
      const std::string& algorithm = "omni_pid");
  /// @brief 按名称选择算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的算法名称。
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm);
  /// @brief 校验参数并创建持有只读配置快照的工厂。
  /// @param config_path 算法内部参数文件。
  /// @note 每次创建独立产品，调用方随后执行 init。
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& config_path = defaultConfigPath());
}  // namespace pure::controller
```

### src/navigation/nav_common/map_io.hpp

[查看源文件](../../../src/navigation/nav_common/map_io.hpp)

```cpp
#pragma once
#include "data/nav_ds.hpp"
#include <filesystem>

namespace pure::navigation {
// Static XYZ or XYZI text maps in map coordinates, with at least five points.
// The reader accepts blank lines and full-line # comments. Sequence/timestamps
// are not serialized by this format. Invalid/nonfinite points are rejected.
core::PointCloudMap readPointMap(const std::filesystem::path& path);
// Write via a unique sibling temporary file and atomic rename. A failed write
// leaves the destination unchanged; this is not a power-loss durability guarantee.
void writePointMap(const std::filesystem::path& path, const core::PointCloudMap& map);
} // namespace pure::navigation
```

### src/navigation/nav_common/point_cloud.hpp

[查看源文件](../../../src/navigation/nav_common/point_cloud.hpp)

```cpp
#pragma once
#include <cstddef>
#include <memory>
#include <vector>

namespace pure_nav {
  /// @brief 原地形算法使用的进程内点类型，不作为跨进程协议。
  struct PointXYZI {
    float x{0};          ///< X 坐标，m。
    float y{0};          ///< Y 坐标，m。
    float z{0};          ///< Z 坐标，m。
    float intensity{0};  ///< 反射强度。
  };
  /// @brief 原地形算法的点云容器，与核心定位扫描类型独立。
  struct PointCloud {
    using Ptr = std::shared_ptr<PointCloud>;
    using ConstPtr = std::shared_ptr<const PointCloud>;
    std::vector<PointXYZI> points;  ///< 当前点数组。

    /// @brief 点的个数。
    std::size_t size() const noexcept {
      return points.size();
    }

    /// @brief 检查容器是否为空。
    bool empty() const noexcept {
      return points.empty();
    }

    /// @brief 清空点数组，保留分配的容量。
    void clear() noexcept {
      points.clear();
    }

    /// @brief 为至少 count 个点预留容量。
    void reserve(std::size_t count) {
      points.reserve(count);
    }

    /// @brief 追加一个点。
    void push_back(const PointXYZI& point) {
      points.push_back(point);
    }

    /// @brief 按索引访问可修改的点，不检查越界。
    PointXYZI& operator[](std::size_t index) {
      return points[index];
    }

    /// @brief 按索引只读访问点，不检查越界。
    const PointXYZI& operator[](std::size_t index) const {
      return points[index];
    }

    /// @brief 访问最后一个点，容器须非空。
    PointXYZI& back() {
      return points.back();
    }

    /// @brief 只读访问最后一个点，容器须非空。
    const PointXYZI& back() const {
      return points.back();
    }

    /// @brief 返回可修改迭代器的起点。
    auto begin() noexcept {
      return points.begin();
    }

    /// @brief 返回可修改迭代器的终点。
    auto end() noexcept {
      return points.end();
    }

    /// @brief 返回只读迭代器的起点。
    auto begin() const noexcept {
      return points.begin();
    }

    /// @brief 返回只读迭代器的终点。
    auto end() const noexcept {
      return points.end();
    }

    /// @brief 追加另一份点云，支持自追加。
    PointCloud& operator+=(const PointCloud& other) {
      if (this == &other) {
        const auto copy = points;
        points.insert(points.end(), copy.begin(), copy.end());
      } else {
        points.insert(points.end(), other.points.begin(), other.points.end());
      }
      return *this;
    }
  };
}  // namespace pure_nav
```

### src/navigation/perception/ROG-Map/rog_map.hpp

[查看源文件](../../../src/navigation/perception/ROG-Map/rog_map.hpp)

```cpp
#pragma once

#include <filesystem>
#include <memory>

#include "factory/navigation_factory.hpp"

namespace pure::perception {
  /**
   * @brief ROG-Map 原生适配；输入已去畸变、配准到 Map/Odom 的同帧扫描。
   * @note 单实例由感知线程独占；输出快照独立于内核，允许跨线程只读共享。
   *       占据证据不代表地面支撑或可通行性。
   */
  class RogMap final : public core::IOccupancyMap {
  public:
    /** @brief 加载模块默认配置；非空路径用于离线测试和独立工具。 */
    explicit RogMap(const std::filesystem::path& config = {});
    ~RogMap() override;
    RogMap(const RogMap&) = delete;
    RogMap& operator=(const RogMap&) = delete;

    /// @brief 清除占据和 ESDF 历史，保留已加载的配置。
    void init() override;
    /// @brief 由同帧雷达观测触发更新。
    double getFreq() const noexcept override {
      return 0;
    }

    /**
     * @brief 融合一次完整观测，返回原始概率分类的三维网格快照。
     * @throws std::invalid_argument 输入无效、重复或乱序；新定位会话自动清图。
     * @note 失定位观测不融合并重置历史，返回空指针。
     */
    std::shared_ptr<const core::GridMap3D> update(
        const core::TerrainInput& input) override;

    /** @brief 当前已更新区域的水平 ESDF 切片，单位 m，距离存于 intensity。
     * @param z 参考系高度，m；未知体素不输出；未启用 ESDF 时返回空帧。
     * @note 由融合线程调用，输出独立于内核，最多约 20000 点。
     */
    core::PointCloudMap distanceSlice(double z) const override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::perception
```

### src/navigation/perception/M-detector/m_detector.hpp

[查看源文件](../../../src/navigation/perception/M-detector/m_detector.hpp)

```cpp
#pragma once

#include <filesystem>
#include <memory>

#include "factory/navigation_factory.hpp"

namespace pure::perception {
  /**
   * @brief M-detector 球面深度历史、遮挡事件及体素聚类的原生产品。
   * @note 连续观测必须来自同一雷达，姿态为扫描末端雷达位姿。
   *       实例归单一感知线程，失定位或会话变化会清除深度历史。
   */
  class MDetector final : public core::IMotionSegmentation {
  public:
    /// @brief 加载遮挡检测参数，空路径使用仓库 MID360 配置。
    explicit MDetector(const std::filesystem::path& config = {});
    ~MDetector() override;

    /// @brief 清空深度历史并复用已加载的配置。
    void init() override;
    /// @brief 按配准扫描到达事件更新。
    double getFreq() const noexcept override {
      return 0;
    }

    /**
     * @brief 分割运动回波，保留输入坐标、强度和时间。
     * @throws std::invalid_argument 扫描身份、点、姿态或时间顺序不合法。
     * @note 深度历史尚未形成时可以返回完整的空扫描。
     */
    core::PointCloudMap movingPoints(const core::TerrainInput& input) override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::perception
```

### src/navigation/perception/terrain/dynamic_tracker.hpp

[查看源文件](../../../src/navigation/perception/terrain/dynamic_tracker.hpp)

```cpp
#pragma once
#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <unordered_map>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::perception {
  /// @brief 动态航迹确认策略。
  enum class ConfirmationMode : std::uint8_t {
    kLegacy,   ///< 旧版两帧差分确认，用于复现早期静态误检基线。
    kCurrent,  ///< 当前三帧连续速度一致确认。
    kWindow    ///< 候选航迹窗口回归、净位移与方向一致性确认。
  };

  /// @brief 候选航迹确认窗口内的单次聚类观测。
  struct MotionObservation {
    core::Timestamp stamp_ns{0};                         ///< 观测时刻，ns。
    Eigen::Vector2d center_xy{Eigen::Vector2d::Zero()};  ///< 水平聚类质心，m。
    double radius_m{0};          ///< 聚类包围球半径，m。
    std::size_t point_count{0};  ///< 聚类点数。
  };

  /// @brief 候选航迹及其窗口运动证据缓存。
  struct TrackCandidate {
    std::deque<MotionObservation> observations;  ///< 按时间递增的观测序列。
    int consecutive_hits{0};                     ///< 连续关联成功次数。
    double displacement_m{0};                    ///< 净位移 D，m。
    double direction_consistency{0};  ///< 方向一致性 C=D/max(L,eps)。
    double regression_rms_m{0};       ///< 线性拟合残差 RMS，m。
  };

  /// @brief 滑窗运动证据评估结果。
  struct MotionEvidence {
    Eigen::Vector2d velocity_mps{
        Eigen::Vector2d::Zero()};     ///< 最小二乘 XY 速度，m/s。
    double duration_s{0};             ///< 观测首尾时间跨度，s。
    double displacement_m{0};         ///< 累计净位移 D，m。
    double path_length_m{0};          ///< 累计路径长度 L，m。
    double direction_consistency{0};  ///< 方向一致性 C=D/max(L,eps)。
    double regression_rms_m{0};       ///< 拟合残差 RMS，m。
    bool confirmed{false};            ///< 是否同时满足全部确认门限。
  };

  /// @brief 可选历史稳定静态体素支持率参数，用于消融静态轮廓假航迹。
  struct StaticSupportOptions {
    bool enabled{false};            ///< 是否启用静态体素支持率抑制。
    double resolution_m{0.10};      ///< 静态体素边长，m。
    int min_observation_frames{5};  ///< 体素成为稳定静态体素所需帧数。
    double min_duration_s{1.0};     ///< 稳定体素所需最短跨时，s。
    double support_ratio{0.85};     ///< 抑制新生航迹的支持率阈值。
    double local_radius_m{15.0};    ///< 参与背景统计的局部半径，m。
  };

  /// @brief 基于点云聚类的动态障碍跟踪参数。
  struct DynamicTrackerOptions {
    double cluster_resolution_m{0.25};  ///< 聚类栅格边长，m。
    double min_speed_mps{0.15};      ///< 水平速度低于该值按静态环境处理，m/s。
    double max_speed_mps{5.0};       ///< 水平单步速度上限，m/s。
    double association_gate_m{0.8};  ///< 航迹关联的最大质心距离，m。
    double measurement_noise_m{0.12};  ///< 质心量测噪声标准差，m。
    double process_noise_mps2{0.5};    ///< 加速度过程噪声标准差，m/s²。
    double prediction_valid_s{2.5};    ///< 最后一次观测后的预测期限，s。
    double max_coast_s{0.3};   ///< 航迹丢失后继续输出的短暂滑行时长，s。
    int max_lost_frames{12};   ///< 连续未关联帧数上限。
    int max_static_frames{3};  ///< 已确认航迹低于速度门限的保留帧数。
    int min_confirm_hits{3};   ///< 当前模式下新航迹确认所需连续一致次数。
    double max_object_radius_m{0.6};  ///< 聚类包围球半径上限，超过视为墙体。
    int min_cluster_points{3};        ///< 聚类最少点数，过滤远端墙面离散小簇。
    ConfirmationMode confirmation{
        ConfirmationMode::kCurrent};       ///< 航迹确认策略；缺省保持旧行为。
    double confirmation_window_s{0.8};     ///< 滑窗最长保留时间，s。
    int confirmation_min_hits{3};          ///< 滑窗确认最少观测帧数。
    double confirmation_min_span_s{0.18};  ///< 滑窗确认最短时间跨度，s。
    double confirmation_min_displacement_m{0.09};  ///< 最小净位移，m。
    double direction_consistency_min{0.75};        ///< 最小方向一致性。
    double regression_rms_max_m{0.06};             ///< 最大线性拟合残差，m。
    int max_candidate_count{256};                  ///< 候选航迹数量上限。
    int max_candidate_observations{16};            ///< 单候选保留观测上限。
    double max_frame_gap_s{0.5};          ///< 连续帧最大间隔，超过视为新流，s。
    StaticSupportOptions static_support;  ///< 静态体素支持率消融参数。
  };

  /// @brief 跟踪器诊断计数，供管线统计与实验归档。
  struct DynamicTrackerStats {
    std::uint64_t frames{0};                 ///< 已处理帧数。
    std::uint64_t candidates_created{0};     ///< 新建候选数。
    std::uint64_t candidates_confirmed{0};   ///< 候选转确认数。
    std::uint64_t candidates_suppressed{0};  ///< 静态支持率抑制数。
    std::uint64_t tracks_removed{0};         ///< 删除确认航迹数。
    std::uint64_t resets{0};                 ///< 流中断重置次数。
    std::size_t active_tracks{0};            ///< 当前确认航迹数。
    std::size_t active_candidates{0};        ///< 当前候选航迹数。
  };

  /**
   * @brief 评估候选航迹窗口内的 XY 运动证据。
   * @param[in] candidate 候选航迹观测序列；时间必须严格递增且有限。
   * @param[in] options 确认门限参数。
   * @return 速度、净位移、方向一致性、拟合残差与确认结论。
   * @note 非有限输入、时间回退或零时间跨度直接判为未确认。
   */
  MotionEvidence evaluateMotionEvidence(const TrackCandidate& candidate,
                                        const DynamicTrackerOptions& options);

  /**
   * @brief 配准点云的动态目标聚类、航迹关联与常速度卡尔曼跟踪器。
   * @note 过滤地面、车体及过大的静态聚类，只输出出现帧间运动的目标。
   *       静态结构由地形和占据地图层负责；不提供语义识别、遮挡重识别或
   *       多传感器融合。确认模式可通过配置选择旧版两帧、当前三帧或滑窗
   *       回归；候选航迹不输出给规划器，也不占用公开稳定 track_id。
   *       单实例由感知线程独占，定位会话切换时清空。
   */
  class DynamicTracker {
  public:
    /// @brief 保存参数；非法参数抛 invalid_argument。
    explicit DynamicTracker(DynamicTrackerOptions options = {});

    /**
     * @brief 跟踪全扫描，前景仅加速候选确认，不影响关联、滑行和静态抑制。
     * @param[in] input 同帧世界系点云和底盘状态。
     * @param[in] foreground 可选同帧原始点子集，仅在调用期间借用。
     * @return 已确认的带身份常速度目标。
     */
    std::vector<core::DynamicObstacle> update(
        const core::TerrainInput& input,
        const core::PointCloudMap* foreground = nullptr);

    /// @brief 清空航迹、候选与静态背景，保留参数。
    void reset();

    /// @brief 当前仍保留的确认航迹数量，供诊断和测试；不包含候选。
    std::size_t trackCount() const noexcept {
      return tracks_.size();
    }

    /// @brief 当前候选航迹数量；候选不会输出给规划器。
    std::size_t candidateCount() const noexcept {
      return candidates_.size();
    }

    /// @brief 返回累计诊断计数与当前活跃数量。
    const DynamicTrackerStats& stats() const noexcept {
      return stats_;
    }

  private:
    struct Track {
      std::uint64_t id{0};  ///< 会话内稳定的跟踪身份。
      Eigen::Matrix<double, 6, 1> state{
          Eigen::Matrix<double, 6, 1>::Zero()};  ///< [位置, 速度]，m、m/s。
      Eigen::Matrix<double, 6, 6> covariance{
          Eigen::Matrix<double, 6, 6>::Identity()};  ///< 状态误差协方差。
      double radius_m{0};                            ///< 最近观测包围球半径。
      int hits{0};                                   ///< 连续一致观测次数。
      int lost_frames{0};                            ///< 连续未关联次数。
      int still_frames{0};    ///< 低于速度门限的连续观测帧数。
      bool confirmed{false};  ///< 已通过连续观测确认。
      core::Vec3d confirm_velocity{
          core::Vec3d::Zero()};  ///< 确认序列中上一次速度估计，用于一致性比较。
      core::Timestamp state_stamp_ns{0};     ///< state 对应的预测时刻。
      core::Timestamp observed_stamp_ns{0};  ///< 最近真实观测时刻。
      core::DataHeader observed_header;      ///< 最近观测的消息身份。
      Eigen::Matrix<double, 6, 1> observed_state{
          Eigen::Matrix<double, 6, 1>::Zero()};  ///< 最近观测时刻的后验状态。
    };

    struct CandidateState {
      TrackCandidate candidate;                        ///< 窗口观测与证据字段。
      core::Vec3d last_position{core::Vec3d::Zero()};  ///< 最近三维质心。
      double radius_m{0};                              ///< 最近聚类半径。
      double static_support_ratio{0};                  ///< 最近静态体素支持率。
      bool moving_support{false};            ///< 最近关联的聚类有同帧遮挡证据。
      core::DataHeader observed_header;      ///< 最近观测消息身份。
      core::Timestamp observed_stamp_ns{0};  ///< 最近观测时刻。
    };

    struct Detection {
      bool moving_support{false};       ///< 至少三个不同点且占簇内点数两成。
      core::DynamicObstacle object;     ///< 聚类检测结果。
      std::vector<core::Vec3d> points;  ///< 聚类内有限三维点。
      double static_support_ratio{0};   ///< 历史稳定静态体素支持率。
    };

    struct VoxelKeyHash {
      std::size_t operator()(std::uint64_t key) const noexcept {
        key ^= key >> 33;
        key *= 0xff51afd7ed558ccdULL;
        key ^= key >> 33;
        return static_cast<std::size_t>(key);
      }
    };

    struct VoxelInfo {
      int frames{0};                      ///< 观测到的不同帧数。
      core::Timestamp first_stamp_ns{0};  ///< 首次观测时刻。
      core::Timestamp last_stamp_ns{0};   ///< 最近观测时刻。
    };

    static std::vector<Detection> cluster(const core::TerrainInput& input,
                                          const DynamicTrackerOptions& options,
                                          core::Timestamp valid_until_ns);
    /// @brief 只匹配当前扫描原点，避免邻近的墙面或不同高度的点共享证据。
    static void matchForeground(const core::PointCloudMap& scan,
                                const core::PointCloudMap& foreground,
                                std::vector<Detection>& detections);
    void predict(Track& track, core::Timestamp stamp_ns);
    void updateWithMeasurement(Track& track,
                               const core::DynamicObstacle& measurement,
                               core::Timestamp stamp_ns);
    std::vector<core::DynamicObstacle> output(core::Timestamp now) const;
    /// @brief 两次速度估计方向与大小是否一致，用于航迹确认的去抖。
    bool consistentVelocity(const core::Vec3d& a, const core::Vec3d& b) const;
    /// @brief 执行旧版/当前模式的逐帧差分与航迹更新。
    std::vector<core::DynamicObstacle> updateLegacyOrCurrent(
        const core::TerrainInput& input, const core::DataHeader& header,
        double dt, const std::vector<Detection>& detections,
        core::Timestamp valid_until_ns);
    /// @brief 执行滑窗候选状态机更新。
    std::vector<core::DynamicObstacle> updateWindow(
        const core::TerrainInput& input, const core::DataHeader& header,
        double dt, const std::vector<Detection>& detections,
        core::Timestamp valid_until_ns);
    /// @brief 计算每个检测聚类的历史稳定静态体素支持率。
    void computeStaticSupport(std::vector<Detection>& detections) const;
    /// @brief 查询历史后再把本帧点写入静态体素地图。
    void updateStaticVoxels(const core::TerrainInput& input);
    /// @brief 当前体素是否已达到稳定静态条件。
    bool isStableVoxel(const core::Vec3d& point) const;
    std::uint64_t voxelKey(const core::Vec3d& point) const;

    DynamicTrackerOptions options_;
    core::DataHeader previous_header_;
    std::vector<core::DynamicObstacle> previous_clusters_;
    std::vector<core::DynamicObstacle> last_output_;
    std::vector<Track> tracks_;
    std::vector<CandidateState> candidates_;
    std::unordered_map<std::uint64_t, VoxelInfo, VoxelKeyHash> static_voxels_;
    DynamicTrackerStats stats_;
    std::uint64_t next_track_id_{1};
  };
}  // namespace pure::perception
```

### src/navigation/nav_common/dynamic_forecast.hpp

[查看源文件](../../../src/navigation/nav_common/dynamic_forecast.hpp)

```cpp
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::navigation::detail {
  /// @brief 动态障碍时间轴构造参数。
  struct DynamicPredictionOptions {
    double step_s{0.05};           ///< 预测帧间隔，s。
    double horizon_s{2.0};         ///< 最大预测时长，s。
    double velocity_decay_s{0.0};  ///< 速度指数衰减时间常数，s；0 表示恒速。
    double max_speed_mps{5.0};     ///< 对外预测的速度上限，m/s。
  };

  /// @brief 单个障碍在某个预测时刻的几何状态。
  struct DynamicPredictionObstacle {
    std::size_t source{0};      ///< 对应输入 obstacles 的下标。
    std::uint64_t track_id{0};  ///< 输入跟踪身份；0 表示未提供。
    core::Vec3d position{core::Vec3d::Zero()};  ///< 预测时刻的包围球中心，m。
    core::Vec3d velocity{core::Vec3d::Zero()};  ///< 该时刻的预测速度，m/s。
    double radius_m{0};                         ///< 包围球半径，m。
    bool confirmed{true};                       ///< 是否按运动模型外推。
  };

  /// @brief 一个绝对时刻的预测快照。
  struct DynamicPredictionFrame {
    core::Timestamp stamp_ns{0};                       ///< 预测时刻，ns。
    std::vector<DynamicPredictionObstacle> obstacles;  ///< 与输入同序。
  };

  /**
   * @brief 将感知层的跟踪列表展开为当前帧加未来帧的时间轴。
   * @note 未确认目标只做静态保底；已确认目标按衰减速度外推。时间轴长度
   *       固定为 options.horizon_s；单个障碍超过自身 valid_until_ns 后
   *       冻结在最后外推位置并线性膨胀半径，消费者按障碍逐一处理而不要求
   *       全体覆盖。所有帧与输入障碍保持相同顺序，positionAt() /
   *       radiusAt() 可按时标插值。
   */
  struct DynamicPrediction {
    core::DataHeader header;                     ///< 时间轴起点及其坐标系。
    std::vector<DynamicPredictionFrame> frames;  ///< 当前帧在前，时间递增。
    double step_s{0};                            ///< 名义帧间隔，s。
    double horizon_s{0};                         ///< 实际覆盖时长，s。
    double max_speed_mps{0};  ///< 距离门控使用的障碍最高速度，m/s。
    bool valid{false};        ///< 输入是否完整可信。

    /// @brief 时间轴是否覆盖 [0, time_s]，并允许在该时刻查询。
    bool covers(double time_s) const noexcept {
      return valid && time_s >= 0 && time_s <= horizon_s + 1e-9;
    }

    /**
     * @brief 查询某个障碍在相对时刻 time_s 的包围球中心。
     * @param[in] obstacle 输入障碍下标。
     * @param[in] time_s 相对时间轴起点的秒数，必须被 covers() 覆盖。
     * @param[out] position 预测位置，m。
     * @return 覆盖或下标无效时返回 false，且不修改 position。
     */
    bool positionAt(std::size_t obstacle, double time_s,
                    core::Vec3d& position) const {
      if (!covers(time_s) || frames.empty()
          || obstacle >= frames.front().obstacles.size()) {
        return false;
      }
      const auto target = header.stamp_ns
                        + static_cast<core::Timestamp>(
                              std::llround(time_s * 1e9));
      auto upper = std::lower_bound(
          frames.begin(), frames.end(), target,
          [](const DynamicPredictionFrame& frame, core::Timestamp stamp) {
            return frame.stamp_ns < stamp;
          });
      if (upper == frames.begin()) {
        position = upper->obstacles[obstacle].position;
        return true;
      }
      if (upper == frames.end()) {
        position = frames.back().obstacles[obstacle].position;
        return true;
      }
      const auto& high = *upper;
      const auto& low = *(upper - 1);
      if (high.stamp_ns == low.stamp_ns) {
        position = low.obstacles[obstacle].position;
        return true;
      }
      const double ratio = static_cast<double>(target - low.stamp_ns)
                         / static_cast<double>(high.stamp_ns - low.stamp_ns);
      position = low.obstacles[obstacle].position * (1. - ratio)
               + high.obstacles[obstacle].position * ratio;
      return true;
    }

    /**
     * @brief 查询某个障碍在相对时刻 time_s 的包围球半径。
     * @param[in] obstacle 输入障碍下标。
     * @param[in] time_s 相对时间轴起点的秒数，必须被 covers() 覆盖。
     * @param[out] radius 预测半径，m。
     * @return 覆盖或下标无效时返回 false，且不修改 radius。
     */
    bool radiusAt(std::size_t obstacle, double time_s, double& radius) const {
      if (!covers(time_s) || frames.empty()
          || obstacle >= frames.front().obstacles.size()) {
        return false;
      }
      const auto target = header.stamp_ns
                        + static_cast<core::Timestamp>(
                              std::llround(time_s * 1e9));
      auto upper = std::lower_bound(
          frames.begin(), frames.end(), target,
          [](const DynamicPredictionFrame& frame, core::Timestamp stamp) {
            return frame.stamp_ns < stamp;
          });
      if (upper == frames.begin()) {
        radius = upper->obstacles[obstacle].radius_m;
        return true;
      }
      if (upper == frames.end()) {
        radius = frames.back().obstacles[obstacle].radius_m;
        return true;
      }
      const auto& high = *upper;
      const auto& low = *(upper - 1);
      if (high.stamp_ns == low.stamp_ns) {
        radius = low.obstacles[obstacle].radius_m;
        return true;
      }
      const double ratio = static_cast<double>(target - low.stamp_ns)
                         / static_cast<double>(high.stamp_ns - low.stamp_ns);
      radius = low.obstacles[obstacle].radius_m * (1. - ratio)
             + high.obstacles[obstacle].radius_m * ratio;
      return true;
    }
  };

  /**
   * @brief 由感知层跟踪列表构造时间索引预测。
   * @param[in] obstacles 同一坐标系、会话下的跟踪目标。
   * @param[in] now 当前单调时间，ns；不得早于任一观测时刻。
   * @param[in] options 帧间隔、时长与速度衰减参数。
   * @return 输入非法或预算耗尽时 valid=false；无目标时仍返回有效空时间轴。
   * @note 时间轴长度固定为 options.horizon_s，不再用全体障碍 valid_until_ns
   *       的最小值截断。单个障碍超过自身 valid_until_ns 后冻结在最后外推
   *       位置，半径按 max_speed_mps × 超出时长线性膨胀并设 +0.5 m 上限，
   *       作保守处理；这样一条失联航迹不会拖垮整个预测时域。
   */
  inline DynamicPrediction buildDynamicPrediction(
      const std::vector<core::DynamicObstacle>& obstacles, core::Timestamp now,
      const DynamicPredictionOptions& options = {}) {
    DynamicPrediction result;
    result.header.stamp_ns = now;
    if (!(options.step_s > 0) || !(options.horizon_s > 0)
        || options.step_s > options.horizon_s
        || !std::isfinite(options.velocity_decay_s)
        || options.velocity_decay_s < 0 || !std::isfinite(options.max_speed_mps)
        || options.max_speed_mps <= 0) {
      return result;
    }
    for (const auto& obstacle : obstacles) {
      if (!obstacle.position.allFinite() || !obstacle.velocity.allFinite()
          || !std::isfinite(obstacle.radius_m) || obstacle.radius_m <= 0
          || obstacle.header.stamp_ns > now) {
        return result;
      }
      if (!obstacles.empty()) {
        if (obstacle.header.frame != obstacles.front().header.frame
            || obstacle.header.session != obstacles.front().header.session) {
          return result;
        }
      }
    }
    if (!obstacles.empty()) {
      result.header = obstacles.front().header;
      result.header.stamp_ns = now;
    }
    result.horizon_s = options.horizon_s;
    result.max_speed_mps = options.max_speed_mps;
    result.step_s = options.step_s;
    std::vector<double> times;
    for (double t = 0; t < result.horizon_s - 1e-9; t += options.step_s) {
      times.push_back(t);
    }
    if (times.empty() || result.horizon_s - times.back() > 1e-9) {
      times.push_back(result.horizon_s);
    }
    result.frames.reserve(times.size());
    for (const double time_s : times) {
      DynamicPredictionFrame frame;
      frame.stamp_ns = now
                     + static_cast<core::Timestamp>(std::llround(time_s * 1e9));
      frame.obstacles.reserve(obstacles.size());
      for (std::size_t i = 0; i < obstacles.size(); ++i) {
        const auto& obstacle = obstacles[i];
        const double age = static_cast<double>(now - obstacle.header.stamp_ns)
                         * 1e-9;
        core::Vec3d velocity = core::Vec3d::Zero();
        if (obstacle.confirmed) {
          velocity = obstacle.velocity;
          const double speed = velocity.norm();
          if (speed > options.max_speed_mps) {
            velocity *= options.max_speed_mps / speed;
          }
        }
        // 该障碍最后一次可信外推：观测后 valid_until_ns 为止。之后冻结
        // 位置、膨胀半径，而不是把一条失联航迹当作消失或无限外推。
        const double trusted_window_s = std::max(
            0., static_cast<double>(obstacle.valid_until_ns
                                    - obstacle.header.stamp_ns)
                    * 1e-9);
        const double trusted_s = std::max(
            0., static_cast<double>(obstacle.valid_until_ns - now) * 1e-9);
        const double past_s = std::min(age, trusted_window_s);
        const double extrapolate_s = std::min(time_s, trusted_s);
        const double travel =
            options.velocity_decay_s > 0
                ? options.velocity_decay_s
                      * (1.
                         - std::exp(-extrapolate_s / options.velocity_decay_s))
                : extrapolate_s;
        DynamicPredictionObstacle predicted;
        predicted.source = i;
        predicted.track_id = obstacle.track_id;
        predicted.position = obstacle.position + velocity * (past_s + travel);
        core::Vec3d frame_velocity = core::Vec3d::Zero();
        if (time_s <= trusted_s) {
          frame_velocity =
              velocity
              * (options.velocity_decay_s > 0
                     ? std::exp(-extrapolate_s / options.velocity_decay_s)
                     : 1.);
        }
        predicted.velocity = frame_velocity;
        predicted.radius_m = obstacle.radius_m;
        if (time_s > trusted_s) {
          predicted.radius_m += std::min(
              .5, options.max_speed_mps * (time_s - trusted_s));
        }
        predicted.confirmed = obstacle.confirmed;
        frame.obstacles.push_back(predicted);
      }
      result.frames.push_back(std::move(frame));
    }
    result.valid = !result.frames.empty();
    return result;
  }
}  // namespace pure::navigation::detail
```

### src/navigation/nav_common/runtime/navigation_backend.hpp

[查看源文件](../../../src/navigation/nav_common/runtime/navigation_backend.hpp)

```cpp
#pragma once

#include <filesystem>
#include <functional>
#include <memory>

#include "factory/navigation_factory.hpp"

namespace pure::app {
  /// @brief 雷达与 IMU 的刚性安装位置。
  enum class LidarMount { kChassis, kGimbal };

  /**
   * @brief 定位时刻的底盘到 LIO 跟踪 IMU 的变换及相对运动。
   * @note 按请求时间采样或插值；姿态须归一化，时间采用单调时钟 ns。
   */
  struct TrackingFromBase {
    core::Pose3D pose;  ///< 底盘在 IMU 系中的位姿，位置单位 m。
    core::Vec3d linear_velocity{
        core::Vec3d::Zero()};  ///< IMU 系中的相对线速度，m/s。
    core::Vec3d angular_velocity{
        core::Vec3d::Zero()};  ///< IMU 系中的底盘相对角速度，rad/s。
    core::Timestamp stamp_ns{0},
        valid_until_ns{0};  ///< 采样时间和有效期限，ns。
  };

  /// @brief 自主导航的算法实例与设备标定回调，各阶段独占自己的可变状态。
  struct AutonomousModules {
    std::unique_ptr<core::ITerrain> terrain;     ///< 配准后的地形分析。
    std::unique_ptr<core::IPlan> planner;        ///< 全局规划独立实例。
    std::unique_ptr<core::IPlan> local_planner;  ///< 局部规划独立实例。
    std::unique_ptr<core::IControl> controller;  ///< 周期控制独立实例。
    std::function<core::LocalizationInput(const core::LocalizationInput&)>
        preprocess;  ///< 可选预处理，保留扫描身份和惯性历史。
    std::function<core::NavigationGoal(const core::NavigationState&)>
        decide;  ///< 从位姿生成或刷新任务。
    std::function<core::TerrainInput(const core::LocalizationInput&,
                                     const core::NavigationState&)>
        register_scan;  ///< 同帧去畸变和坐标变换。
    std::function<TrackingFromBase(core::Timestamp, LidarMount)>
        tracking_from_base;  ///< 显式安装配置下自主模式必需，由定位线程调用。
    std::function<std::vector<core::DynamicObstacle>(const core::TerrainInput&)>
        track_obstacles;  ///< 可选动态跟踪器；同帧世界系位置、速度与预测期限。
    core::RobotCapability robot;  ///< 已标定的车体通行能力。
  };

  /// @brief 后端取帧结果；暂时无数据与输入结束必须明确区分。
  enum class NavigationInputStatus { kWaiting, kScan, kFinished };

  /// @brief 导航设备适配表，不要求后端继承应用层基类。
  /// @note next 在 50ms 内返回；所有回调可能并发执行，使用同一单调时钟。
  struct NavigationBackend {
    AutonomousModules modules;  ///< 装配时移动给运行状态，不在工作线程中修改。
    std::function<NavigationInputStatus(core::LocalizationInput&)>
        next;  ///< 同步输入。
    std::function<void(const core::ChassisCommand&)>
        publish;  ///< 有界底盘输出。
  };

  using CreateNavigationBackend = NavigationBackend* (*)(const char*);
  using DestroyNavigationBackend = void (*)(NavigationBackend*);
  /// @brief 可选 pure_nav_read_chassis_motion 导出，由控制线程非阻塞调用。
  /// @note 仅在写入新请求时返回 true；后端负责同步多线程读写。
  using ReadChassisMotion = bool (*)(NavigationBackend*, core::ChassisMotion*);
  using NavigationBackendHandle =
      std::unique_ptr<NavigationBackend,
                      std::function<void(NavigationBackend*)>>;

  /// @brief 载入后端并绑定销毁逻辑，后端释放后才卸载动态库。
  /// @param library_path 导出 pure_nav_create_backend/destroy_backend
  /// 的动态库。
  /// @param config_path 交给后端读取的导航配置。
  /// @param[out] read_chassis_motion 可选模式读取函数，未导出时置空；
  /// 只能在返回的后端句柄存活时调用。
  /// @return 持有设备适配表和动态库生命周期的句柄。
  /// @note 后端需使用相同编译器/C++ ABI 重编译；销毁函数不得抛异常。
  NavigationBackendHandle loadNavigationBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path,
      ReadChassisMotion* read_chassis_motion = nullptr);

}  // namespace pure::app
```

### src/navigation/nav_common/runtime/navigation_runtime.hpp

[查看源文件](../../../src/navigation/nav_common/runtime/navigation_runtime.hpp)

```cpp
#pragma once
#include <filesystem>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "nav_common/decision/goal_command.hpp"
#include "nav_common/runtime/livox_input.hpp"
#include "nav_common/runtime/navigation_backend.hpp"
#include "perception/terrain/dynamic_pipeline.hpp"
#include "perception/terrain/dynamic_tracker.hpp"
#include "recording/auto_recorder.hpp"

namespace pure::app {
  /// @brief 整车坐标反馈来源；旧配置缺省保持 backend 行为。
  enum class FrameSource : std::uint8_t {
    kBackend,   ///< 由外部设备后端提供 tracking_from_base。
    kSentryV5,  ///< 真实串口 v5 上行反馈。
    kSimMcu,    ///< 仿真 SimMcu 统一电控反馈。
  };

  /// @brief 有界调试快照；坐标系和时间分别保留在各消息头中。
  struct NavigationDebugSnapshot {
    core::NavigationState state;                       ///< 最新定位。
    std::shared_ptr<const core::GridMap3D> occupancy;  ///< 三维占据快照。
    std::shared_ptr<const core::GridMap2D> surface;    ///< 当前规划地形。
    core::PointCloudMap esdf;                          ///< ROG-Map 切片。
    core::NavigationGoal goal;            ///< 当前任务，包含 Web 接收回执。
    bool accepts_goals{false};            ///< 当前进程允许接收 Web 任务。
    std::string goal_status{"disabled"};  ///< Web 信箱处理结果。
    core::PointCloudMap map;              ///< 抽样后的地图，最多 20000 点。
    core::PointCloudMap scan;             ///< 当前配准扫描，最多 20000 点。
    core::DataStatus terrain_status{core::DataStatus::kUnavailable};
    std::vector<core::DynamicObstacle> dynamic_obstacles;  ///< 当前跟踪目标。
    core::PointCloudMap m_detector_points;  ///< M-Detector 运动前景点云。
    std::string dynamic_source{"cluster_tracker"};  ///< 动态障碍管线模式。
    core::Trajectory global_route;  ///< 最多 2000 个全局路径点。
    core::Trajectory trajectory;    ///< 最多 2000 个局部轨迹点。
  };

  /// @brief 导航进程的模式、模块选择、文件路径与应用调度频率。
  struct NavigationConfig {
    std::filesystem::path debug_snapshot;  ///< 可选原子 JSON 输出路径。
    bool explicit_mount{
        false};  ///< 是否显式配置安装位置；旧后端直接返回底盘状态。
    LidarMount lidar_mount{LidarMount::kChassis};  ///< 雷达安装位置。
    std::filesystem::path vehicle_file;            ///< 可选整车标定 YAML 路径。
    FrameSource frame_source{FrameSource::kBackend};  ///< 坐标反馈来源。
    bool web_goals{false};                   ///< 自主模式允许 Web 覆盖任务。
    bool occupancy_mapping{true};            ///< 启用 ROG-Map 局部占据建图。
    bool mapping{true};                      ///< 启用建图及退出保存。
    bool autonomous{false};                  ///< 启用自主决策、规划和控制。
    std::string slam_algorithm{"superlio"};  ///< 定位与建图算法名。
    std::string planner_algorithm{"grid_esdf_ego"};  ///< 两级规划使用的算法名。
    std::string controller_algorithm{"omni_pid"};    ///< 控制算法名。
    bool use_m_detector{false};  ///< 跟踪前启用 M-detector 遮挡分割。
    perception::MotionSegmentationMode dynamic_segmentation{
        perception::MotionSegmentationMode::kNone};  ///< 动态障碍分割模式。
    perception::DynamicTrackerOptions
        dynamic_tracker_options;  ///< 聚类跟踪器参数，来自进程配置。
    std::filesystem::path m_detector_config;  ///< 可选 M-detector 配置路径。
    std::filesystem::path prior_map;          ///< 可选先验，自主模式必填。
    std::filesystem::path output_map;         ///< 建图输出，禁止覆盖先验。
    std::filesystem::path backend;            ///< 设备适配动态库路径。
    bool use_livox{false};                    ///< 内置实时 SLAM 输入。
    LivoxInputConfig livox;
    std::vector<std::filesystem::path>
        scans;                             ///< 离线扫描文件，不与实时输入混用。
    double decision_hz{10};                ///< 决策目标频率，Hz。
    double global_planning_hz{5};          ///< 全局规划目标频率，Hz。
    double local_planning_hz{50};          ///< 局部规划目标频率，Hz。
    common::recording::Options recording;  ///< 自动录包配置；目录为空关闭。
  };

  /// @brief 校验导航配置，将文件路径解析为相对配置文件的绝对路径。
  /// @param path 进程配置文件。
  NavigationConfig loadNavigationConfig(const std::filesystem::path& path);

  /// @brief 读取已完成的三维先验地图快照。
  /// @param path XYZ 或 XYZI 文本地图。
  core::PointCloudMap readMap(const std::filesystem::path& path);

  /// @brief 校验地图后原子替换目标文件，失败时保留旧地图。
  /// @param path 输出文件路径。
  /// @param map 完整且至少包含五个有效点的地图。
  void writeMap(const std::filesystem::path& path,
                const core::PointCloudMap& map);

  /// @brief 读取一帧扫描和对应惯性测量历史，拒绝截断或重复记录。
  /// @param path 离线扫描文本文件。
  core::LocalizationInput readScan(const std::filesystem::path& path);

  /// @brief 持有导航算法实例和共享快照，保证异步结果不会覆盖更新的上下文。
  /// @note 每个阶段只有一个调用线程，不同阶段允许并发；保存地图须等待线程退出。
  class NavigationRuntime {
  public:
    /// @brief 在装配线程初始化算法，检查模式、地图与自主模块是否完整。
    /// @param config 已校验的进程配置。
    /// @param slam 用于创建定位算法的工厂。
    /// @param modules 自主算法实例和标定回调，所有权转交运行状态。
    NavigationRuntime(NavigationConfig config,
                      const core::INavigationFactory& slam,
                      AutonomousModules modules = {});

    /// @brief 顺序执行各阶段，供离线调试使用；不能与分阶段调用混用。
    /// @param input 完整同步扫描。
    void process(const core::LocalizationInput& input);

    /// @brief 更新位姿及可选地图，并在失定位时使下游快照失效。
    /// @param input 时间递增的扫描和惯性测量历史。
    core::NavigationState localize(const core::LocalizationInput& input);

    /// @brief 执行可选原始预处理，不依赖定位，禁止改变扫描身份与时间。
    /// @param input 与定位线程共享的只读原始帧。
    core::LocalizationInput preprocess(const core::LocalizationInput& input);

    /// @brief 将同帧预处理结果与位姿汇合，配准后生成地形快照。
    /// @param input 原始或预处理后的扫描。
    /// @param state 该扫描对应的位姿，不能用最近位姿替代。
    void perceive(const core::LocalizationInput& input,
                  const core::NavigationState& state);

    /// @brief 从最新位姿刷新任务，任务变更时清空旧规划结果。
    void decide();

    /// @brief 在独立全局规划实例上更新可复用的几何路线。
    void planGlobal();

    /// @brief 在独立局部规划实例上用最新地形复核路线并更新轨迹。
    void planLocal();

    /// @brief 检查输入有效性后计算底盘命令，无效时返回无效零速。
    /// @param now 与传感器处于同一单调时钟域的时间，ns。
    /// @param dt 距上次控制的时间，s，必须有限且为正。
    core::ChassisCommand control(core::Timestamp now, double dt);

    /// @brief 线程安全地设置下一控制快照的航向策略，可在同一任务内反复调用。
    /// @param motion 合法的运动模式和有符号角速度，执行时受车体能力限制。
    /// @return 自主导航接受请求时为 true，其他情况保留原请求。
    bool setChassisMotion(core::ChassisMotion motion);

    /// @brief 线程安全地读取最近接受的航向策略。
    core::ChassisMotion chassisMotion() const;

    /// @brief 返回控制模块设定的目标频率，Hz；未启用时为零。
    double controllerFrequency() const noexcept;

    /// @brief 返回应用线程数量，含协调线程，不计算法内部线程。
    std::size_t workerCount() const noexcept;

    /// @brief 在快照锁内获取有界副本，允许与算法线程并发调用。
    NavigationDebugSnapshot debugSnapshot() const;

    /// @brief 返回 ROG-Map 三维占据快照；尚无可信观测或失定位时为空。
    std::shared_ptr<const core::GridMap3D> occupancySnapshot() const;

    /// @brief 所有工作线程退出后保存最新地图，导航模式不写文件。
    void saveMap() const;

  private:
    /// @brief 在已持有快照锁时构造一致的规划输入并检查任务有效性。
    bool planningInput(core::PlanningInput& input) const;

    perception::DynamicPipeline dynamic_pipeline_;
    GoalMailbox goal_mailbox_;
    std::string goal_status_{"idle"};
    NavigationConfig config_;
    std::unique_ptr<core::ISlam> slam_;
    AutonomousModules modules_;
    core::PointCloudMap map_;
    core::PointCloudMap debug_scan_;
    core::PointCloudMap debug_m_detector_points_;
    std::unique_ptr<core::IOccupancyMap> occupancy_mapper_;
    std::shared_ptr<const core::GridMap3D> occupancy_;
    std::shared_ptr<const core::GridMap2D>
        surface_;               ///< 仅地形更新时复制，调试线程共享。
    core::PointCloudMap esdf_;  ///< 与占据图同源的距离切片。
    std::uint64_t perception_epoch_{0};

    mutable std::mutex snapshot_mutex_;
    core::NavigationState state_;
    core::TerrainMap terrain_;
    core::NavigationGoal goal_;
    core::Trajectory global_route_;
    core::Trajectory trajectory_;
    core::ChassisMotion chassis_motion_;

    core::Timestamp perception_floor_{
        std::numeric_limits<core::Timestamp>::min()};
    std::uint64_t state_epoch_{0};
    std::uint64_t goal_epoch_{0};
    std::uint64_t terrain_epoch_{0};
  };

}  // namespace pure::app
```

### src/navigation/nav_common/runtime/navigation_recorder.hpp

[查看源文件](../../../src/navigation/nav_common/runtime/navigation_recorder.hpp)

```cpp
#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "data/nav_ds.hpp"
#include "recording/auto_recorder.hpp"

namespace pure::app {
  struct NavigationDebugSnapshot;

  /**
   * @brief 将导航进程和仿真共用的状态、控制、规划与传感器数据写入 MCAP。
   * @note
   * - 只注册主题并转发到 AutoRecorder；自动开始/停止由其中根据车速决定；
   * - 点云、地图和 ESDF 只在录制已开始后序列化，避免静止空闲时复制大数组；
   * - 状态、命令、事件、目标和轨迹摘要会进入开始前的内存预录；
   * - 类本身线程安全，允许输入、控制与调试快照线程并发调用。
   */
  class NavigationRecorder {
  public:
    /// @brief 按给定触发参数创建录制器；目录为空时禁用。
    explicit NavigationRecorder(common::recording::Options options);
    ~NavigationRecorder();
    NavigationRecorder(const NavigationRecorder&) = delete;
    NavigationRecorder& operator=(const NavigationRecorder&) = delete;

    /// @brief 当前配置是否启用了目录输出。
    bool enabled() const;
    /// @brief 当前是否正在写 MCAP 文件。
    bool recording() const;
    /// @brief 返回底层录制器状态。
    common::recording::Status status() const;
    /// @brief 返回已完成的 MCAP 文件。
    std::vector<std::filesystem::path> files() const;
    /// @brief 刷新异步写入队列并完成当前文件。
    void close();
    /// @brief 等待已提交数据写入完成，不关闭当前文件。
    void flush();

    /// @brief 记录定位状态、速度姿态，并用水平速度驱动自动开始/停止。
    void recordState(const core::NavigationState& state);
    /// @brief 记录底盘命令。
    void recordCommand(const core::ChassisCommand& command);
    /// @brief 记录一次原始扫描与随帧惯性测量序列。
    void recordInput(const core::LocalizationInput& input);
    /// @brief 记录当前导航任务。
    void recordGoal(const core::NavigationGoal& goal);
    /// @brief 记录地形摘要、动态障碍物和地形点云。
    void recordTerrain(const core::TerrainMap& terrain,
                       const core::NavigationState& state);
    /// @brief 记录全局路线或局部轨迹及对应点云。
    /// @param[in] trajectory 规划结果。
    /// @param[in] global true 为全局路线，false 为局部轨迹。
    void recordTrajectory(const core::Trajectory& trajectory, bool global);
    /// @brief 记录单帧点云；仅录制期间序列化。
    void recordScan(const core::PointCloudMap& scan);
    /// @brief 记录调试地图点云；仅录制期间序列化。
    void recordMap(const core::PointCloudMap& map);
    /// @brief 记录调试快照中的状态、地图、路线和地形等可用数据。
    void recordSnapshot(const NavigationDebugSnapshot& snapshot);
    /**
     * @brief 记录一条导航事件，并可触发自动开始录制。
     * @param[in] stamp_ns 事件时间，ns。
     * @param[in] type 简短事件类别。
     * @param[in] detail 补充说明，可为空。
     * @param[in] trigger true 表示重要事件，可开始或延长录制。
     */
    void recordEvent(std::int64_t stamp_ns, std::string_view type,
                     std::string_view detail, bool trigger = true);

  private:
    enum class Topic {
      kState,
      kCommand,
      kEvent,
      kGoal,
      kGlobalRoute,
      kLocalTrajectory,
      kTerrain,
      kObstacles,
      kPose,
      kImu,
      kGlobalPoints,
      kLocalPoints,
      kScan,
      kMap,
      kSurface,
      kEsdf,
      kCount
    };

    bool allow(Topic topic, std::int64_t stamp_ns, std::int64_t interval_ns);
    void submitState(const core::NavigationState& state);
    void submitPose(const core::NavigationState& state);
    void recordPointTopic(Topic topic, std::uint16_t channel,
                          const core::PointCloudMap& cloud,
                          const std::string& frame, std::int64_t stamp_ns,
                          std::size_t max_points);
    void recordSurface(const core::GridMap2D& surface, std::int64_t stamp_ns);
    void recordObstacles(const std::vector<core::DynamicObstacle>& obstacles,
                         const core::DataHeader& header);
    void recordImu(const std::vector<core::ImuSample>& samples);
    void submit(std::uint16_t channel, std::int64_t stamp_ns,
                std::string payload);
    std::int64_t wallFromStamp(std::int64_t stamp_ns) const;
    std::int64_t eventStamp(std::int64_t stamp_ns) const;

    common::recording::Options options_;
    common::recording::AutoRecorder auto_recorder_;
    std::uint16_t state_channel_{0};
    std::uint16_t command_channel_{0};
    std::uint16_t event_channel_{0};
    std::uint16_t goal_channel_{0};
    std::uint16_t global_route_channel_{0};
    std::uint16_t local_trajectory_channel_{0};
    std::uint16_t terrain_channel_{0};
    std::uint16_t obstacles_channel_{0};
    std::uint16_t pose_channel_{0};
    std::uint16_t imu_channel_{0};
    std::uint16_t global_points_channel_{0};
    std::uint16_t local_points_channel_{0};
    std::uint16_t scan_channel_{0};
    std::uint16_t map_channel_{0};
    std::uint16_t surface_channel_{0};
    std::uint16_t esdf_channel_{0};

    mutable std::mutex state_mutex_;
    std::array<std::int64_t, static_cast<std::size_t>(Topic::kCount)>
        last_emit_ns_{};
    std::int64_t last_state_stamp_{0};
    core::LocalizationState previous_localization_{
        core::LocalizationState::kInitializing};
    bool has_previous_localization_{false};
    std::uint64_t previous_session_{0};
    std::int64_t wall_offset_ns_{0};
  };
}  // namespace pure::app
```

### src/navigation/nav_common/runtime/livox_input.hpp

[查看源文件](../../../src/navigation/nav_common/runtime/livox_input.hpp)

```cpp
#pragma once

#include <filesystem>
#include "nav_common/runtime/navigation_backend.hpp"

namespace pure::app {
  struct LivoxInputConfig {
    std::filesystem::path driver_config;
    double scan_duration_ms{100};
    double min_range_m{0.5};
    double max_range_m{100};
    double max_imu_gap_ms{50};
    double max_packet_gap_ms{5};
    unsigned point_stride{3};
    // MID360 内置 IMU 与雷达轴平行；此适配器以 IMU 坐标系作为 base。
  };

  // 只负责 SLAM 输入，不提供自主导航/底盘输出。等待驱动先创建共享内存。
  NavigationBackendHandle makeLivoxInput(const LivoxInputConfig& config);
}  // namespace pure::app
```

### src/navigation/nav_common/decision/goal_command.hpp

[查看源文件](../../../src/navigation/nav_common/decision/goal_command.hpp)

```cpp
#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "data/nav_ds.hpp"

namespace pure::app {
  /**
   * @brief Web 原子任务信箱的单线程读取器；首次接管后过期/损坏保持停车。
   * @note 仅决策线程调用；请求文件最多 4096 字节，时间使用主机墙钟 ms。
   */
  class GoalMailbox {
  public:
    /** @brief 仅接受本读取器创建后签发的新任务，防止进程重启重放。 */
    GoalMailbox();
    /** @brief 使用指定 Unix 毫秒启动水位，供确定性测试及仿真调用。 */
    explicit GoalMailbox(std::int64_t minimum_issue_ms);
    /**
     * @brief 读取并校验目标请求，无请求且从未接管时返回 nullopt。
     * @param path 固定信箱路径，通常为 snapshot 路径加 .goal.json。
     * @param state 当前定位，目标必须匹配其 session/frame。
     * @param wall_ms 当前 Unix 毫秒。
     * @param now_ns 当前主机单调时间，用于目标消息期限。
     * @return 已接管时返回 GoTo 或 Hold，不自动恢复旧决策目标。
     */
    std::optional<core::NavigationGoal> poll(const std::filesystem::path& path,
                                             const core::NavigationState& state,
                                             std::int64_t wall_ms,
                                             core::Timestamp now_ns);
    /**
     * @brief 读取并校验底盘运动模式请求（<snapshot>.motion.json），独立于目标。
     * @param path 固定运动模式信箱路径，通常为 snapshot 路径加 .motion.json。
     * @param state 当前定位，请求必须匹配其 session/frame。
     * @param wall_ms 当前 Unix 毫秒。
     * @return 有新合法切换请求时返回对应 ChassisMotion，否则返回 nullopt。
     */
    std::optional<core::ChassisMotion> pollMotion(
        const std::filesystem::path& path, const core::NavigationState& state,
        std::int64_t wall_ms);
    /** @brief 返回最近请求结果，供调试快照显示。 */
    const std::string& status() const noexcept {
      return status_;
    }

  private:
    std::int64_t minimum_issue_ms_;
    std::uint64_t last_id_{0};
    std::uint64_t last_motion_id_{0};
    std::optional<core::NavigationGoal> active_;
    std::int64_t expires_ms_{0};
    std::string status_{"idle"};
  };
}  // namespace pure::app
```

### src/navigation/controller/mpc_controller/mpc.hpp

[查看源文件](../../../src/navigation/controller/mpc_controller/mpc.hpp)

```cpp
#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "data/type_alias.hpp"

namespace pure::controller::mpc {
  /** @brief 全向底盘线性 MPC 参数；时间单位 s，状态为世界系 x/y/yaw。 */
  struct Options {
    int horizon{20};              ///< 预测步数，[2,100]。
    int iterations{120};          ///< HPIPM 迭代上限，[1,2000]。
    double step_s{0.05};          ///< 模型固定离散步长。
    double position_weight{15};   ///< 平面位置误差权重。
    double heading_weight{4};     ///< 连续航向误差权重。
    double velocity_weight{0.2};  ///< 参考速度误差权重。
    double slew_weight{0.5};      ///< 相邻输入差权重。
    double terminal_weight{3};    ///< 终端状态权重倍数。
    double tolerance{1e-5};       ///< KKT 残差容差的上限。
  };

  /** @brief 模型参考点；pose=(x,y,连续 yaw)，velocity=(vx,vy,wz)。 */
  struct Reference {
    core::Vec3d pose{core::Vec3d::Zero()};
    core::Vec3d velocity{core::Vec3d::Zero()};
  };

  /** @brief 一次优化结果；速度为世界系，predicted 不含初始状态。 */
  struct Solution {
    bool valid{false};
    core::Vec3d velocity{core::Vec3d::Zero()};
    std::vector<core::Vec3d> predicted;
    double residual{0};  ///< KKT 残差各分量无穷范数的最大值。
  };

  /**
   * @brief 通过 acados 求解凸二次全向速度跟踪问题，实例非线程安全。
   * @note x[k+1]=x[k]+dt*u[k]。平移速度受内接多边形约束，角速度受区间约束。
   *       保留上一条速度命令计算变化量，失败时清零。
   */
  class Solver {
  public:
    /** @brief 校验参数，非法参数抛 std::invalid_argument。 */
    explicit Solver(Options options = {});
    /** @brief 释放 acados 问题及求解器内存。 */
    ~Solver();
    /** @brief 清除上一控制量，用于重置、换任务及拒绝输入。 */
    void reset();
    /** @brief 切换航向策略时清除角速度历史，保留平移控制量。 */
    void resetHeading();
    /**
     * @brief 求解 horizon 个参考点的约束跟踪。
     * @param initial 世界系平面状态，航向须与参考连续展开。
     * @param reference 恰好 horizon 个参考点，所有值须有限。
     * @param max_speed 平移速度上限，m/s，必须正且有限。
     * @param max_yaw_rate 角速度上限，rad/s，必须正且有限。
     * @param fixed_yaw_rate 小陀螺预测域内的角速度，rad/s，须在上限内。
     */
    Solution solve(const core::Vec3d& initial,
                   const std::vector<Reference>& reference, double max_speed,
                   double max_yaw_rate,
                   std::optional<double> fixed_yaw_rate = std::nullopt);

  private:
    struct Problem;
    Options options_;
    std::unique_ptr<Problem> normal_problem_;
    std::unique_ptr<Problem> spin_problem_;
    core::Vec3d previous_{core::Vec3d::Zero()};
  };
}  // namespace pure::controller::mpc
```

### src/ui/debug_snapshot.hpp

[查看源文件](../../../src/ui/debug_snapshot.hpp)

```cpp
#pragma once

#include <filesystem>
#include <optional>
#include <string>

#include "data/nav_ds.hpp"

namespace pure::ui {
  /** @brief 具有实际变换来源的坐标系；pose 表达于导航参考系。 */
  struct DebugFrame {
    std::string name;   ///< ASCII 坐标系名。
    core::Pose3D pose;  ///< 相对快照参考系的完整刚体位姿，m。
  };
  /** @brief 模块运行结果事件，供 Web 与本地 RViz 日志栏实时展示。 */
  struct DebugEvent {
    std::int64_t timestamp_ms{0};  ///< Unix 毫秒时间戳。
    std::string level{"INFO"};     ///< 日志等级文本。
    std::string component;         ///< 所属模块名。
    std::string message;           ///< 操作执行结果说明。
  };

  /** @brief 可选导航调试层；占据快照只序列化至多 20000 个已占据体素。 */
  struct SnapshotExtras {
    std::shared_ptr<const core::GridMap3D> occupancy;  ///< 只读三维占据。
    core::NavigationGoal goal;                         ///< 已接收的导航任务。
    bool accepts_goals{false};            ///< 自主模式且启用信箱时为 true。
    std::string goal_status{"disabled"};  ///< ASCII 固定状态标识。
    std::shared_ptr<const core::GridMap2D> surface;  ///< 实际规划地形。
    core::PointCloudMap esdf;  ///< ROG-Map 水平切片，intensity 为有符号距离 m。
    std::vector<DebugFrame> frames;  ///< 已知变换，不伪造缺失坐标系。
    core::PointCloudMap scan{};      ///< 当前配准扫描，已抽样。
    std::vector<core::DynamicObstacle>
        dynamic_obstacles{};                  ///< 已确认的动态障碍物航迹。
    core::PointCloudMap m_detector_points{};  ///< M-Detector 运动前景点云。
    std::string dynamic_source{"cluster_tracker"};  ///< 动态障碍管线模式。
    double robot_length_m{0.62};                    ///< 车体包络长度，m。
    double robot_width_m{0.62};                     ///< 车体包络宽度，m。
    double robot_height_m{0.48};                    ///< 车体包络高度，m。
    std::vector<DebugEvent> events{};               ///< 近期模块运行结果事件。
    /**
     * @brief 仿真状态采样时刻映射到主机单调时钟的时间，单位 ns。
     * 未设置时按实车约定直接使用 state.header.stamp_ns。
     */
    std::optional<core::Timestamp> state_steady_ns{};
  };
  /**
   * @brief 原子发布版本 1 JSON 调试快照；失败抛异常且保留旧文件。
   * @param path 输出路径，父目录自动创建；每个路径只允许一个发布者。
   * @param state 定位状态，时间、会话等 64 位标识以字符串传输。
   * @param map 已抽样点云。
   * @param global_route 全局路径。
   * @param trajectory 局部轨迹。
   * @param extras 可选占据层和任务状态。
   * @note 仅用于观测，不构成控制接口；调用方负责限制频率和输入大小。
   */
  void writeDebugSnapshot(const std::filesystem::path& path,
                          const core::NavigationState& state,
                          const core::PointCloudMap& map,
                          const core::Trajectory& global_route,
                          const core::Trajectory& trajectory,
                          const SnapshotExtras& extras = {});
}  // namespace pure::ui
```

### src/core/data/simulation_ds.hpp

[查看源文件](../../../src/core/data/simulation_ds.hpp)

```cpp
#pragma once

#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 仿真真值，时间独立于主机时钟，不可直接作导航消息时间戳。
  struct SimulationState {
    double time_s{0};  ///< 仿真世界时间，s。
    Pose3D pose;  ///< 受控刚体在世界系中的位姿；Gazebo Sim / Ignition 为 chassis link。
    Vec3d linear_velocity{Vec3d::Zero()};   ///< 世界系速度，m/s。
    Vec3d angular_velocity{Vec3d::Zero()};  ///< 世界系角速度，rad/s。
  };

}  // namespace pure::core
```

### src/core/factory/simulation_factory.hpp

[查看源文件](../../../src/core/factory/simulation_factory.hpp)

```cpp
#pragma once

#include "data/simulation_ds.hpp"
#include "factory/abstract.hpp"

namespace pure::core {
  /// @brief 同步仿真产品的物理引擎后端。
  enum class SimulationBackend : std::uint8_t {
    kGazeboClassic, kGazeboSim, kIgnitionGazebo, kMujoco
  };

  /// @brief 同步仿真产品，所有方法由同一装配/调度线程串行调用。
  class ISimulation : public IProduct {
  public:
    virtual SimulationBackend backend() const noexcept = 0;
    /// @brief init 加载并重置世界；start 允许推进，重复调用保持运行。
    virtual void start() = 0;
    /// @brief 暂停推进并清除速度命令；可重复调用。
    virtual void stop() noexcept = 0;
    virtual bool running() const noexcept = 0;
    /// @brief 推进一个物理步并返回真值；未运行时抛 logic_error。
    virtual SimulationState step() = 0;
    /// @brief 读取真值；init 之前抛 logic_error。
    virtual SimulationState state() const = 0;
    /// @brief 设置持续的车体系线/角速度目标；stop/init 清除，数值须有限。
    virtual void setVelocity(const Vec3d& linear, const Vec3d& angular) = 0;
  };

  class ISimulationFactory : public ITypedFactory<ISimulation> {};

  template <typename Product>
  using SimulationFactory = ConcreteFactory<Product, ISimulationFactory>;
}  // namespace pure::core
```

### src/simulation/simulation.hpp

[查看源文件](../../../src/simulation/simulation.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "backends/gazebo_sim/rotor_control.hpp"
#include "backends/gazebo_sim/scenario_control.hpp"
#include "factory/simulation_factory.hpp"

namespace pure::simulation {
  /// @brief Gazebo 后端共用的同步仿真配置。
  struct SimulationConfig {
    std::filesystem::path world;  ///< 解析后的世界 SDF 文件路径。
    std::string model{"robot"};   ///< 被控制的模型名称。
    double step_size_s{0.001};    ///< 物理步长，单位秒。
    std::string backend{
        "gazebo_classic"};      ///< gazebo_classic、gazebosim 或 ignition。
    double base_height_m{.15};  ///< 模型原点到足底的垂直距离，单位 m。
    std::string chassis_link{
        "chassis"};              ///< 受控底盘 link 名，不隐式选取云台。
    bool render_sensors{false};  ///< 启用 GPU 雷达/相机，需要 Ogre2 渲染环境。
    std::string lidar_link;  ///< Gazebo Sim 扫描原点 link；空时使用虚拟挂载。
    std::string lidar_mount{"chassis"};  ///< 雷达物理挂载：chassis | gimbal。
    std::string lidar_scan_pattern{
        "non_repetitive"};  ///< Mid-360 扫描模式：non_repetitive | repetitive。
    std::filesystem::path
        vehicle_frames;  ///< 可选 SDF 一致的整车标定 YAML 路径。
    double length_m{.5};
    double width_m{.4};
    double height_m{.3};
    double max_yaw_rate_rps{
        8.0};                 ///< 仿真底盘最大角速度上限（含小陀螺），rad/s。
    ScenarioConfig scenario;  ///< 可选动态目标场景；默认关闭兼容旧配置。
    std::vector<RotorSpec> rotors;  ///< 可选物理关节旋转目标（前哨/能量机关）。
  };

  using GazeboClassicConfig = SimulationConfig;
  using GazeboSimConfig = SimulationConfig;
  using IgnitionGazeboConfig = SimulationConfig;
  using MujocoConfig = SimulationConfig;

  /// @brief 默认原场地 Gazebo Sim 配置的绝对路径。
  std::filesystem::path defaultConfigPath();
  /// @brief 严格校验配置及世界文件路径，不初始化 Gazebo。
  GazeboClassicConfig loadConfig(
      const std::filesystem::path& path = defaultConfigPath());
  /// @brief 校验世界文件、模型名、步长和足底偏移；不加载物理世界。
  void validateConfig(const GazeboClassicConfig& config);
  /// @brief 当前构建是否包含 Gazebo Sim SDK。
  bool gazeboSimAvailable() noexcept;
  /// @brief 当前构建是否包含 Ignition Gazebo 6 (Fortress) SDK。
  bool ignitionGazeboAvailable() noexcept;
  bool gazeboClassicAvailable() noexcept;
  /// @brief 当前构建是否包含 MuJoCo SDK。
  bool mujocoAvailable() noexcept;
  /// @brief 从已校验的配置快照创建原生仿真工厂。
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const SimulationConfig& config);
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const std::filesystem::path& path = defaultConfigPath());
}  // namespace pure::simulation
```

### src/simulation/backends/gazebo_classic/gazebo_classic.hpp

[查看源文件](../../../src/simulation/backends/gazebo_classic/gazebo_classic.hpp)

```cpp
#pragma once

#include "data/nav_ds.hpp"
#include "simulation/simulation.hpp"

namespace pure::simulation {
  /// @brief 进程内无 GUI Gazebo Classic 11 产品；每进程仅能初始化一个实例。
  /// @note 直接施加模型速度，适合运动学验证，不模拟电机/轮胎控制器。
  class GazeboClassic final : public core::ISimulation {
  public:
    explicit GazeboClassic(GazeboClassicConfig config);
    ~GazeboClassic() override;
    void init() override;
    double getFreq() const noexcept override;
    core::SimulationBackend backend() const noexcept override;
    void start() override;
    void stop() noexcept override;
    bool running() const noexcept override;
    core::SimulationState step() override;
    core::SimulationState state() const override;
    void setVelocity(const core::Vec3d& linear,
                     const core::Vec3d& angular) override;

    /**
     * @brief 用 Classic 物理射线生成瞬时三维雷达扫描，坐标为世界 Map 系。
     * @param header 主机单调时间和会话，frame 必须为 Map。
     * @note 360 方位 × 16 俯仰通道，0.4–20 m；挂载在 base 上方 0.35 m。
     *       无滚动扫描畸变或随机噪声，仅仿真线程调用。
     */
    core::PointCloudMap lidar(const core::DataHeader& header) const;
    /**
     * @brief 在固定 [-8,8)² 区域用竖直物理射线查询 0.2 m 地形真值。
     * @param header 主机时间、会话和 Map 参考系。
     * @note 面向平地测试场；高差 >0.08 m、坡度 >0.15 rad 或未知均阻塞。
     *       明确属于仿真真值适配，不能替代实车地形估计。
     */
    core::TerrainMap terrainTruth(const core::DataHeader& header) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  using GazeboClassicFactory = core::SimulationFactory<GazeboClassic>;
}  // namespace pure::simulation
```

### src/simulation/backends/gazebo_sim/gazebo_sim.hpp

[查看源文件](../../../src/simulation/backends/gazebo_sim/gazebo_sim.hpp)

```cpp
#pragma once

#include <optional>

#include "data/autoaim_ds.hpp"
#include "data/nav_ds.hpp"
#include "simulation/simulation.hpp"

namespace pure::simulation {
  /// @brief 单次雷达扫描的来源信息，用于识别重复 GPU 帧。
  struct LidarScanMeta {
    bool from_gpu{false};              ///< 是否来自渲染 GPU 雷达。
    double source_time_s{0.0};         ///< 原始 Gazebo 消息时间戳，s。
    std::uint64_t source_sequence{0};  ///< 接收回调递增序号，0 表示无。
    bool instantaneous_scan{true};     ///< 是否为瞬时快照扫描。
    double subscan_time_bias_s{0.0};   ///< 子扫描合成时间偏置，s；瞬时为 0。
    bool local_frame{false};           ///< 输出点云是否位于雷达局部坐标系。
  };

  /// @brief 独立于导航状态的底盘/云台物理反馈，用于控制诊断。
  struct RobotControlState {
    std::vector<std::pair<std::string, core::Pose3D>>
        frames;                    ///< 实际物理坐标及投影/参考坐标的世界位姿。
    std::string chassis_link;      ///< 实际受控 link 名。
    std::string canonical_link;    ///< 模型 canonical link 名，仅用于诊断。
    double gimbal_yaw_rad{0};      ///< 云台相对底盘的 yaw 关节角，rad。
    double gimbal_pitch_rad{0};    ///< 云台 pitch 关节角，rad。
    double gimbal_yaw_vel_rps{0};  ///< 大 Yaw 关节角速度，rad/s。
    double gimbal_pitch_vel_rps{0};      ///< Pitch 关节角速度，rad/s。
    double gimbal_roll_rad{0};           ///< Roll 关节角，rad（四轴夹具）。
    double gimbal_roll_vel_rps{0};       ///< Roll 关节角速度，rad/s。
    double gimbal_small_yaw_rad{0};      ///< 小 Yaw 关节角，rad（四轴夹具）。
    double gimbal_small_yaw_vel_rps{0};  ///< 小 Yaw 关节角速度，rad/s。
    bool has_roll{false};                ///< 模型存在 Roll 关节。
    bool has_small_yaw{false};           ///< 模型存在小 Yaw 关节。
    core::Pose3D lidar_imu_pose;  ///< front_mid360_imu 世界位姿（含安装偏移）。
    core::Vec3d lidar_imu_linear_velocity{
        core::Vec3d::Zero()};  ///< 雷达 IMU 原点世界线速度，m/s。
    core::Vec3d lidar_imu_angular_velocity{
        core::Vec3d::Zero()};  ///< 雷达 IMU 世界角速度，rad/s。
    core::Quaterniond lidar_imu_orientation{
        core::Quaterniond::Identity()};  ///< 雷达刚体 IMU 世界姿态。
    core::Quaterniond chassis_imu_orientation{
        core::Quaterniond::Identity()};  ///< 底盘 IMU 世界姿态。
    core::Vec3d chassis_imu_angular_velocity{
        core::Vec3d::Zero()};   ///< 底盘 IMU 角速度（IMU 系），rad/s。
    bool has_lidar_imu{false};  ///< 存在可用的 front_mid360 刚体 IMU。
    core::Vec3d chassis_force{core::Vec3d::Zero()};  ///< 底盘坐标系驱动力，N。
    double chassis_torque_nm{0};  ///< 底盘 yaw 驱动力矩，N·m。
  };
  /**
   * @brief 进程内 Gazebo Sim 8 同步仿真产品，所有方法由同一线程串行调用。
   * @note
   * 底盘速度环对指定 chassis link 施力，云台独立关节伺服。
   */
  class GazeboSim final : public core::ISimulation {
  public:
    /// @brief 保存并校验配置，init 前不加载世界。
    explicit GazeboSim(GazeboSimConfig config);
    ~GazeboSim() override;
    /// @brief 加载或重置世界，推进一步创建实体；缺少 SDK 或不支持的几何抛异常。
    void init() override;
    /// @brief 物理推进频率，单位 Hz。
    double getFreq() const noexcept override;
    /// @brief 返回 Gazebo Sim 后端类型。
    core::SimulationBackend backend() const noexcept override;
    /// @brief 允许同步推进；须先 init。
    void start() override;
    /// @brief 停止推进并清除速度目标，可重复调用。
    void stop() noexcept override;
    /// @brief 是否允许调用 step。
    bool running() const noexcept override;
    /// @brief 推进一步并读取真值；未启动时抛 logic_error。
    core::SimulationState step() override;
    /// @brief 读取最近真值；未初始化时抛 logic_error。
    core::SimulationState state() const override;
    /// @brief 设置车体系速度目标，单位 m/s、rad/s；拒绝非有限值。
    void setVelocity(const core::Vec3d& linear,
                     const core::Vec3d& angular) override;

    /// @brief 设置独立云台相对角度目标，单位 rad；pitch 限制为模型关节范围。
    void setGimbal(double yaw_rad, double pitch_rad);
    /// @brief 开启云台世界系航向保持（小陀螺时以 1 kHz 前馈反旋稳像）。
    void setGimbalWorldYawHold(double world_yaw_rad, double pitch_rad,
                               double max_joint_rate_rps = 12.0);
    /// @brief 返回底盘/云台最近物理反馈；初始化前抛 logic_error。
    RobotControlState controlState() const;
    /// @brief 按传感器键读取仿真 IMU
    /// 样本（lidar_imu/chassis_imu），按时间递增。
    /// @param[in] sensor_key "lidar_imu"（别名 front_mid360_imu）或
    /// "chassis_imu"。
    /// @return 最近约 2 s 的 IMU 样本副本；未知键返回空。
    std::vector<core::ImuSample> imuSamples(
        const std::string& sensor_key = "lidar_imu") const;
    /**
     * @brief 输出雷达局部坐标系原始扫描，不使用世界真值投影点云。
     * @param[in] header 应用层采样时间与会话；输出 header.frame 固定为 kLidar。
     * @param[out] meta 可选扫描来源与瞬时/局部系诊断。
     * @return 完整本地扫描；GPU 帧缺失/过期或参数非法时返回空。
     * @note GPU 路径直接把 LaserScan 球坐标转为雷达局部笛卡尔点；CPU 回退
     *       通过静态 SDF
     * 射线求交后在雷达局部系按方向×距离输出，不泄露世界位姿。
     */
    std::optional<core::LidarScan> rawScan(const core::DataHeader& header,
                                           LidarScanMeta* meta = nullptr) const;
    /// @brief 设置四轴测试夹具四关节目标角，rad；不存在的轴忽略。
    void setFourAxisGimbal(double big_yaw_rad, double roll_rad,
                           double small_yaw_rad, double pitch_rad);
    /// @brief 返回 ScenarioControl 记录的目标物理真值；未配置时为空。
    std::vector<ActorTruth> actorTruth() const;
    /// @brief 返回物理旋转关节的理论/实测角度、速度及子链路位姿。
    std::vector<RotorFeedback> rotorFeedback() const;

    /** @brief 最近的真实 Gazebo 相机帧；无渲染、无帧或超过 0.3 s 返回空。
     * @param header 主机时间和会话；输出采用 Camera 系并保留传感器帧序号。
     */
    std::optional<core::Image> camera(const core::DataHeader& header) const;
    /// @brief 当前是否启用了真实渲染传感器。
    bool rendersSensors() const noexcept;
    /// @brief 返回构造时校验过的配置快照，用于诊断输出。
    const GazeboSimConfig& config() const noexcept;
    /// @brief 返回世界模型中首个相机传感器的水平视场角，rad。
    double cameraHorizontalFovRad() const noexcept;
    /**
     * @brief 用静态 SDF 碰撞几何射线生成瞬时三维雷达扫描，坐标为世界 Map 系。
     * @param header 主机单调时间和会话，frame 必须为 Map。
     * @param nonstatic_returns 可选动态回波输出；CPU 静态 SDF 射线不产生动态
     *        回波，因此成功路径返回 complete 空集；渲染传感器路径无法区分
     *        静态与动态回波，返回的 complete 为 false。
     * @note 360 方位 × 16 俯仰通道，0.4–20 m；优先使用配置 lidar_link
     * 的物理位姿，未指定时挂载在 base 上方 0.35 m。
     *       无滚动扫描畸变或随机噪声，仅仿真线程调用。
     */
    core::PointCloudMap lidar(const core::DataHeader& header,
                              core::PointCloudMap* nonstatic_returns = nullptr,
                              LidarScanMeta* meta = nullptr) const;
    /**
     * @brief 在场地碰撞包围盒内用竖直射线查询 0.2 m 地形真值。
     * @param header 主机时间、会话和 Map 参考系。
     * @note 覆盖范围由物理几何确定，单轴最多 1024 格；法向识别连续坡面，坡度
     * >0.15 rad、未知和洞口均不直接放行。
     * 明确属于仿真真值适配，不能替代实车地形估计。
     */
    core::TerrainMap terrainTruth(const core::DataHeader& header) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  /// @brief 为每次创建提供独立 Gazebo Sim 产品的类型化工厂。
  using GazeboSimFactory = core::SimulationFactory<GazeboSim>;
}  // namespace pure::simulation
```
