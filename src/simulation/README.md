# guganav 仿真迁移与原生 C++ 控制

默认世界仍为用户原先使用的 **RMUL 2026**。本模块保留原世界、机器人、传感器和
坐标参数，使用 Gazebo Sim 8（Harmonic）原生 C++ Server/System；不引入原 ROS
导航栈，不复制其先验点云、二维地图或 costmap 加载逻辑。

资源目录与维护规则见 [仿真静态资源目录](../../assets/docs/guides/SIMULATION_ASSETS.md)。

## 目录结构

仿真模块按“公共入口、后端、适配桥、共享构造”分层，避免不同引擎和上层
导航/自瞄代码混在同一目录：

```text
src/simulation/
  simulation.hpp / factory.cpp   # 仿真配置、能力查询与工厂入口
  backends/gazebo_sim/           # Gazebo Sim 8 产品、物理控制、GPU 雷达与真值射线
  backends/gazebo_classic/       # Gazebo Classic 11 产品
  backends/ignition/             # Ignition Gazebo 6（Fortress）产品
  backends/mujoco/               # MuJoCo 产品
  bridge/                        # 与导航/自瞄闭环连接的适配层
  common/                        # 多后端共享的数据构造
  cmake/                         # 后端 SDK 探测与开关
  test/                          # C++ 合同测试与运行时脚本测试
```

后端实现只通过 `simulation/simulation.hpp` 暴露的 `SimulationConfig` 和
`core::ISimulation` 参与工厂装配；导航位姿初始化、卡滞恢复和自瞄闭环分别
放在 `bridge/`，不反向依赖具体引擎内部状态。共享头文件统一使用
`simulation/...` 路径包含，便于目录调整后仍保持公共 API 稳定。

## 原 guganav 的完整仿真链路

核对版本为 `4efd9182307130172eac85ebf367ea7eb639b4e3`，源目录
`guga_sim/rmu_gazebo_simulator`、`guga_description` 和 `guga_sim/rmoss_gazebo`。
静态资源按用途存放于 `assets/simulation/`，来源与哈希记录在 `manifest.json`。

1. 上游的 `scripts/simulation.sh` 同时组织 Gazebo 与导航；这个脚本默认 RMUL 2025，
   用户显式选择 RMUL 2026 时将选择传到两侧。单独调用 `bringup_sim.launch.py`
   时，`gz_world.yaml` 的默认值是 RMUL 2026；导航 launch 单独调用默认 RMUC 2025。
   三个入口的默认值不同，不能仅从其中一个推断实际运行场地。
2. `bringup_sim.launch.py` 分别包含 `gazebo.launch.py`、`spawn_robots.launch.py`
   和裁判系统。`gazebo.launch.py` 运行 Fortress / gz version 6，加载世界和指定
   GUI 配置，并桥接仿真时钟。世界中的 Physics、SceneBroadcaster、UserCommands、
   Sensors、Imu 系统分别负责物理、场景同步、实体服务、渲染传感器和惯性传感器。
3. `spawn_robots.launch.py` 实际固定展开 `simulation_robot.sdf.xmacro`，按
   [`spawn_poses.yaml`](../../assets/simulation/reference/spawn_poses.yaml) 生成红蓝两台车。
   同一描述还转换成 URDF 供 robot_state_publisher / RViz 使用，URDF 不是 Gazebo
   的物理模型。原物理生成路径会删除全部机器人 visual 及 LightBarController，
   用来避免 GPU 雷达扫到本车；碰撞、惯量和 sensor 保留。
4. 底盘并非直接接受云台话题。ROS `ChassisController` 接收 `cmd_vel` 后关闭
   FOLLOW_GIMBAL，将底盘坐标系速度发到 `/<robot>/cmd_vel`。
   `MecanumDrive2` 显式查找 `chassis`，计算速度误差并施加世界系力/力矩。
   原代码虽然查询四个轮关节，却没有实现四轮逆运动学或逐轮力控制；相关代码是 TODO。
5. 云台走另一条链路：`GimbalController` 接收云台角度目标，使用 IMU/编码器反馈，
   输出到 `/model/<robot>/joint/gimbal_yaw_joint/cmd_vel` 和 pitch 对应话题。
   Gazebo JointController 执行各自关节速度。原世界角度稳定和底盘跟随云台是额外
   控制模式，不能把它们混进普通导航 `vx/vy/wz` 命令。
6. MID360 的 GPU 雷达由 Sensors/Ogre2 生成扫描及点云，IMU 由 Imu 系统生成；
   相机同样依赖 Sensors。`ros_gz_bridge` 将原生消息桥接到 ROS；后面的传感器转换
   和 ROS 导航接入属于原应用层，本项目不移植其地图使用流程。

## 机器人、场地与安装关系

四种整车都引用 `rm25_example_robot` 宏，通过 RMUA19 底盘/轮子网格、云台、RM21
装甲/裁判模块和传感器组合而成；PB/BUAA 名称主要对应安装参数，并非四套独立 CAD。
资源里还有 RM22 裁判模块、弹丸等辅助模型，不是额外的导航机器人。

| 整车 | chassis / yaw / pitch 高度参数（m） | 实例化的传感器 |
| --- | --- | --- |
| simulation_robot | 0.076 / 0.1376 / 0.16 | A2、MID360+IMU、相机、底盘/云台 IMU |
| pb2025_infantry_robot | 0.1 / 0.054 / 0.263 | 相机、底盘/云台 IMU；未实例化 MID360 |
| pb2025_sentry_robot | 0.077 / 0.026 / 0.355 | MID360+IMU、相机、底盘/云台 IMU |
| buaa2026_sentry_robot | 0.079 / 0.054 / 0.355 | MID360+IMU、相机、底盘/云台 IMU |

世界共九个：RMUL 2024–2027、RMUC 2024–2026、room_207、empty。
**RMUL 2025 是带 JPG 贴图的 DAE**；其余有场地的世界使用 STL 加 SDF 材质。
RMUL 2024 还包含 0.001 缩放和 link 旋转，不能按原顶点的坐标直接取景或射线查询。
empty 是原平面世界。本项目生成一台受控车，`--team red|blue` 选择原出生点；统一启动默认另加一台自瞄目标车，
不包含原两车裁判系统。默认红方出生点为 `(-4.8, 3.5, 0.55)`、yaw=0，
蓝方为 `(4.8, -3.5, 0.55)`、yaw=3.14；empty 使用本项目补充的 `(0,0,0.2)`。

## 材质异常：证据、修正与残余差异

原文件迁入后哈希相同，不足以证明渲染相同。实际对照发现，RMUL 2026 原 STL
法向量长度约为 0.06～117，使用的是未归一化的面法向量。Fortress 与 Harmonic
对这些输入的处理结果不同：Harmonic 的地面出现明显三角面明暗块。
只归一化法向量、保持全部顶点和三角形不变，即可消除这类大幅外观变化。

[`prepareGuganavVisuals.py`](../../scripts/simulation/prepareGuganavVisuals.py) 为 STL 生成视觉副本：

- 原模型 `assets/simulation/models/` 不写入，碰撞仍使用原 URI、原顶点与原缩放。
- 仅视觉 STL 的 12 字节法向量字段归一化，三角形顶点和属性字节保持不变。
- 派生文件位于被 Git 忽略的 `assets/simulation/cache/pure_nav_visuals/`，按源哈希缓存。
  正常构建和启动都会准备缓存，无需额外下载资源或提交重复的大网格。
- DAE 的材质、UV、JPG 路径保持原样；不通过改变颜色拟合法向量错误。
- 2024 资源中的 Classic `Gazebo/Grey` 材质脚本和默认 shader 不能直接加载到
  Harmonic，派生模型使用源文件已有的显式颜色；2024 内置插件文件名也转换为 Sim 8。

实际分别运行本机 Fortress 6、Harmonic 8，使用相同世界、相机、Ogre2、环境光和
背景采集 640×480 图像；相机取景使用真实网格包围盒、缩放与姿态。为比较材质，
场地固定不动；旧 2024 传感器的 Ogre1 改用原 GUI 所使用的 Ogre2。
指标是**整幅 RGB 图像**相对 Fortress 的平均绝对差（0～255，含背景），不代表
所有相机角度或逐材质的误差。测试环境为本机离屏 EGL，不是用户桌面窗口截图。

| 世界 | Harmonic 原视觉 | 法向量兼容后 |
| --- | ---: | ---: |
| empty | 7.16 | 7.16 |
| RMUC 2024 | 8.23 | 8.23 |
| RMUC 2025 | 1.39 | 1.39 |
| RMUC 2026 | 24.54 | 2.36 |
| RMUL 2024 | 8.19 | 8.19 |
| RMUL 2025 | 1.27 | 1.27 |
| RMUL 2026 | 20.86 | 2.06 |
| RMUL 2027 | 17.86 | 2.30 |
| room_207 | 16.67 | 2.22 |

因此不能说所有差异都来自法向量，也不能说现在已经像素级一致。2024 场地、empty
仍有残余明暗差；尚未对这些残差逐像素归因，也没有通过调色隐藏它们。
[完整对照图](../../assets/docs/simulation_render/all_worlds_comparison.png)、
[原始指标](../../assets/docs/simulation_render/render_comparison.json) 可用于复核。

![RMUL 2026：Fortress / Harmonic 修正前 / 修正后](../../assets/docs/simulation_render/rmul_2026_comparison.png)

## MID360 与 GUI 恢复

此前简化版生成器删除了所有 sensor，也没有启动 Sensors/Imu；CPU 真值扫描并不是
Gazebo 中的 MID360。这会导致 GUI 中找不到雷达，也没有真实 GPU/IMU/相机话题。
现在派生模型保留原传感器，修正原 noise 的 SDF 层级，并添加 MID360 外壳 visual。
原宏有意不画该外壳以防自遮挡；当前以 visibility flags/mask 保留 GUI 可见性、
排除本车雷达自回波。受控车使用可见性位 2 并被本车雷达排除；新增目标车使用位 1，可被本车 GPU 雷达和相机观察。

原仿 MID360 是 **1875×32、20 Hz、0.1–40 m** 的 GPU angular scan，纵向角约
-7°～52°，并非真实 Livox 非重复扫描轨迹。原 IMU 200 Hz、相机 1920×1080 / 30 Hz
保留。GUI 模式启动 Ogre2 Sensors，另有 Imu 系统，并暴露：

- `/model/red_standard_robot1/mid360/scan`：LaserScan。
- 同一前缀的 `/scan/points`：PointCloudPacked。
- `/model/red_standard_robot1/mid360/imu`：IMU。
- 相机沿用 `world/.../link/front_industrial_camera/sensor/.../image` 原生路径。

`--gui` 自动启用 `--render-sensors`。Entity tree 中展开机器人 → `front_mid360`
可找到 `front_mid360_lidar` 和 IMU；右侧新增 **MID360 / Visualize Lidar** 面板，
选择对应 `/mid360/scan` 话题显示扫描。
GUI 配置显式沿用原 Ogre2、环境光 0.4 和背景 0.8，转换为 Harmonic 的配置标签。

启用渲染且存在 MID360 时，`GazeboSim::lidar()` 订阅真实 LaserScan，使用 ECM 中
物理雷达在扫描时刻的完整世界位姿和角度采样转换为本项目 Map 点云。回调通过独立、
共享生命周期的收件箱传递数据，不访问 ECM。没有扫描、没有对应时刻的位姿，或扫描
超过 0.3 s 时返回 incomplete，不冒充真雷达生成
替代数据。CPU 模式才保留静态 BVH 瞬时真值扫描；无 MID360 的 PB 步兵使用虚拟挂载。
CPU 静态 BVH 只包含静态模型，`lidar(..., &nonstatic_returns)` 因此返回
complete 空集；导航动态跟踪使用该集合，不再把静态墙体的可见轮廓变化误判为
动态航迹。渲染传感器路径无法区分静态和动态回波，`nonstatic_returns` 保持
incomplete，调用方回退到完整 GPU 扫描。该差异只影响仿真动态障碍输入，
不改变雷达扫描、地形或点云输出。
IMU/相机原生话题已恢复，但尚未作为本项目实机 LIO 设备输入；仿真导航仍使用真值定位。

### 车辆显示在地图外的坐标配准修复

Map 与 Gazebo world 使用同一坐标系；网页车辆为底盘足底参考点，`chassis` 原点
高于它 0.076 m。RMUL 2026 红方初始位置约为 `(-4.8, 3.5, 0.5)`，在原场地内。
MID360 相对 chassis 的平移为 `(0.225, 0, 0.107)` m，RPY 为
`(-10°, 0°, -90°)`。雷达局部点必须先经过安装变换，再经过底盘世界位姿：

`p_map = T_world_chassis(t_scan) * T_chassis_lidar * p_lidar`。

此前直接把 LaserScan 的 `world_pose` 当作完整变换；在当前导入模型中它没有包含
所需的模型/link 语义变换链，造成雷达局部点被标成 Map。网页因此显示点云偏移、
旋转，车辆落在点云范围之外。此次保留原出生点和世界模型，改为读取 ECM 解析后的
雷达 link 世界位姿；当前模型的 lidar sensor 相对 link 位姿为零。
物理线程保存最近 2 s、最多 8192 步的位姿，按扫描时间插值平移和四元数姿态，
不以处理时刻的车辆位姿代替采样位姿，也不对缺失的时间外推。

同一份 53444 点现场快照，距原场地三角网格 3 cm 内的比例由 10.48% 提升到
99.95%，中位距离由 0.170 m 降到 0.00423 m。下图只变换同一帧点云，车辆和原场地
几何均未移动：

![同帧点云坐标修正前后](../../assets/docs/simulation_render/coordinate_registration.png)

新增离线测试覆盖实际安装角度、平移、无效扫描、历史时间插值和时间回退；GPU
诊断同时前进和转向，逐帧检查场地边界及地面高度，避免再次仅凭回波数量通过验收。
重启 `scripts/runSimulation.sh` 后加载修复；请在正确地图上重新选择目标，旧错误
地图上选出的目标坐标可能已在真实场地之外。

## 新的纯 C++ 底盘和云台控制

[`RobotControl`](robot_control.hpp) 是挂入原生 Server 的 C++ System，
[`GazeboSim`](gazebo_sim.hpp) 将导航命令直接传入它，不经过 ROS、自定义 Fortress
二进制插件或默认 canonical link 猜测。

模型派生时将 `base_footprint` 和 `gimbal_*_odom` 辅助 link 改为语义 frame，去掉
无意串入物理链的空刚体/被动自由 yaw 关节。实际物理关节仍是四个轮关节与云台 yaw/pitch。
显式指定 `canonical_link=chassis`，将 chassis 高度写为 link 语义位姿；原始模型不修改。

底盘控制和反馈都明确绑定 `chassis_link: chassis`，导航位姿读取该 link；足底高度
由 `base_height_m` 扣除，simulation_robot 为 0.076 m。速度输入为底盘系 vx/vy/wz，
拒绝 z 速度与 roll/pitch 角速度。

仿真落地稳定后，`NavigationFrames` 用已知世界位姿初始化 Odom 的车辆位姿，
保留出生点平移与完整姿态（包括蓝方 yaw），不把车辆在 Odom 中的位姿清零。
固定 `World = Map = Odom`、`T_map_odom = I`，后续相对运动从这个初值计算。
导航状态通过 Odom → Map 链路产生；点云、地形、目标和路径继续使用世界/Map
坐标，因此不会再额外叠加出生点偏移。`map`/`odom` 调试坐标由导航初始化发布，
物理控制桥只提供真实机构位姿；足底状态与 `base_footprint` 使用同一投影。
ROG-Map 射线起点也使用物理雷达挂载位姿。
网页先验底图读取 `assets/simulation/maps/*.yaml` 的 `origin`；这些 origin 已按
`Map=World` 换算（原 guganav 地图的出生时 odom 平移已加到红方出生点），不会在
导航或渲染中再次叠加出生点偏移。
这仅是已知仿真出生位姿的初始对齐，没有加入先验匹配、重定位或漂移校正，
也不会改变实车 LIO 的初始化配置。物理世界重启后重新初始化并创建新会话。

先把物理世界速度旋转回底盘系，再计算驱动力
`wrench = clamp(Kp * velocity_error + integral)`，并将力/力矩旋转回世界系施加于底盘。

| 通道 | Kp（沿用原量级） | Ki | 输出上限 | 积分上限 |
| --- | ---: | ---: | ---: | ---: |
| vx | 100 | 100 | ±100 N | ±50 N |
| vy | 500 | 2000 | ±200 N | ±100 N |
| wz | 200 | 100 | ±100 N·m | ±20 N·m |

原 P-only 横向环在当前轮胎碰撞模型下，`vy=-0.1` 的稳态速度约为 `-0.02 m/s`。
有界积分补偿这项摩擦误差，饱和时阻止继续积累；过零/停车时清除对应旧积分。
示例双轴命令在 1.5 s 样本中测得 vx≈0.270、vy≈-0.099 m/s，目标为 0.25/-0.1；
仍有瞬态，不能把单个样本当成所有速度工况的精度保证。制动通过力环减速，不瞬移清零速度。

云台通过独立 `setGimbal(yaw,pitch)` 接口接收**相对底盘**角度，pitch 按实际关节
上下限约束，关节速度伺服增益 8、上限 3 rad/s；底盘命令不写云台关节。
原 ROS 的世界姿态稳定、FOLLOW_GIMBAL、射击、裁判电源/灯条等功能未隐式移植。
轮子仍是原圆柱碰撞/被动滚动模型；这套控制沿用原底盘施力抽象，不是麦轮滚子动力学。

诊断工具 [`bin/tools/pure_nav_sim_robot`](../app/sim_robot.cpp) 由默认项目构建产生，可同时
输入底盘速度和云台角度，输出实际刚体、云台及施力 CSV。它创建自己的物理实例：

```bash
GZ_PARTITION=pure_nav_robot_demo bin/tools/pure_nav_sim_robot \
  --vx 0.25 --vy -0.1 --gimbal-yaw 0.5 --gimbal-pitch 0.2 \
  --duration 1.5 --fast --output /tmp/robot-control.csv
```

## 构建、启动与验证

```bash
bash scripts/autoBuild.sh project -D PURE_NAV_WITH_GAZEBO_SIM=ON
bash scripts/autoBuild.sh project --tests
bash scripts/runSimulation.sh --world rmul_2026 --gui
# 可切换整车及原出生点
bash scripts/runSimulation.sh --world rmuc_2025 --robot pb2025_sentry_robot --team blue --gui
```

Web 访问 [本机调试页面](http://127.0.0.1:8080)，选点按钮自动切到俯视。
坐标沿用所选原世界，部分 RMUC 并不以零为中心。Ctrl+C 回收物理、Web 和 GUI。
`PURE_NAV_SIM_HOST/PORT` 控制导航监听，`PURE_NAV_SIM_AUTOAIM_PORT` 控制自瞄端口（默认 8081）；不要同时启动写入 `run/navigation.json` 的多个实例。
当前脚本在任一子进程退出后统一清理，因此关闭 GUI 也会结束这次仿真。

默认 `config/simulation.yaml`；Classic、Ignition 和 MuJoCo 后端分别使用
`config/simulation/classic.yaml`、`ignition.yaml` 和 `mujoco.yaml`。
`--config` 不能与场景选择参数同时指定。`prepareGuganavSimulation.py` 生成选定场景，
只需 Python 3 + PyYAML；重新展开整车另需原工程使用的 xmacro 包。

```bash
python3 scripts/simulation/prepareGuganavSimulation.py --expand-robots --output /tmp/simulation.yaml
bin/pure_nav_sim_navigation --goal -3.8 3.5 --duration 10 --fast \
  --snapshot /tmp/pure-nav-sim.json
ctest --test-dir build --output-on-failure
# 默认构建就有的实际 GPU/IMU/相机诊断；需要可用 Ogre2/EGL
GZ_PARTITION=pure_nav_sensor_check bin/test/test_gazebo_sensors
```

验收覆盖完整项目构建与 CTest，含点云坐标配准、默认场地到达、真实 HTTP 目标/取消停车、
横向速度补偿、底盘转向与云台独立目标、模型重置、9 个世界/4 种整车/蓝方加载，
以及 72 种场景组合和视觉 STL 字节隔离检查。原 176 份资源及引用校验通过。

此前 GPU 诊断仅确认扫描/IMU/相机及回波数量，没有验证空间对齐；旧目标到达测试
依赖独立的真值地形，也不能作为点云配准正确的证据。修复后的 GPU 诊断实际收到
57 帧扫描、562 条 IMU、85 帧相机图像；检查 55 帧 Map 点云，车辆前进约 0.483 m、
旋转约 0.644 rad，最终 51986 点全部在原场地边界内，其中 1547 点贴合 0.5 m 地面。
诊断中出现过一次未留下栈的启动 SIGSEGV；随后 GDB、两次
独立运行及共享回调生命周期加固后的运行通过，暂未确认该次崩溃原因。
本机 Mesa/EGL 还报告硬件设备不支持的告警，不能据短时测试承诺桌面 GUI 长时间稳定。
需要运行自动渲染测试时可显式开启 `PURE_NAV_TEST_RENDERING=ON`；默认 CTest 不依赖 GPU。

CPU 真值地形仍在静态碰撞包围盒内以 0.2 m 采样，单轴最多 1024 格；使用三角面法向识别坡面，并沿连续支撑面连接坡道与平台；
坡度 >0.15 rad、未知区域阻塞。顶棚下需要同时测到地面和净空，标记为通道候选，
保持 Restricted，不自动授权多层通道穿行。这是本项目的真值适配，
不是原地图使用流程，也不能验证真实 LIO、地形估计、噪声建模或麦轮动力学精度。

Classic 11 工厂和 `config/simulation/classic.yaml` 最小 fixture 保留用于兼容；
原 arena 已删除。SDK 开关支持 `AUTO/ON/OFF`，默认 `AUTO`：自动检测开发库，缺失时禁用；
`ON` 表示必须启用，缺少 SDK 时配置失败，`OFF` 禁用探测。旧构建缓存中的 OFF 保持有效。
检测日志位于构建目录的 `src/simulation/probe-<引擎>/configure.log`。
Fortress 与其他后端的 SDF 依赖不兼容：显式开启 Fortress 时跳过其他 AUTO 后端；
全部 AUTO 时优先 Harmonic/Classic，仅在两者均不可用时选择 Fortress。
没有 SDK 时仍保留配置检查 CLI，创建不可用后端的工厂会明确报错。

## 导航与自瞄联合仿真

`bash scripts/runSimulation.sh` 默认在同一个 Gazebo Sim 物理实例内运行导航与自瞄，
无需第二台机器人或真实设备后端。导航仍控制底盘；自瞄仅控制独立云台关节。
8080 提供导航工作台及导航参数，8081 提供自瞄工作台及自瞄参数。
`Ctrl+C`、任一服务退出或端口冲突都会统一回收子进程。
`PURE_NAV_SIM_RUN_DIR` 可指定独立运行目录，默认 `run/`，其中两个快照与导航信箱保持配套。

```bash
bash scripts/runSimulation.sh --world rmul_2026
# 自瞄工作台 http://127.0.0.1:8081
# 仅运行导航（自瞄参数页仍可访问）
bash scripts/runSimulation.sh --no-autoaim
```

CPU 模式的自瞄链路为 **理想虚拟相机 → color_detector → constant_velocity → gimbal →
Gazebo 云台物理关节 → 下一帧相机姿态**。检测、跟踪、预测和解算均调用现有模块，
没有将目标真值直接作为跟踪结果或云台指令。网页明确显示“仿真 · 理想虚拟相机”。
三个算法读取自身原有参数，仿真不会改写 `config/autoaim.yaml` 的实机配置。

虚拟相机为 640×360、fx=fy=600 px、cx=320、cy=180，RGB 蓝色目标。
相机光轴从 optical +Z 变换为云台 +X，像素右/下对应云台 -Y/-Z；
云台姿态和底盘位姿来自同一物理步。为匹配恒速原型忽略云台安装平移的契约，
虚拟相机位于 chassis 原点，不冒充模型中真实工业相机的安装位姿。
解算 pitch 为仰角，Gazebo +Y pitch 关节正向低头，因此执行时 pitch 取负。
当前只支持位置环几何解算，不将速度环指令误作角度目标。

目标运动中心由启动时底盘位姿与 `target_offset_m` 确定，随后固定在世界参考系，
横向/竖向按正弦运动；底盘移动或旋转时仍通过完整姿态逆变换投影到相机。
矩形始终正对相机，尺寸和内参用于恒速跟踪器测距。目标不完整进入视野或处于
遮断时间段时输出黑帧，检测/跟踪自行处理空观测。超过预测期限后云台保持当前
实际关节位置，重新出现时恢复跟踪。退出前发布无效终止帧。

**能力边界：** 目标为虚拟图像中的矩形，不创建 Gazebo 场景实体；不模拟场地遮挡、
透视板面姿态、运动模糊、噪声、PnP、整车四板或大小符；CPU 模式不使用 Gazebo 渲染相机
和神经网络模型，不能据此验证真实目标检测精度。`--gui` 仍可看到实际云台运动，
但不会在场地里出现这块虚拟目标。当前适用于算法接线、时序、丢失恢复与控制闭环验证。

在 8081 参数页选择“自瞄虚拟相机仿真”，编辑原文件
`config/simulation/autoaim.yaml`，重启仿真后生效。可调初始相对位置、运动幅度/
周期、实际尺寸，以及 `dropout_start_s`/`dropout_duration_s` 连续黑帧区间。
`autoaim_visual.yaml` 和 `autoaim_lidar.yaml` 通过 `extends` 只在基础场景上
声明视觉遮挡和雷达辅助差异。
目标尺寸应与恒速跟踪器的 `target_size_m` 匹配；颜色检测应保留蓝色目标。

`lidar_assist: true` 仅适用于虚拟相机路径；仿真每帧围绕目标真值生成 9 个世界系点簇，交给真实
`DynamicTracker` 形成`DynamicObstacle`，并可按 `lidar_noise_m`、`lidar_delay_s`
加入点簇噪声和跟踪延迟，再填入 `AutoAimInput.lidar_obstacles`。这只验证
“雷达动态航迹合同 + 自瞄消费端”，不运行 M-detector，也不代表真实 MID360
扫描。仿真快照中的 `oracle`（目标真值和投影像素）、`lidar_obstacles` 与
`prediction.lidar_assisted` 仅用于诊断，不属于设备输入；对应实验见
[雷达辅助自瞄仿真报告](../../assets/docs/research/AUTOAIM_LIDAR_ASSIST_20261217.md)。

使用原生二进制时自瞄为显式选项，保留旧导航实验行为：

```bash
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --autoaim-config config/simulation/autoaim.yaml \
  --autoaim-snapshot /tmp/pure-nav-aim.json \
  --snapshot /tmp/pure-nav-nav.json --duration 3 --fast
ctest --test-dir build --output-on-failure \
  -R 'gazebosim_autoaim(_lidar)?_closed_loop|gazebosim_web_navigation_autoaim'
```

仿真和导航快照、目标信箱不得覆盖场景配置或世界文件，两个快照不能共用路径。
自瞄适配需要完整构建中的 `pure_nav_auto_aim`；Fortress / Classic 和仅基础仿真构建
不提供这条云台闭环，显式启用时会报错。

`--profile` 会在末尾 JSON 增加 `profile` 字段，按阶段输出 `calls`、均值、p50/p95/max
和 `stages_total_ms`。仿真阶段 `lidar_scan`/`terrain_truth`/`physics` 和
`debug_snapshot` 属于仿真或调试层，不能直接相加当作实机负载；仿真进程的线程数也
不等于生产 `pure_nav_navigation_process` 的 8 线程拓扑。跨地图测量和线程预算方案见
[线程与占用报告](../../assets/docs/research/THREAD_BUDGET_20261217.md)。

## 自动 MCAP 录包

仿真入口支持 `--record DIR` 打开自动录包，输出可由 Foxglove 打开的标准 MCAP：

```bash
bin/pure_nav_sim_navigation --config config/simulation.yaml \
  --goal -3.8 3.5 --duration 13 --fast --require-arrival \
  --snapshot /tmp/nav.json --record /tmp/pure-nav-recording \
  --record-start-motion 0.2 --record-stationary-stop 3 \
  --record-event-hold 0.2
```

录制器在车辆持续运动后自动开始，短暂静止不会打断，静止超过
`--record-stationary-stop` 且没有新事件后自动停止；再次运动会生成新文件。
可选参数 `--record-start-motion` 和 `--record-event-hold` 调整开始确认与事件保持。
录制期间写入定位/姿态、底盘命令、扫描、地形、动态障碍、全局/局部路线和事件，
仿真末尾 JSON 会增加 `recording_files`、`recording_packets`、
`recording_dropped`。不传 `--record` 时行为不变。主题、目录约束和限制见
[自动录包模块](../../common/recording/README.md)。

## Ignition Gazebo 6 / Fortress

`IgnitionGazebo` 是独立的 `core::ISimulation` 产品，
`IgnitionGazeboFactory` 继承现有类型化仿真工厂接口。
`makeFactory()` 根据 `backend: ignition` 创建该产品，无需 ROS 桥接。
支持 `init/start/stop/step/state/setVelocity`，速度指令在配置的
`chassis_link` 坐标系中表达，反馈位姿和速度在世界系中表达。
`init()` 为取得实体反馈先推进一步，因此初始仿真时间为一个物理步长。
每个产品拥有自己的进程内 Server，重置会清除之前的速度指令。

Fortress 和 Harmonic/Classic 依赖不同版本的 SDF 等库，使用独立构建目录：

```bash
cmake -S . -B build/ignition \
  -DPURE_NAV_SIMULATION_ONLY=ON \
  -DPURE_NAV_WITH_IGNITION_GAZEBO=ON \
  -DPURE_NAV_WITH_GAZEBO_SIM=OFF \
  -DPURE_NAV_WITH_GAZEBO_CLASSIC=OFF \
  -DPURE_NAV_BIN_DIR="$PWD/build/ignition/bin"
cmake --build build/ignition --target pure_nav_simulation_cli test_ignition_gazebo -j4
ctest --test-dir build/ignition -R '^ignition_gazebo_contracts$' --output-on-failure
./build/ignition/bin/tools/pure_nav_simulation_cli \
  --config config/simulation/ignition.yaml --steps 1000 --fast
```

需要 `libignition-gazebo6-dev`。示例世界 `assets/simulation/worlds/ignition.sdf`
包含本地地面和箱形机器人，不下载外部模型。可在配置中指定其他 Fortress SDF，
并设置对应的 `model`、`chassis_link` 和匹配世界物理设置的 `step_size_s`；
外部模型的资源路径沿用 Fortress 的 `IGN_GAZEBO_RESOURCE_PATH` 设置。

此类直接设置 link 速度，适用于运动学验证，不模拟轮胎/电机速度环。
目前仅实现基础 `ISimulation` 接口，不提供 Gazebo Sim 8 产品的雷达、地形和
云台扩展，因此通过 `pure_nav_simulation_cli` 或工厂 API 使用；
`pure_nav_sim_robot` 和 `pure_nav_sim_navigation` 仍需各自支持的扩展后端。
`render_sensors: true` 会明确报错。未启用 SDK 时保留后端桩实现以兼容直接接口；仍可检查配置，但工厂拒绝创建该后端。

原生 Link 命令和反馈语义见
[Fortress Link API](https://gazebosim.org/api/gazebo/6/classignition_1_1gazebo_1_1Link.html)。

## 双车真实相机调试与 RMUC

```bash
bash scripts/runSimulation.sh --world rmuc_2026 --gui
# 无 GUI 的 Ogre2/EGL 渲染也可用：
bash scripts/runSimulation.sh --world rmuc_2025 --render-sensors
# 空场景便于单独调试自瞄；目标车距离可调（默认 1.2 m）：
bash scripts/runSimulation.sh --world empty --gui --target-distance 3
```

统一入口在受控车前方生成独立动态物理车 `autoaim_target_robot`，移除其传感器，
保留整车碰撞和外观；正面附加 135×55 mm 蓝色发光标定板供现有 color_detector 检测。
默认 1.2 m 是为了让 RMUC 2026 出生点能在建筑遮挡之前看到目标；更改距离后需要自行
确认视线与落地点。`--no-autoaim` 关闭自瞄及自动目标车；自定义 `--config` 使用其原世界，
不自动改写场景。单独生成世界可用 `prepareGuganavSimulation.py --target-robot`。

渲染模式从真实 1920×1080、30 Hz 工业相机话题读取 RGB 帧，保持传感器帧号，
超过 0.3 s 则输入不可用，网页来源显示“仿真 · Gazebo 真实相机”。相机内参由模型 FOV
求得，外参和云台俯仰轴参考点取实际物理位姿。检测仍调用现有算法，云台输出仍驱动
真实关节；网页 JPEG 和检测来自同一帧。未启用渲染时继续使用标明来源的理想相机。
`autoaim_angular_error_rad` 在真实相机模式下表示检测框中心相对主点的角误差，
无检测为 -1；CPU 理想相机模式仍表示虚拟目标真值角误差。

导航页面地图下拉框选择“规划地形 · 坡面 / 洞口”，可以对照独立开关的二维先验栅格。
这些地形标签来自 CPU 碰撞几何真值，ROG-Map 占据与 ESDF 来自扫描融合。
几何真值能检查场地、坐标和显示链路，不能证明实车坡面、洞口检测的精确率。

需要 GPU 的真实图像回归可手动运行：

```bash
python3 src/simulation/test/test_rendered_autoaim.py bin/pure_nav_sim_navigation --world rmuc_2026
```

或构建时开启 `PURE_NAV_TEST_RENDERING=ON` 后运行 `gazebosim_rendered_autoaim`。
更多结果见 [20261203 实施报告](../../assets/docs/research/IMPLEMENTATION_20261203.md)。

## 卡滞脱困与重规划

`pure_nav_sim_navigation` 在移动任务中监控底盘位置。有障碍与车体膨胀包络重叠，
或者底盘收到平移命令且紧邻障碍时，连续 0.6 s 的位移不足 2 cm 会触发脱困。

- **跟踪 → 确认卡滞**：底盘恢复位移或脱离障碍邻域时，恢复普通跟踪。
- **后退脱困**：沿附近障碍格估算的外法线寻找退出直线，最多退出 1 m。退出过程中只允许
  与原先已重叠的障碍格相交，重叠深度不能增加。控制器每周期复核最新地形，平移上限
  0.12 m/s，偏航命令为零。
- **重规划**：包络离开障碍后，从当前位置立即刷新全局路线和局部轨迹，继续原目标。
- **阻塞停车**：没有安全出口、脱困 1.5 s 无进展或达到 8 s / 1 m 上限时停车。
  新任务或车体离开障碍包络后可继续规划。任务取消会退出脱困，地形失效或移动障碍
  进入退出方向时暂停推离。

`--trace` 会记录状态切换、控制周期序号和底盘位置。

## MuJoCo 运动学导航后端

`MujocoSim` 是独立的 `core::ISimulation` 产品，与 Gazebo 后端并排，提供导航闭环所需的
`lidar()` 与 `terrainTruth()` 真值扩展。当前阶段只做**运动学速度注入**，不做轮胎/电机
或地面接触动力学：底盘是带自由关节的刚体，`setVelocity` 直接把车体系线/角速度写到
世界系 `qvel`，`mj_step` 在重力置零、接触禁用（`contype/conaffinity=0`）下推进，等价于
平面匀速运动。这是运动学验证，不是物理精度。

MJCF 世界由 [`sdf2mjcf.py`](../../scripts/simulation/sdf2mjcf.py) 从展开后的 SDF 生成（或手动维护），
只保留导航必需的最小几何：场地静态网格 + 底盘自由刚体及其 box 碰撞盒 + 雷达 site。
轮胎/云台/装甲等铰链与外观几何在运动学阶段省略，做动力学时再补。`mj_ray` 通过
`bodyexclude` 排除底盘自回波，雷达/地形只命中场地。

```bash
# 配置（mujoco 安装到系统后 find_package(mujoco) 自动探测）
cmake -S . -B build -DPURE_NAV_WITH_MUJOCO=ON -DPURE_NAV_BUILD_TESTS=ON
cmake --build build --target test_mujoco pure_nav_simulation_cli pure_nav_sim_navigation -j4
# 后端契约（步进/速度/雷达/地形）
ctest --test-dir build -R '^mujoco_contracts$' --output-on-failure
# 导航闭环：红方出生点 (-4.8 3.5) 前进到 (-3.8 3.5)
bin/pure_nav_sim_navigation --config config/simulation/mujoco.yaml \
  --goal -3.8 3.5 --duration 10 --fast --require-arrival
# 重新生成 MJCF（不同场地/出生点）
python3 scripts/simulation/sdf2mjcf.py \
  --robot assets/simulation/robots/simulation_robot.sdf \
  --field assets/simulation/models/rmul_2026/model.sdf \
  --spawn "-4.8 3.5 0.55 0 0 0" \
  --output assets/simulation/mujoco/rmul_2026.xml
```

`config/simulation/mujoco.yaml` 默认场地 RMUL 2026、受控 body `chassis`、步长 0.001 s、
`base_height_m` 0.076，与 Gazebo Sim 默认场地一致。`render_sensors: true` 会明确报错，
`mujocoAvailable()` 与 `makeFactory()` 的 `backend: mujoco` 分支走同一 `PURE_NAV_HAS_MUJOCO`
开关。MuJoCo 不与 Fortress 的 SDF 依赖冲突，可与其它后端同构；缺少 SDK 时保留桩实现，
工厂拒绝创建该后端。
