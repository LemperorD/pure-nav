# 仿真模块

默认使用 guganav 原有的世界和机器人资源，在 Gazebo Sim 8（Harmonic）中运行，
由 pure-nav 自己的 JPS/B 样条、MPC/全向 PID、ROG-Map 和 Web 目标接口完成闭环。
不依赖旧仓库、ROS、Nav2、原先的点云先验或二维地图加载流程。

## 原 guganav 的组织与实际默认值

核对来源为迁入版本 `4efd9182307130172eac85ebf367ea7eb639b4e3`：

- `guga_bringup/launch/simulation_launch.py`：导航侧入口，默认 `world=rmuc_2025`、
  `namespace=red_standard_robot1`，组织导航、传感器转换和可视化；它本身没有启动物理世界。
- `guga_sim/rmu_gazebo_simulator/.../launch/bringup_sim.launch.py`：物理仿真总入口，
  读取 `config/gz_world.yaml`，当前默认 `rmul_2026`，分别启动世界、生成机器人和裁判系统。
- `gazebo.launch.py`：Gazebo Fortress / gz version 6、物理/传感器系统和 GUI，
  并桥接 `/clock`。单独调用此低层文件时默认世界是 `rmul_2024`，总入口会覆盖它。
- `spawn_robots.launch.py`：实际固定展开 `simulation_robot.sdf.xmacro`，
  按世界配置生成红蓝两台车，设置名字、颜色和位姿；另外生成 URDF，启动
  robot_state_publisher、底盘节点及 ros_gz_bridge。物理侧删除整车 visual
  和 LightBarController 以减少 GPU 雷达自遮挡，碰撞、惯量和传感器保留。
- `guga_description/launch/robot_description_launch.py`：可按 `robot_name`
  选择其他整车描述；其默认值也是 `simulation_robot`。资源目录中存在四种描述，
  不代表物理总入口同时使用四种车。

对应的原始出生位姿已保存为
[`spawn_poses.yaml`](../../assets/guganav/reference/spawn_poses.yaml)。
本项目沿用物理总入口的默认组合：**RMUL 2026 + simulation_robot + 红方**，
出生点 `(-4.8, 3.5, 0.55)`，yaw 为 0；蓝方为 `(4.8, -3.5, 0.55)`，yaw 为 3.14。
当前每次运行一台受控车，`--team` 选择相应原始出生点。

## 机器人和世界清单

四种整车都通过 `rm25_example_robot` 宏组合相同的示例麦克纳姆底盘、轮组、
云台、装甲板及裁判模块。PB/BUAA 名称主要对应安装参数，未提供独立的整车 CAD。
这些组件还会引用 `rmua19_standard_robot` 的底盘/轮子网格与 RM21 裁判模块。
资源中另有 RM22 裁判模块、17/42 mm 弹丸等辅助模型，它们不是额外的导航机器人。

| 整车描述 | chassis / yaw / pitch 高度参数（m） | 原描述中的传感器 |
| --- | --- | --- |
| `simulation_robot` | 0.076 / 0.1376 / 0.16 | RPLIDAR A2、MID360（含 IMU）、工业相机、底盘 IMU |
| `pb2025_infantry_robot` | 0.1 / 0.054 / 0.263 | 工业相机、底盘 IMU；虽然 include MID360 宏，未实例化雷达 |
| `pb2025_sentry_robot` | 0.077 / 0.026 / 0.355 | MID360（含 IMU）、工业相机、底盘 IMU |
| `buaa2026_sentry_robot` | 0.079 / 0.054 / 0.355 | MID360（含 IMU）、工业相机、底盘 IMU |

世界共 9 个：`rmul_2024`、`rmul_2025`、`rmul_2026`、`rmul_2027`、
`rmuc_2024`、`rmuc_2025`、`rmuc_2026`、`room_207`、`empty`。
前 8 个世界分别包含同名 STL 场地，保留模型内的坐标偏移和缩放；
`empty` 为原空白平面世界，没有原始出生点配置，本项目使用 `(0, 0, 0.2)`。

## 构建与启动

```bash
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_SIM=ON
bash scripts/runSimulation.sh
# 两个脚本指向同一入口；可在任何参数位置指定 --gui
bash scripts/runGazeboSim.sh --world rmuc_2025 --robot pb2025_sentry_robot --team blue --gui
```

访问 [本机 Web 调试界面](http://127.0.0.1:8080) 选点或输入目标；坐标沿用所选原世界，
RMUC 2025 等场地的坐标并不以 `(0,0)` 为中心。Ctrl+C 回收仿真、Web 和可选 GUI。
`PURE_NAV_SIM_HOST`、`PURE_NAV_SIM_PORT` 控制 Web 监听，默认 `127.0.0.1:8080`。
快照固定为 `run/navigation.json`，不要同时启动写入此文件的实机导航。

默认配置为 [`config/simulation.yaml`](../../config/simulation.yaml)，
`simulation_gazebosim.yaml` 保留为相同场景的兼容配置。默认世界已经提交；
切换场景时脚本用 `prepareGuganavSimulation.py` 生成 `run/guganav/simulation.sdf`
和 YAML，只需 Python 3 + PyYAML。也可显式提供 `--config FILE`，不能同时指定场景选择参数。

```bash
# 仅生成场景，然后直接运行底层程序（相对 world 路径按 YAML 所在目录解析）
python3 scripts/prepareGuganavSimulation.py --world rmul_2025 --robot buaa2026_sentry_robot
bin/pure_nav_sim_navigation --config run/guganav/simulation.yaml --duration 10

# 默认原场地中的有界到达检查
bin/pure_nav_sim_navigation --goal -3.8 3.5 --duration 10 --fast \
  --require-arrival --snapshot /tmp/pure-nav-guganav.json

# 只推进物理或只检查配置
bin/pure_nav_simulation_cli --steps 1000 --fast
bin/pure_nav_sim_navigation --check-config
```

`--fast` 需要有界 `--duration`，禁用 Web 控制；时间戳以主机单调时钟为起点，
之后按物理时间推进。实时模式按物理 1 kHz、控制 50 Hz、局部规划 10 Hz、
场景查询/全局规划 5 Hz、快照 25 Hz 调度。可用 `--controller omni_pid` 对比控制器。
退出发布 Lost / accepts_goals=false 终帧。

## 资源适配与边界

原资源位于 [`assets/guganav`](../../assets/guganav/README.md)，不修改其内容和来源清单。
`assets/simulation/robots/*.sdf` 是由四份原始 xmacro 展开的派生文件，保留 link、joint、
惯量、碰撞及 visual；为原生后端移除旧插件和 sensor。需要重新展开时使用原工程同类
`xmacro` Python 包执行：

```bash
python3 scripts/prepareGuganavSimulation.py --expand-robots \
  --output assets/simulation/rmul_2026.yaml
# 生成的 YAML 可作临时校验；正式默认配置位于 config/。
```

世界生成器保留原环境、光照、重力，将场地 include 展开为嵌套模型，并替换为 Harmonic 原生物理、
命令及场景广播插件，物理步长固定 0.001 s。机器人在创建世界时一并插入。
2024 原场地的 dynamic 配置改为 static，避免场地自身下落并使其参与静态扫描；
删除不再可用的 Classic 材质脚本和默认 shader，保留已有的颜色参数。
程序自动注册本仓库模型搜索路径，GUI 由脚本加载相同环境。

当前控制仍是直接施加车体系速度的理想全向底盘，接触、重力由 Gazebo 计算；
未移植 `MecanumDrive2`、LightBarController、ProjectileShooter、裁判节点及 ROS 桥接。
因此不能据此验证电机、麦轮摩擦、射击或裁判系统行为。
定位来自物理模型真值；`base_height_m` 是模型原点到导航足底参考点的偏移。
原整车使用 base_footprint，配置为 0；旧盒式测试模型使用 0.15 m。

扫描和地形直接查询静态碰撞几何。查询递归解析嵌套模型、语义相对位姿、STL 网格
与缩放，构建三角形 BVH；另支持有限平面和盒体，忽略所有动态模型以排除本车。
扫描使用配置 `lidar_link` 的物理位姿；PB 步兵没有 MID360，使用模型上方 0.35 m
的虚拟扫描挂载。扫描模式仍为本项目的 360 × 16 通道、-30° 至 15°、0.4–20 m，
不复现原 GPU MID360 的扫描线、噪声、畸变、IMU 或相机图像，不能验证 LIO 精度。

地形真值以 0.2 m 在静态场地包围盒内采样，避免旧固定区域遗漏正坐标的 RMUC 场地；
单轴最多 1024 格。相对当前足底高差超过 0.08 m、连续表面坡度超过 0.15 rad
和未知区域阻塞。坡度不跨墙体高度突变求差，障碍仍由本项目足迹检查处理。
俯视最高表面查询对桥下、多层通道保守阻塞，尚不支持动态障碍感知。
这些是仿真真值适配，不是原导航地图使用流程，也不能替代实机感知。

## 验证与保留的 Classic 后端

```bash
ctest --test-dir build -R 'simulation|gazebosim|guganav|sim_navigation' --output-on-failure
```

测试覆盖网格缩放/嵌套语义位姿/双面交点/有限线段，默认原场地的物理推进、扫描、
地面高度、重置和导航到达，以及全部 9 个世界、4 种机器人、蓝方出生点的加载与扫描。
后者还检查全部 72 个世界 × 机器人 × 队伍配置组合；加载冒烟不代表每张地图都已完成导航到达验收。
Gazebo 运行需要本机网络接口和本地套接字；GUI 渲染需要桌面环境。

Classic 11 工厂及最小盒体 fixture 仍保留，以便兼容和合约测试：显式配置
`config/simulation_classic.yaml`，构建时开启 `PURE_NAV_WITH_GAZEBO_CLASSIC=ON`。
它不是默认仿真入口。原 arena 世界及其配置已移除。
工厂接口仍为 `ISimulation / ISimulationFactory / SimulationFactory<Product>`；
`init → start → step → stop` 在同一线程调用，`init` 可重置世界。
两个 SDK 开关默认 OFF，方便没有仿真 SDK 的机器构建；未启用的后端在初始化时明确报错。
