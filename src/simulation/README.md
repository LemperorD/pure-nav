# 仿真模块

`core/factory/simulation_factory.hpp` 定义 `ISimulation`、`ISimulationFactory` 和
`SimulationFactory<Product>`，复用核心 `IProduct / ITypedFactory`。
`makeFactory(path)` 读取配置并捕获配置快照，每次创建独立、尚未初始化的产品。

`GazeboClassic` 是 Gazebo Classic 11 的无 GUI 产品，通过原生 C++ API 加载
SDF 世界并在调用线程同步推进，不依赖 ROS 或外部 gzserver 进程。
Gazebo 存在进程级全局状态，同一进程只允许一个产品拥有服务器；其他产品
尝试初始化会报错。销毁产品释放世界和服务器资源。

```bash
cmake -S . -B build/simulation \
  -DPURE_NAV_SIMULATION_ONLY=ON \
  -DPURE_NAV_WITH_GAZEBO_CLASSIC=ON
cmake --build build/simulation -j4
./bin/pure_nav_simulation_cli --check-config
./bin/pure_nav_simulation_cli --steps 1000 --fast
ctest --test-dir build/simulation --output-on-failure
```

运行后端需要 Gazebo Classic 11 开发库（Ubuntu 包 `libgazebo-dev`）。
`PURE_NAV_WITH_GAZEBO_CLASSIC` 默认 OFF，方便无 Gazebo 的机器继续构建；
此时配置校验仍可运行，`init()` 会明确报出后端不可用。
显式开启开关但找不到 SDK 时，CMake 配置失败。

`config/simulation.yaml` 的 `world` 相对配置文件解析，`model` 必须存在于
该世界。`--check-config` 只检查 YAML、参数和文件存在性，世界 SDF 内容及
模型名称在 `init()` 加载时检查。默认世界内联地面和盒式机器人，无在线模型依赖。
`step_size_s` 为物理时间步，`getFreq()` 返回其倒数。

调用顺序：`createTypedProduct() → init() → start() → step() → stop()`。
`init()` 可重复调用并重置时间和模型状态；`start/stop` 可重复调用。
`stop()` 保留可读取的最后真值并清除速度目标，再次 `start()` 可继续推进。
所有接口须由同一线程串行调用，不在 `init()` 启动业务线程。

```cpp
auto factory = pure::simulation::makeFactory();
auto simulation = factory->createTypedProduct();
simulation->init();
simulation->start();
simulation->setVelocity({0.5, 0, 0}, pure::core::Vec3d::Zero());
auto truth = simulation->step();
simulation->stop();
```

速度输入是持续的车体系目标，每步根据完整姿态旋转到世界系后直接施加模型
速度，不模拟驱动器、轮系或轮胎。未设置目标时由物理引擎自由演化。
状态含世界系三维位姿、速度和仿真时间；仿真时间与主机单调时钟不同，不能
直接当作导航消息时间戳。

进程默认按物理时间步使用单调时钟调度，`--fast` 取消等待，`--steps N`
完成指定步数后退出。不指定步数则常驻，SIGINT/SIGTERM 请求正常释放资源。
总入口可通过 `config/pure_nav.yaml` 中的 `use_sim: true` 和启用
`simulation` 进程启动。当前模块不提供雷达/IMU 共享内存桥接或导航控制回传；
导航接入需要另外实现设备后端和时钟映射。

若已有 Gazebo 服务器占用默认 master 端口，可使用独立端口启动本产品：

```bash
GAZEBO_MASTER_URI=http://127.0.0.1:11355 ./bin/pure_nav_simulation_cli --steps 1000 --fast
```

## 自主导航测试场

新增 `pure_nav_sim_navigation` 将 Classic 物理场、JPS/B 样条、MPC、ROG-Map、
Web 目标信箱与快照连在一起。默认构建生成此程序；真实推进需启用 Classic SDK：

```bash
bash scripts/autoBuild.sh project --tests -D PURE_NAV_WITH_GAZEBO_CLASSIC=ON
bash scripts/runSimulation.sh
```

浏览器访问 [本机调试界面](http://127.0.0.1:8080)。俯视图选择目标并拖动设航向，
或输入 X=4、Y=0、Z=0、航向=0 后发送。车辆应绕过中央障碍到达目标；可取消
任务停车，也可切换三维点云/占据体素。Ctrl+C 统一回收物理服务器和 Web 子进程。
此脚本使用固定 `run/navigation.json`；不要同时启动实机导航进程。
默认仅监听本机，局域网访问显式设置 `PURE_NAV_SIM_HOST=0.0.0.0`；端口由
`PURE_NAV_SIM_PORT` 设置。`bash scripts/runSimulation.sh --gui` 可附加 gzclient。
独立 master 默认为 11355，可用 GAZEBO_MASTER_URI 覆盖，不需要已有 gzserver。

默认测试场为 `assets/simulation/arena.world`，配置 `config/simulation_arena.yaml`。
包含地面、边界墙、中央障碍、立柱、斜坡和低台阶，所有模型内联且无在线下载。
参考 [guganav 的仿真启动组织](https://github.com/LemperorD/guganav/blob/main/src/guga_bringup/launch/simulation_launch.py)
与 [仿真机器人传感器/底盘配置](https://github.com/LemperorD/guganav/blob/main/src/guga_description/resource/xmacro/simulation_robot.sdf.xmacro)，
保留场景、三维雷达、全向底盘、规划/控制和可视化的分工；当前上游采用 Ignition
插件，这里用 Classic 原生 API 重新实现，不直接加载不兼容插件或引入 ROS。

本入口有两项明确的真值辅助：定位来自 Gazebo 模型，足底参考点位于模型中心
下方 0.15 m；地形通过竖直物理射线采样场景真值（固定 [-8,8)²，0.2 m），
高差 >0.08 m、坡度 >0.15 rad、未知区域保守阻塞，不作为实车地形分析器。
因此这是规划、控制、Web 与物理执行的闭环验证，不能证明 SLAM 或实车感知精度。

三维雷达使用 CPU 物理射线，360 方位 × 16 俯仰（-30° 至 15°）、0.4–20 m，
挂载在模型中心上方 0.35 m，输出完整姿态变换后的瞬时 Map 点云。ROG-Map 从
这些实际射线端点融合占据证据，未知与空闲仍分开。未添加噪声、扫描畸变或
独立 IMU 设备；需要真实 LIO 验证时须扩展传感器时间模型和设备桥接。
控制直接施加全向速度，模型接触/重力由物理引擎计算，没有轮胎或电机控制器。

```bash
# 有界加速运行，退出码 2 表示未到达（--require-arrival）。
GAZEBO_MASTER_URI=http://127.0.0.1:11367 GAZEBO_MODEL_DATABASE_URI= \
  bin/pure_nav_sim_navigation --goal 4 0 --duration 22 --fast \
  --require-arrival --snapshot /tmp/pure-nav-sim.json

# 可选诊断与 PID 对比；实时模式可接受 Web 目标。
bin/pure_nav_sim_navigation --controller omni_pid --trace --duration 30
ctest --test-dir build -R 'sim_navigation|sim_web_navigation' --output-on-failure
```

`--fast` 必须指定 duration，禁用 Web 控制；消息时间锚定主机单调时钟后按物理步推进，
避免 CPU 负载或日志改变轨迹插值。实时模式使用实际主机时间。
实时调度固定物理 1 kHz、控制 50 Hz、局部规划 10 Hz、场景感知/全局规划
5 Hz、快照 25 Hz。所有 Classic 调用在同一线程。退出发布 Lost/accepts_goals=false
终帧，避免服务在过期宽限期接受已停止仿真的目标。

`sim_navigation_arrival` 在有中央障碍的场景检查真实物理到达；
`sim_web_navigation` 通过 HTTP 发送目标、验证移动、取消与实际停止，再检查退出。
这两项要求本机 socket；当前测试不验证 gzclient GUI 渲染。

## Gazebo Sim（独立后端）

保留 Classic 后端，新增 `GazeboSimFactory` / `GazeboSim`，配置 backend 为
`gazebosim`。当前支持本机 Gazebo Sim 8（Harmonic），使用原生 Server/System
同步推进，不依赖 ROS。API 参见 [Gazebo Sim Server](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Server.html)。

```bash
cmake -S . -B build -DPURE_NAV_WITH_GAZEBO_SIM=ON -DPURE_NAV_WITH_GAZEBO_CLASSIC=OFF
cmake --build build --target pure_nav_sim_navigation test_gazebo_sim -j4
bash scripts/runGazeboSim.sh
# 附加 Gazebo Sim GUI：bash scripts/runGazeboSim.sh --gui
# 有界导航测试：
bin/pure_nav_sim_navigation --config config/simulation_gazebosim.yaml \
  --goal 4 0 --duration 25 --fast --require-arrival --snapshot /tmp/pure-nav-gazebosim.json
ctest --test-dir build -R gazebosim_contracts --output-on-failure
```

`PURE_NAV_WITH_GAZEBO_CLASSIC=OFF` 仅关闭该构建目录的 Classic SDK 链接，
没有删除 Classic 代码；两个选项也可同时启用。Gazebo Sim 场景独立保存于
`assets/simulation/arena_gazebosim.sdf`，物理时间步须与 YAML 一致。
初始化推进一步以创建物理实体，因此初始时间为 0.001 s。

定位使用物理模型真值，地形和瞬时三维扫描使用静态 SDF 碰撞盒与平面的
解析射线；当前测试场所有环境碰撞均为此类型。不包含动态障碍扫描、GPU
雷达、噪声、畸变或 IMU，不能用来验证 SLAM。速度直接施加在底盘 link 系，
地面接触由 Gazebo Sim 物理引擎处理。当前真值适配限于此内联场景，不支持
嵌套模型、语义相对位姿或其他形状；扩展世界时需同步扩展感知适配。

本机验证结果：Gazebo Sim 合约断言 11 项通过；目标 `(-2, 0)` 在 15 s
仿真内到达，误差约 0.0954 m。中央障碍后方 `(4, 0)` 尚未通过：MPC 在
约 `(0.913, 1.606)` 处全局规划返回 `kUnsafe` 并停车，25 s 后距目标
3.48 m；PID 对比同样未到达。该结果仅证明基础闭环可运行，绕障规划仍需排查。

## 迁入的 guganav 资源

场地、机器人和传感器模型、贴图、二维地图及点云归档集中在
[`assets/guganav`](../../assets/guganav/README.md)。该目录包含来源清单与许可证，
不再引用主目录中的旧仓库。运行 `python3 scripts/guganavAssets.py --extract`
可离线校验并还原点云；`source scripts/guganavResources.sh` 设置模型搜索路径，
`runGazeboSim.sh` 自动加载该环境。

这些是原始静态资源，世界保留上游 Ignition 插件，整车描述仍为 xmacro。
当前原生 Gazebo Sim 感知只适配盒体/平面，尚未适配这些网格场地；因此默认
运行测试场不变，不能将迁移完成解释为完整旧仿真运行时已移植。
