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
