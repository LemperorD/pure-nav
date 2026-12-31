# Pure Nav 全仓库 API 手册

这份手册面向使用、扩展和集成本仓库的开发者，以**当前工作区源码**为准。
提供 [离线 HTML](API_MANUAL.html) 和 Markdown，HTML 支持章节目录、全文搜索、
上/下一个匹配及浏览器打印。适用平台为本工程实际使用的 Linux / C++17；Web 服务为 Python，
浏览器客户端为原生 JavaScript。文档整理不改变业务接口或程序行为。

## 1. 范围、阅读顺序与模块索引

导航章节纳入原 [导航 API 参考](NAVIGATION_API.md) 的调用约定、工厂、SLAM、
地形、规划、控制、运行时、地图与验证索引；原导航文档中的仿真和 Web 内容在本手册
独立章节扩展。自瞄章节与重新整理的 [自瞄 API 参考](AUTO_AIM_API.md) 共用同一来源。
专题文档和精确声明附录均可由脚本重新生成。

| 模块 / 本手册章节 | 主要命名空间、入口 | CMake 目标 |
|---|---|---|
| 2 公共数据与工厂 | `pure::core`，`data/*.hpp`、`factory/*.hpp` | `pure_nav_core` |
| 3 硬件驱动与 IPC | `pure::driver`，Livox/Hik/Serial | `pure_nav_livox_driver`、`pure_nav_hik_driver`、`pure_nav_serial_driver` |
| 4 导航 | `pure::slam/planner/controller/perception/navigation/app`，`nav_common` | `pure_nav_slam`、`pure_nav_perception`、`pure_nav_planner`、`pure_nav_controller`、`pure_nav_runtime`、`pure_nav_navigation_tools` |
| 5 自瞄 | `pure::autoaim` 工厂、`pure::core::IDetector/ITracker/IAimSolver` | `pure_nav_auto_aim` |
| 6 仿真 | `pure::simulation`，`simulation.hpp`、`gazebo_sim.hpp` | `pure_nav_simulation` |
| 7 可视化和快照 | `pure::ui`，`debug_snapshot.hpp`、`visual/viewer.hpp` | `pure_nav_ui_snapshot`、可选 `pure_nav_ui_visual` |
| 8 Web HTTP / Python / 浏览器 | `src/ui/web/server.py`、`parameters.py`、`scene.js` | 由 `pure_nav_ui_process` 装配 |
| 9 公共库和标定 | `pure::common`、`bspline_optimizer`、`imu_calibration` | 见该章节 |
| 10 进程与线程 | `pure::app`，`app_common/*.hpp` | `pure_nav_app_common` 及各进程目标 |
| 11 CLI、配置和可选依赖 | `bin/`、`config/`、`scripts/` | 默认完整构建与可选 SDK |
| 12 验证和维护 | 文档再生成、链接校验、模块测试索引 | 文档生成无需重编译 C++ |
| 13 / 14 精确声明与 Python 符号 | 去重后的头文件原文；Python 调用签名 | 与当前工作区同步 |

业务接入优先依赖 core 接口和各模块工厂。产品 `detail` 类、算法内核及仿真 System
属于模块扩展接口；可用并不代表跨版本 ABI 稳定。第三方源码树、原 ROS 工程、测试
内部辅助类和生成的资源不作为本仓库稳定 API；其来源或使用入口在相应模块注明。

推荐顺序：先读第 2 章，再选择驱动/导航/自瞄/仿真链路；调用 Web 的工具直接查
第 8 章。需要完整字段类型、默认值或重载时在声明附录搜索头文件或方法名。

## 2. 公共数据、坐标与工厂

入口位于 `src/core`，链接 `pure_nav_core` 后包含 `data/...`、`factory/...`。
该目标为 INTERFACE 库，对外传递 C++17 和 Eigen。

### 2.1 通用类型与时钟

| 类型 / 规则 | 含义 |
|---|---|
| `Timestamp` | 有符号 64 位 ns；导航、自瞄使用主机单调时钟 |
| `Vec3d,Quaterniond,Pose3D` | Eigen 向量/四元数；位姿包含 position 和 orientation |
| `DataHeader` | `stamp_ns,sequence,session,frame`；同一次输入链路保留消息身份 |
| `Frame` | Unknown=0、Map=1、Odom=2、Base=3、Lidar=4、Camera=5、Gimbal=6 |
| `DataStatus` | Unavailable=0、Valid=1、Stale=2、Invalid=3 |
| SI 单位 | 位置 m、速度 m/s、角度 rad、角速度 rad/s；像素和配置中明确声明的 ms/us 除外 |
| 四元数 | C++ Eigen 构造顺序 `(w,x,y,z)`；JSON 数组为 `[x,y,z,w]` |

设备时间 ticks、雷达设备 ns、仿真 `time_s`、主机单调 ns、Unix 毫秒是不同时间域。
不得仅乘换算比例就认为已同步。定位/检测时间对应采样，不是处理结束时间。
来源重启应更换 session，不能只将 sequence 归零。图像、共享占据和 SDK 缓冲的
所有权在各模块说明；有 vector/string 的进程内对象不得直接作为共享内存布局。

### 2.2 数据族导航

| 头文件 | 核心数据 |
|---|---|
| `data/nav_ds.hpp` | `PointCloudMap,ImuSample,LocalizationInput,NavigationState,TerrainMap,RobotCapability,NavigationGoal,PlanningInput,Trajectory,ControlInput,ChassisCommand` |
| `data/autoaim_ds.hpp` | `Image,DetectionFrame,CameraModel,ObserverState,AutoAimInput,TargetState,AimSolution` |
| `data/simulation_ds.hpp` | `SimulationState`：世界系真值及仿真秒数 |

`NavigationState.linear_velocity` 在参考系，angular_velocity 为车体系；
`ChassisCommand` 的线/角速度均为车体系。仿真真值的两种速度为世界系。
`valid_until_ns` 是有效期，不代替来源时间、定位状态、观测年龄、会话和地图版本检查。

### 2.3 统一产品与类型化工厂

| API | 生命周期 / 返回 |
|---|---|
| `IProduct::init()` | 初始化或重置；失败抛异常，初始化本身不负责应用线程编排 |
| `IProduct::getFreq() const noexcept` | 算法为建议 Hz；驱动为输出实测 Hz；0 的含义由产品说明 |
| `IFactory::createProduct()` | `unique_ptr<IProduct>`，创建未初始化的新产品，拒绝空结果 |
| `ITypedFactory<T>::createTypedProduct()` | 保留产品族类型的 `unique_ptr<T>` |
| `ConcreteFactory<Product,Factory>::create()` | 具体产品类型；支持保存构造回调，空回调/空结果抛异常 |

| 产品族 | 基类 / 工厂 | 具体工厂别名 |
|---|---|---|
| 驱动 | `IDriver` / `IDriverFactory` | `DriverFactory<Product>` |
| 导航 | `INavigationProduct` / `INavigationFactory` | `NavigationFactory<Product>` |
| 自瞄 | `IAutoAimProduct` / `IAutoAimFactory` | `AutoAimFactory<Product>` |
| 仿真 | `ISimulation` / `ISimulationFactory` | `SimulationFactory<Product>` |

产品调用线程与资源启动不同：驱动有显式 start/stop，仿真由调用线程 step，导航
由应用线程编排，自瞄当前顺序调用。不要对所有产品套用同一“init 后自动运行”假设。
独占产品不可跨线程并发调用，明确标注线程安全的快照/公共工具除外。

## 3. 硬件驱动与共享内存 API

驱动边界输出传感器数据或原始串口字节，不承担 SLAM、自瞄模型推理和底盘协议解算。
模块说明见 [驱动目录](../../../src/driver/README.md)。命名空间 `pure::driver`。

### 3.1 驱动产品生命周期

`core::IDriver` 提供 `module/start/stop/running/sharedMemoryName/getFreq`，继承
`IProduct::init`。`DriverModule` 为 Livox=0、Serial=1、Hik=2。
工厂别名分别为 `LivoxDriverFactory`、`SerialDriverFactory`、`HikDriverFactory`。

```cpp
#include "hik_driver/hik_driver.hpp"

auto config = pure::driver::loadHikConfig();
pure::driver::HikDriverFactory factory([config] {
  return std::make_unique<pure::driver::HikDriver>(config);
});
auto camera = factory.create();
camera->init();
camera->start();
// 通过 HikSharedMemory 读取图像；异常和退出路径也必须 stop。
camera->stop();
```

构造保存配置；init 准备设备/IPC 资源；start 启动线程；stop 请求并等待线程结束。
生命周期由装配线程串行调用；重复 start 保持运行、重复 stop 可接受。运行中不允许
init。正常 stop 后可重新 start；重新 init/创建者重启会建立新 IPC 会话，消费者须重连。
`running()` 反映采集线程，不等同于已连接设备。getFreq 不足两个样本或停止时为 0。

### 3.2 Livox 雷达

入口 `livox_driver/livox_driver.hpp`、`livox_types.hpp`。

| API | 参数、返回和限制 |
|---|---|
| `defaultLivoxConfigPath()` / `loadLivoxConfig(path=default)` | 默认 `config/driver/livox.yaml`；只解析/校验，不连接设备 |
| `LivoxConfig::valid(error=nullptr)` | bool 校验，失败可写错误文本 |
| `LivoxDriver(config)` / 默认构造 | 保存配置；默认构造供兼容 start(config) |
| `start(const LivoxConfig&)` | 兼容入口，bool 表示启动成功，不能据此认定雷达已连接；重复启动 false |
| `waitForLidar(timeout_ms)` | 超时 ms；0 查询，负数无限等；已绑定 true |
| `connected()/handle()/serialNumber()/lidarIp()/model()` | 设备连接和身份；字符串返回副本 |
| `config()` | 配置引用，不跨 init/start 留存使用 |
| `setPointCloudCallback(callback)` | 在点云工作线程同步调用；数据引用仅回调期间有效 |
| `setImuCallback(callback)` | 在惯性工作线程同步调用 |
| `latestFrame(out)/latestImu(out)` | 最近样本的副本，尚无数据 false |
| `stats()/resetStats()` | 包/帧/丢弃统计快照及重置；不重置频率统计 |

回调中禁止调用 stop 或长期阻塞。SDK 原始包处理与点云、惯性工作线程分开；
共享环上的写入顺序不表示设备采样时间顺序。惯性样本区分 raw 与换算后的 SI 字段；
发送给算法/标定时用 m/s² 与 rad/s 的字段。设备 ns 仍需上层对齐到主机时钟。

| 离线解码 API | 行为 |
|---|---|
| `livoxPointSize(data_type)` / `livoxDataTypeName(data_type)` | 点数据类型的大小/名称 |
| `livoxReadTimestamp(bytes[8])` | 读取设备时间字段 |
| `decodePointPacket(packet,out,use_second_echo)` | 将原始包追加到 PointCloudFrame.points；单位已转换，返回解码点数 |
| `decodeImuPacket(packet,acc_is_g,gyro_is_rad_s,out)` | 按原始单位配置转 SI；单样本/数组重载以附录为准 |
| `FrameAssembler::push(packet,out)` | 新 frame_cnt 或兜底时间窗结束上一帧时返回 true |
| `FrameAssembler::flush(out)` | 冲刷未完成帧；尚无组帧 false |
| `reset()/setUseSecondEcho()/useSecondEcho()` | 清组帧历史/回波选择；查询 assembling/currentFrameIndex/currentPointNum |

组帧器无线程、无内部锁，独占调用。收到 IPC 覆盖缺口后应 reset，避免拼成伪完整扫描。
配置含 SDK JSON 路径、雷达选择、消息格式、流开关、单位、队列容量、超时与共享内存容量。
精确字段及默认值见 `LivoxConfig` 附录，协议示例见 [传感器管线](../architecture/SENSOR_DATA_PIPELINE.md)。

### 3.3 Hik 相机与 RGB8 图像

入口 `hik_driver/hik_driver.hpp`、`hik_driver/hik_shared_memory.hpp`。
`defaultHikConfigPath/loadHikConfig` 默认读取 `config/driver/hik.yaml`；
`HikConfig::validate()` 失败抛异常。USB/GigE、SN/IP/index、曝光、增益、触发、
超时和图像区容量按配置选择，输出固定为紧密 RGB8，与相机原始像素格式分开。

| 数据 / API | 含义 |
|---|---|
| `HikFrameInfo` | `timestamp_ns` 主机收到图像时的单调 ns；`device_ticks` 未换算设备时钟；`frame_number,width,height,stride,data_size` |
| `HikFrame` | `info,pixels,sequence`；vector 只在进程内，pixels 为自有 RGB 字节 |
| `HikSharedMemory(name,max_bytes,create)` | 排他创建或连接固定容量的最新完整图像区；不可复制 |
| `write(info,pixels)` | 仅创建者可写；验证 `stride=width*3`、`data_size=stride*height` 后完整复制 |
| `read(frame,missed=nullptr)` | 深拷贝最新帧，没新帧 false；missed 为本连接跳过的发布数 |

只保留最新帧，以 flock 覆盖整帧复制防止撕裂。消费者游标独立。创建者析构解除名称，
已映射消费者不自动连接新实例。驱动时间戳为取帧时刻，**不是已同步的曝光中点**；
接入自瞄前由相机适配层完成时刻定义、会话编号和 `core::Image` 转换。

### 3.4 串口原始字节通道

入口 `serial_driver.hpp`，默认配置 `config/driver/serial.yaml`。
`SerialConfig` 为 `device,baud,shmName,capacity`，默认 `/dev/ttyUSB0`、115200、
`/pure_nav_serial`、256。原始 8N1，支持 9600/19200/38400/57600/115200/230400。

`SerialMessage{timestampNs,size,bytes[1024]}`；一次读取是字节块，不保证一块一协议帧。
`sharedMemoryName()` 为接收环，发送环追加 `_tx`。业务进程向发送环写 SerialMessage，
驱动处理部分串口写入；入环成功不代表设备收到或应答。设备断开/非法发送长度等
使工作线程停止，应用应监测 running。解帧、校验、设备命令和看门狗由协议适配层负责。

### 3.5 IPC 与进程内队列的区别

| 通道 | 默认名称 / 容量 | 数据与行为 |
|---|---|---|
| Livox 环 | `/pure_nav_livox` / 1024 槽 | `LivoxMessage`，point packet=1 / SI imu sample=2 |
| 串口 RX / TX | `/pure_nav_serial`、`/pure_nav_serial_tx` / 各 256 槽 | 固定布局 `SerialMessage` |
| Hik 最新图像区 | `/pure_nav_hik` / 24 MiB 像素区 | 最新完整 RGB8，一次 read 复制整帧 |

`pure::common::SharedRingBuffer<T>(name,capacity,create)` 使用 v2 逐槽 seqlock 实现 POSIX 广播。
v1 与 v2 布局不兼容，升级时须停止旧会话并同步重启所有读写端。
写者等待槽位超时（1 秒）会抛出 std::runtime_error。
未发布时读取立即返回 false，输出对象不变且 missed 为零。跨轮询 2 秒无进展时跳过该槽，
下次读取成功时通过 missed 报告累计缺口。
T 须 standard-layout 且 trivially-copyable，不含指针等进程私有引用。
`write(message)` 发布；`read(message,missed)` 无新消息 false，每个连接有独立游标，
首次从当前最旧可读样本开始。满环覆盖旧数据，不提供确认、持久化或零拷贝。
名称以单个 `/` 开头；排他创建拒绝已有环；权限 0600，同用户、同布局、同容量、兼容 ABI。
创建和初始化有短窗口，连接失败可有限重试。异常退出的残留对象不会被自动清空。

不要混用三种队列：进程内 `RingBuffer<T>` 满时部分写、调用者加锁；驱动
`BlockingQueue<T>` push 不等空位并按策略丢弃；应用 `BoundedQueue<T>` 满时背压。
这些接口在公共库/线程章节另有说明。

## 4. 导航 API

本章纳入原导航手册的主体；Web 与仿真详见第 8、6 章。

### 4.1 数据与调用约定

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

### 4.2 产品与工厂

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

### 4.3 SLAM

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

### 4.4 地形与三维占据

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

### 4.5 全局与局部规划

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

### 4.6 控制与 MPC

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

### 4.7 Runtime 与设备后端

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

### 4.8 地图文件与调试快照

`pure::navigation::readPointMap(path)` 和 `writePointMap(path,map)` 位于
`nav_common/map_io.hpp`，链接 `pure_nav_navigation_tools`。
XYZ/XYZI 文本，允许空行和整行 # 注释；至少五个有限点；格式不保存时间及会话。
写入用同目录临时文件原子替换，失败保留旧文件；不承诺断电持久化。

`pure::ui::writeDebugSnapshot(path,state,map,global_route,trajectory,extras={})`，
链接 `pure_nav_ui_snapshot`。Extras 为 occupancy、goal、accepts_goals、goal_status。
JSON 版本 1；64 位时间/标识编码为字符串，非有限数为 null。输出端负责传入有界
点云/轨迹；占据层内部抽样最多 20000 个 occupied 体素。每个路径只允许一个发布者。

### 4.9 接入与验证索引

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


## 5. 自瞄 API

本章与重写后的专题手册共用正文，按当前产品和实现边界整理。

### 5.1 链路、所有权与时间

```text
AutoAimBackend::next → AutoAimInput
  image → IDetector::detect → DetectionFrame
  input + detections → ITracker::track → TargetState
  target snapshot + prediction request → ITracker::predict → TargetPrediction
  prediction + observer + now_ns → IAimSolver::solve → AimSolution
  → AutoAimBackend::publish
```

进程在单线程中顺序执行，不创建推理流水线程。一个可变产品实例由一个调度线程
独占，多个相机或并发任务应创建独立实例。工厂返回 `unique_ptr`；图像拥有像素，
SDK 推理输出复制到自有张量后再返回。不要将已经归还相机 SDK 的缓冲伪装为有效图像。

| 项目 | 约定 |
|---|---|
| 长度、角度、速度 | m、rad、m/s、rad/s；图像坐标为像素 |
| 时间 | `Timestamp=int64_t`，主机单调 ns；图像时刻应为曝光中点 |
| 帧身份 | `DataHeader{stamp_ns,sequence,session,frame}`；重启来源更换 session |
| 像素格式 | `PixelFormat`：Unknown=0、Mono8=1、Bgr8=2、Rgb8=3 |
| 相机坐标 | 针孔坐标约定：+z 光轴向前、+x 向右、+y 向下；外参须匹配实际安装 |
| 观察者与目标 | `base_pose`、目标位置及速度使用观察者消息头参考系 |
| 解算输出 | `Frame::kBase`，yaw 绕 z，pitch 输出约定为向上正；设备侧完成零位和符号映射 |
| 状态 | `DataStatus`：Unavailable=0、Valid=1、Stale=2、Invalid=3 |
| 跟踪状态 | `TrackingState`：Lost=0、Acquiring=1、Tracking=2、Predicting=3 |

同帧身份、曝光时刻姿态和标定有效性属于输入契约，不能把最新云台反馈直接配给历史图像。
当前 tracker 的实际检查范围见第 5.7 节，不应据接口注释推断已实现完整同步保护。

### 5.2 公共数据结构

入口：[autoaim_ds.hpp](../../../src/core/data/autoaim_ds.hpp)，链接 `pure_nav_core`。

| 类型 | 字段与意义 |
|---|---|
| `Image` | `header,width,height,stride_bytes,format,pixels`；缓冲至少 `stride_bytes*height` 字节，允许行填充 |
| `ImageRect` / `ImagePoint` | `x,y,width,height` / `x,y`，原图左上为原点 |
| `DetectResult` | `bounding_box,confidence,class_id,color_id,keypoints`；`-1` 类别/颜色表示未知 |
| `DetectionFrame` | 原图 `header`、执行 `status` 和检测数组；`kValid` + 空数组为成功未检出 |
| `GimbalState` | `header,pitch,yaw,roll,pitch_rate_rps,yaw_rate_rps,status` |
| `CameraModel` | `calibrated,intrinsics,distortion,camera_in_gimbal`；外参将相机点变换至云台系 |
| `ObserverState` | `header,base_pose,gimbal,status`；调用者提供曝光时刻的同步快照 |
| `AutoAimInput` | `image,camera,observer`，一次自瞄更新的全部输入 |
| `TargetState` | `header,track_id,pose,velocity,tracking,confidence,valid_until_ns` |
| `TargetPredictionRequest` | `start_ns,step_ns,count`；含当前控制时刻的采样网格 |
| `TargetPredictionPoint` | `stamp_ns,pose,velocity`；模型预测时刻的靶位、姿态及瞬时速度 |
| `TargetPrediction` | `header,track_id,tracking,confidence,valid_until_ns,points`；保留原估计来源的控制序列 |
| `AimSolution` | `header,track_id,yaw_rad,pitch_rad,valid_until_ns,status,control_mode,yaw_rate_rps,pitch_rate_rps`；角度/速度执行模式显式区分，不代表设备已执行 |

网络检测的四角点顺序为**左上、左下、右下、右上**；颜色连通域产品只给出一个质心，
不得以角点索引解释它。`DetectResult` 新增颜色字段后，使用该结构的二进制模块需重编译。

### 5.3 产品接口和工厂

入口：[autoaim_factory.hpp](../../../src/core/factory/autoaim_factory.hpp)，
算法库 `pure_nav_auto_aim`。`AutoAimModule` 的 Detector/Tracker/Solver 值为 0/1/2。

| API | 输入与返回 |
|---|---|
| `IAutoAimProduct::module()` | 查询模块类别 |
| `IDetector::detect(const Image&)` | 返回 `DetectionFrame` |
| `ITracker::track(const AutoAimInput&, const DetectionFrame&)` | 返回 `TargetState` |
| `IAimSolver::solve(const TargetPrediction&, const ObserverState&, Timestamp)` | 返回 `AimSolution` |
| `defaultDetectorConfigPath(name="color_detector")` | 检测模块参数的绝对路径 |
| `defaultTrackerConfigPath(name="constant_velocity")` | 跟踪模块参数的绝对路径 |
| `defaultSolverConfigPath(name="gimbal")` | 解算模块参数的绝对路径 |
| `makeDetectorFactoryFor(name)` / `makeTrackerFactoryFor(name)` / `makeSolverFactoryFor(name)` | 按算法名创建 `unique_ptr<core::IAutoAimFactory>` |
| `makeDetectorFactory(path=default)` / `makeTrackerFactory(path=default)` / `makeSolverFactory(path=default)` | 显式 YAML 参数文件创建工厂 |

工厂阶段校验参数并保存快照，修改 YAML 不会影响已有工厂。每次
`createTypedProduct()` 返回独立、尚未初始化的产品。未知名称、非法字段/版本、
数值越界会抛 `invalid_argument`。模块参数路径基于编译时模块位置，不依赖运行 cwd。

```cpp
#include "autoaim_common/detector.hpp"

auto factory = pure::autoaim::makeDetectorFactoryFor("onnxruntime");
auto product = factory->createTypedProduct();
auto& detector = dynamic_cast<pure::core::IDetector&>(*product);
product->init();  // 此时加载模型、创建会话；失败抛异常。
auto detections = detector.detect(image);
if (detections.status == pure::core::DataStatus::kValid) {
  // detections.detections 允许为空。
}
```

### 5.4 三种网络检测产品

入口：[neural_product.hpp](../../../src/auto_aim/autoaim_common/detector/neural_product.hpp)。
产品在 `pure::autoaim::detail`；业务装配优先使用上述工厂。

| 名称 | 产品 | 模型 / 推理设备 | 特有配置 |
|---|---|---|---|
| `cuda` | `CudaDetector` | TensorRT 10+ / CUDA，加载预先构建的 `.engine` | `device_id` |
| `onnxruntime` | `OnnxRuntimeDetector` | ONNX Runtime CPU EP，ONNX；启用图优化 | `num_threads` |
| `openvino` | `OpenVinoDetector` | OpenVINO ONNX 或 IR，按配置编译到 CPU/GPU 等设备 | `device` |
| `color_detector` | `ColorDetector` | CPU 颜色连通域，无神经网络模型 | 见第 5.6 节 |

`NeuralDetector::Options` 包含 `network: detector::NetworkOptions` 与
`frequency_hz`；每个产品构造函数接收此 Options。公共生命周期：

| API | 行为、失败与线程 |
|---|---|
| `init()` | 释放旧会话，校验模型文件并创建新会话；失败抛异常且不会继续使用旧会话 |
| `getFreq() const noexcept` | 返回建议调度 Hz，不自动创建定时器 |
| `detect(image)` | 同步预处理、推理、后处理，保留原图消息头；坏输入、未初始化、推理失败返回 `kInvalid`，清空部分结果 |
| `lastError() const noexcept` | 返回最近失败原因的内部字符串引用；成功检测后清空，不能跨并发调用持有使用 |

三个 SDK 可同时编入同一库。某 SDK 未启用时对应产品类型仍存在，`init()` 明确
报不可用；不会静默替换为其他后端。初始化失败可读取 `lastError()`；调用方还应捕获异常。
RGB/BGR/Mono 均可输入，缓冲和行跨度先校验。

### 5.5 模型契约、预处理与配置

参考 [RobotPilots 装甲板模型部署库](https://github.com/SZURPVision/26_NNDeployment_Lib_and_Detection_Models)，
固定模型版本、哈希与许可说明见 [模型目录](../../models/robotpilots/README.md)。
此处的输出契约不适用于任意普通 YOLO 模型。

| `model_format` | 典型输入 | 输出形状 | 候选字段 |
|---|---|---|---|
| `robotpilots_v5` | `[1,3,640,640]` | `[1,N,22]` | 0–7 四角点，8 总体 logit，9–12 颜色，13–21 数字类别 |
| `robotpilots_v8` | `[1,3,480,640]` | `[1,21,N]` | 0–3 颜色，4–12 类别，13–20 四角点 |

V5 对总体 logit 做稳定 Sigmoid；V8 取最高类别分数。类别 0–8 分别为哨兵、英雄、
工程、3/4/5 号步兵、前哨站、基地底部、基地顶部。颜色 0 蓝、1 红、2 白、3 紫；
紫色始终丢弃。V8 特定版本不再识别部分旧类别，编号仍按原输出契约保留。

共享预处理将图像转 RGB，按比例双线性缩放、以灰度 124 居中填充，生成 NCHW，
像素乘 `input_scale`。后处理还原原图角点，剔除非有限、越界、退化框，执行跨类别
外接矩形 IoU NMS，再按置信度限制数量。本层不包含白色装甲板的历史颜色关联策略。

参数位于 `src/auto_aim/autoaim_common/detector/backends/<名称>/config.yaml`：

| 参数 | 约束 / 作用 |
|---|---|
| `version,algorithm` | 版本 1；algorithm 与所属产品名称一致 |
| `frequency_hz` | `(0,10000]`，建议 Hz |
| `model_path` | 非空，路径相对本模块 YAML 所在目录解析；文件在 init 时检查 |
| `model_format` | 上表两个枚举；不自动按张量猜测普通 YOLO 版本 |
| `input_width,input_height` | 整数 `[1,8192]`，实际静态模型尺寸必须相符；动态输入固定为本配置尺寸 |
| `input_scale` | `(0,1]`；固定下载版本 ONNX/IR 实测使用 `1.0`，其他导出需核对范围 |
| `confidence_threshold` | `(0,1)` |
| `nms_threshold` | `(0,1]`，IoU |
| `max_detections` | `[1,10000]`，NMS 后结果上限 |
| `target_color` | -1 保留蓝红白，0/1/2 只保留对应颜色 |
| `device_id` | CUDA 非负设备编号，仅 cuda 配置接受 |
| `num_threads` | `[1,1024]` CPU intra-op 线程数，仅 onnxruntime 接受 |
| `device` | 非空 OpenVINO 设备名称，仅 openvino 接受 |

TensorRT 使用 profile 0，要求一个输入、一个输出、线性 device 张量及可由输入形状
确定的输出维度。SDK 边界支持 FP32/FP16，公共张量为自有 `vector<float>`。
自定义外部插件、打包 I/O、数据相关动态输出不在当前实现范围。

```bash
python3 scripts/fetchArmorModel.py
# 在目标 NVIDIA 设备上创建匹配的 engine：
trtexec --onnx=assets/models/robotpilots/armor_v8.onnx \
  --saveEngine=assets/models/robotpilots/armor_v8.engine --fp16
```

CMake：`PURE_NAV_DETECTOR_TENSORRT`、`PURE_NAV_DETECTOR_ONNXRUNTIME`、
`PURE_NAV_DETECTOR_OPENVINO` 支持 AUTO/ON/OFF。AUTO 找到 SDK 即启用，ON 缺失即
配置失败。SDK 查找支持第三方安装前缀，以及 `TENSORRT_ROOT`、`ONNXRUNTIME_ROOT`、
`OpenVINO_DIR`。输入范围和完整接入细节见
[检测实现分析](../../../src/auto_aim/autoaim_common/detector/README.md)。

算法扩展接口位于 `detector/armor_network.hpp`：`validate`、`elementCount`、
`validateInputShape`、`validateOutputShape`、`preprocess`、`postprocess`、
`floatToHalf`、`halfToFloat`；`InferenceEngine::infer` 及三个 `make*Engine` 工厂
用作内部同步推理桥接。直接调用内核前应验证 Options，图像视图不拥有像素。

### 5.6 颜色检测原型

`ColorDetector` 包装 `detector/color_detector.hpp` 的 `detect(rgb,width,height,stride,options)`。
内核按颜色欧氏距离提取四邻域连通域，按面积降序输出；置信度为框内前景占比。
参数为 `target_rgb` 三通道 `[0,255]`、`tolerance`、`min_area`、
`max_detections` 和 `frequency_hz`。产品输出类别 0、一个面积质心关键点，颜色字段保持未知。
`init()` 无跨帧状态，坏像素布局返回无效检测；它不依赖网络会话的初始化标志。

### 5.7 跟踪与实际检查边界

工厂入口 `autoaim_common/tracker.hpp`，当前算法 `constant_velocity`。
`ConstantVelocityTracker::init()` 清除滤波、身份及时间历史；未 init 调用 track 抛
`logic_error`。每次按 `observer.header.stamp_ns` 推进；重复/倒退时间返回 `kLost`。

实现选取**严格大于** `min_confidence` 的最高分检测，按固定 `target_size_m` 与
检测框宽高估深；可用宽/高各给一个深度，再取平均。相机点经过
`camera_in_gimbal → Rz(yaw)Ry(pitch)Rx(roll) → base_pose` 转到观察者参考系，
再做六维恒速卡尔曼更新。观测跳变距离超过 `gate_distance_m` 时重置并增加 track_id。
首个有效轨迹 ID 为 1。无观测在 `max_prediction_s` 内预测，超期 Lost；当前实现
不输出 Acquiring 状态，目标朝向保持单位四元数。

| 配置 | 当前默认 |
|---|---|
| `frequency_hz` | 30 |
| `target_size_m` | `[0.135,0.055]` m |
| `max_prediction_s` | 0.3 s |
| `process_noise,measurement_noise` | 5.0、0.05 |
| `gate_distance_m,min_confidence` | 1.0 m、0.3 |

当前代码只以 observer 的总 status 和 camera.calibrated 作为观测前置条件，尚未
逐项校验 `DetectionFrame.status`、检测与图像的 header 一致性、云台自身 status、
完整标定矩阵或坐标变换有限性。调用方必须提供满足契约的输入，并自行拦截失败检测。
关键点、类别、颜色和畸变数组目前不参与估深；没有四点 PnP、多目标关联、
按装甲板大小选尺寸或完整云台安装平移。这些是实现边界，不能当作已实现能力。

### 5.8 几何云台解算与闭环控制

`ITracker::track()` 更新图像时刻估计，`predict(TargetPredictionRequest)` 只读生成
控制时刻起的状态序列；`IAimSolver::predictionRequest(now_ns)` 定义所需网格。
首点必须为 now_ns；PID/几何解算仅用首点，MPC 使用后续点，不在控制层重建目标运动。
序列保留原始估计时间和身份，期限截断尾部，时域不足或时间错配使 MPC 返回无效解。

入口 `autoaim_common/solver.hpp`，算法 `gimbal`，产品 `GimbalSolver`。
`init()` 无跨帧状态。`solve(target,observer,now_ns)` 在目标 Lost、observer 非 Valid、
目标过期或两者参考系不一致时返回 `kInvalid`。实现将预测序列首点的位置经 base_pose 逆变换，
减 `gimbal_offset_m` 后求 `atan2(y,x)` 和 `atan2(z,hypot(x,y))`；水平距离小于
`1e-9` 或角度非有限时无解。有效解输出 base 系、保留 track_id，期限为
`min(target.valid_until_ns, now_ns + validity_s)`。设备输出前仍需检查有效性及期限。

默认 `frequency_hz:100`、`gimbal_offset_m:[0,0,0]`、`validity_s:0.1`。
此接口提供几何跟随角度，不包含弹道、发射控制、延迟补偿或机械限位。

`gimbal_pid` / `gimbal_mpc` 由 `GimbalController` 接入同一工厂，输出
`AimSolution.control_mode=kVelocity`，`yaw_rate_rps/pitch_rate_rps` 为设备速度环指令。
`yaw_rad/pitch_rad` 保留瞄准参考角；原 `gimbal` 输出 `kPosition`。
控制器要求有效、未过期且曝光时刻同步的 `kBase` 云台角度/角速度反馈，
目标和观察者位于同一参考系。PID 包含速度前馈、反馈阻尼及抗饱和积分；
MPC 预测一阶速度环响应并求解有界角速度 QP，固定迭代预算内不收敛则返回无效零速。
目标/会话切换、长间隔或失效输入重置历史。详细参数与模型见
[云台控制指南](../guides/GIMBAL_CONTROL.md)。

### 5.9 设备后端与进程配置

入口 `autoaim_common/runtime/autoaim_backend.hpp`，命名空间 `pure::app`。

| API | 契约 |
|---|---|
| `AutoAimBackend::next(AutoAimInput&)` | 有界返回；kWaiting=0、kReady=1、kFinished=2 |
| `AutoAimBackend::publish(const AimSolution&)` | 有界输出回调；按 control_mode 执行，根据 status/期限决定设备动作 |
| `loadAutoAimBackend(library_path,config_path)` | 返回绑定销毁函数与 dlclose 的独占句柄 |
| `loadAutoAimConfig(path)` | 解析算法名及 backend 路径；不加载动态库，算法名由工厂验证 |

动态库必须导出：

```cpp
extern "C" pure::app::AutoAimBackend* pure_nav_create_autoaim_backend(const char* config);
extern "C" void pure_nav_destroy_autoaim_backend(pure::app::AutoAimBackend* backend);
```

这是同编译器/同结构定义的 C++ ABI，函数名称使用 C linkage；不是跨语言稳定 C ABI。
所有捕获对象和 SDK 资源须在卸载动态库前销毁，销毁函数不得抛异常。

`config/autoaim.yaml` 的 `algorithms.detector/predictor/gimbal` 选择名称，backend
为相对该 YAML 的动态库路径，可由命令行 `--backend` 覆盖。无后端时正常运行入口报错，
因为输入图像、标定和同步姿态需要设备提供。`--check-config` 只做静态校验，
不证明 SDK、模型、相机或云台可用。进程遇到 Waiting 等待 1 ms，Finished 退出。
算法 getFreq 在当前顺序进程中不承担独立调度。

### 5.10 示例与验证入口

```bash
bin/pure_nav_auto_aim_process --config config/autoaim.yaml --check-config
bin/pure_nav_auto_aim_process --config config/autoaim.yaml --backend /path/to/lib.so
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R autoaim --output-on-failure
bin/test/test_armor_inference onnxruntime assets/models/robotpilots/armor_v8.onnx v8 1
bin/test/test_armor_inference openvino assets/models/robotpilots/armor_v8.xml v8 1
```

`autoaim_contracts` 检查基础工厂/检测/跟踪/解算；`autoaim_armor_detector` 检查
图像预处理、模型解码、FP16、失败状态、参数与工厂快照。真实模型诊断需对应 SDK，
可追加 `image.rgb width height` 检查实际检出。单元测试不代表真实相机精度或云台标定。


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
`scripts/runSimulation.sh` 直接组织仿真、Web 和可选 GUI，支持 world/robot/team/gui 等资源选择。
`--gui` 同时启用渲染传感器，需要 Ogre2 和可用图形环境。

```bash
bash scripts/runSimulation.sh --single --world rmuc_2026 --robot lidar_chassis_robot --team blue --gui
bin/tools/pure_nav_simulation_cli --config config/simulation.yaml --steps 100 --fast
bin/tools/pure_nav_sim_robot --vx 0.1 --gimbal-yaw 0.5 --duration 5 --output /tmp/robot.csv
bin/pure_nav_sim_navigation --duration 10 --fast --snapshot /tmp/pure-nav-sim-check.json
```

`pure_nav_sim_robot` 用于底盘/云台控制诊断和 CSV；`pure_nav_sim_navigation` 使用
真实规划/控制产品构成真值导航闭环。fast 模式必须有时长且禁用 Web 目标。
模型/场地生成、视觉网格缓存和原资源许可见仿真模块 README；不会加载原 ROS
导航的 PCD/二维地图。本手册不将原 guganav 启动参数当作本工程稳定 API。

## 7. 可视化、快照协议与渲染接口

导航线程不直接操作窗口。发布者写固定版本 JSON，Pangolin 和 Web 独立读取同一文件。
配置入口是 `config/ui.yaml`，路径相对 YAML；默认只有 Web 启用。可视化不改变地图、
算法时钟、线程状态或导航授权。

### 7.1 C++ 发布接口

头文件 `ui/debug_snapshot.hpp`，链接 `pure_nav_ui_snapshot`。

```cpp
pure::ui::writeDebugSnapshot(path, state, map, global_route, trajectory, extras);
```

`extras` 为 `SnapshotExtras{occupancy,goal,accepts_goals,goal_status}`，默认可省略。
occupancy 是 `shared_ptr<const GridMap3D>`，函数只读取快照。父目录自动创建，同目录
唯一临时文件写好后原子替换；失败抛异常并保留旧文件。每个输出路径只允许一个发布者。

调用方负责限频以及传入点云/轨迹的大小。`NavigationRuntime::debugSnapshot()`
提供已限制至地图 20000 点、路径各 2000 点的副本；不要误以为直接调用写函数一定会
对所有传入点云/轨迹限长。写函数内部将占据体素抽样到最多 20000 个已占据格。
导航入口约 20 Hz 写快照，退出前再写最终帧；文件写入错误记录告警。

### 7.2 版本 1 JSON 字段

| 字段 | 类型 / 单位 / 意义 |
|---|---|
| `version` | 整数 1 |
| `published_ms` | Unix 毫秒数，用于浏览器数据年龄 |
| `state_age_ms` | 发布时定位单调时间距发布者当前单调时钟的年龄，非负 ms |
| `state` | header + `status,valid_until_ns,position,orientation,velocity` |
| `map` | header + `points`，每点 `[x,y,z]` m |
| `global_route,trajectory` | header + `status,valid_until_ns,task_id,points` |
| `occupancy` | header + `resolution_m,points`；points 是已占据体素中心，非完整栅格 |
| `accepts_goals` | 是否配置为自主模式且启用 Web 信箱 |
| `goal` | `task_id,task,status,target`；status 为信箱处理标识，target 为 XYZ |
| `age_ms,stale` | HTTP 服务读取时派生字段，原始发布文件不必包含 |

header 展开为 `stamp_ns,session,sequence,frame`。所有 ns/64 位身份字段及 task_id
以十进制**字符串**编码；不要在 JavaScript 中先 Number 再转字符串。
`frame`、status、task 是整数枚举。state.status 是 `LocalizationState`，
route.status 是 `PlanStatus`，不能当作 `DataStatus` 解释。
四元数 `[x,y,z,w]`，非有限数值写为 null，不输出 JSON NaN/Infinity。

```json
{
  "version": 1,
  "published_ms": 1795939200000,
  "state_age_ms": 10,
  "state": {
    "stamp_ns": "123456789000", "session": "42", "sequence": "100", "frame": 1,
    "status": 1, "valid_until_ns": "123556789000",
    "position": [0,0,0], "orientation": [0,0,0,1], "velocity": [0,0,0]
  },
  "map": {"stamp_ns":"123456789000","session":"42","sequence":"1","frame":1,"points":[]},
  "global_route": {"stamp_ns":"0","session":"42","sequence":"0","frame":1,"status":0,"valid_until_ns":"0","task_id":"0","points":[]},
  "trajectory": {"stamp_ns":"0","session":"42","sequence":"0","frame":1,"status":0,"valid_until_ns":"0","task_id":"0","points":[]},
  "accepts_goals": false
}
```

以上是字段格式示例，时间与 session 是占位值，不可直接用于运行请求。
HTTP 读取上限 8 MiB；快照版本/结构错误返回 503。过期但结构正确的快照仍返回 200，
`stale = age_ms + state_age_ms > 3000`。显示保留旧帧并标注过期，不能据此继续控制。

### 7.3 Pangolin 本地接口

头文件 `ui/visual/viewer.hpp`，可选目标 `pure_nav_ui_visual`：

| API | 合同 |
|---|---|
| `runViewer(snapshot,stop_requested={})` | 在**主线程**创建和运行窗口；每 200 ms 读版本 1 文件；正常关闭返回 0，窗口等失败抛异常 |
| `viewerInterrupted() noexcept` | 查询退出原因相关状态，供 UI 入口区分用户中断和外部服务退出 |

支持点云、完整车体姿态轴、全局/局部路径、跟随、图层、暂停及视角复位。
输入有非有限数值等无效内容时拒绝该帧。通过 `PURE_NAV_UI_VISUAL=ON` 构建并将
`visual.enabled` 置 true；构建缺少视觉能力却启用时配置校验会拒绝。
`pure_nav_ui_process` 负责 Web 子进程的启动回收，Web 意外退出会反馈给 UI 主进程。

### 7.4 浏览器渲染扩展

`src/ui/web/scene.js` 的全局 `MapScene` 是前端内部扩展类，不是 npm 包：

| 调用 | 输入 / 返回 |
|---|---|
| `new MapScene(canvas)` | 创建 WebGL 上下文、shader 和缓冲；不可用抛 Error，应用可回退 Canvas |
| `draw(layer,camera)` | layer 包含 points、header 和可选 resolution_m；上下文丢失 false，否则绘制/隐藏后 true |

camera 字段：`width,height,dpr,center[3],zoom,azimuth,elevation,top,visible,voxel,pointSize`。
尺寸为 CSS 像素，dpr 为设备像素比，角度 rad，center 为世界 XYZ。voxel 且分辨率
有效时绘制真实立方体，否则绘制点。非有限点跳过。
GPU 缓冲复用键包含 session/frame/sequence/stamp_ns/resolution_m/点数；发布者更改
内容时必须更新身份，不能保持同一消息头只更换坐标。

`app.js` 负责轮询和交互：默认 20 Hz，可选 10/5 Hz；前一请求完成后再调度下一次，
不叠加请求。行驶轨迹最多 5000 点，参考系/会话变化清空；选点限俯视，显示状态和
导航目标接口分开。前端没有通用机器人命令 SDK，集成优先使用下一章 HTTP。

驱动原始点云/图像诊断另见 `bin/test/test_driver_ui` 与
[驱动可视化说明](../../../src/driver/README.md)，不依赖导航快照或 SLAM。

### 7.5 驱动诊断消费者扩展

目标 `pure_nav_driver_monitor` 对外提供 `driver_monitor.hpp` 和
`camera_monitor.hpp`，命名空间 `pure::driver::test_ui`。源码虽位于 test_driver/ui，
但该目标与手工诊断程序随默认驱动构建生成；它是诊断扩展接口，不是运动控制接口。

| API | 返回和并发 |
|---|---|
| `DriverMonitor(const LivoxConfig&)` | 保存 IPC 配置，不初始化 SDK、不等待硬件 |
| `DriverMonitor::poll()` | 有界消费最多 512 消息；未连接时约每 500 ms 重试 |
| `DriverMonitor::snapshot()` | 线程安全有界副本：连接/错误、包帧数、missed/invalid/time_rewinds、最新点云/IMU及最近最多 1000 个 IMU |
| `CameraMonitor(HikConfig)` | 保存图像共享内存名称与大小，不打开 MVS |
| `CameraMonitor::poll()` | 读取最新帧；未连接约每 500 ms 重试 |
| `CameraMonitor::snapshot()` | `CameraSnapshot`：attached、frames、missed、invalid、fps、received、error 和只读共享 image |

poll 与 snapshot 可并发，消费者不创建/删除生产者环。attached 仅表示映射成功，
不表示生产者仍在发布；missed 是共享内存发布缺口，不直接代表 UDP 或相机网络丢帧。
驱动重启后应重新创建消费者以连接新会话。

## 8. Web HTTP 与 Python API

实现入口 [server.py](../../../src/ui/web/server.py)。服务为标准库
`ThreadingHTTPServer`，只暴露固定资源、导航快照、目标信箱和白名单参数。
默认 `0.0.0.0:8080`，当前为可信局域网无账号认证模式。同源检查是请求来源保护，
不是用户鉴权。没有 WebSocket、SSE、直接底盘速度或自瞄控制 HTTP 接口。

### 8.1 路由总表

| 方法 / 路径 | 成功返回 | 主要失败 |
|---|---|---|
| `GET /` | 200 导航工作台 HTML | 固定资源不可读取时由服务处理异常 |
| `GET /parameters` | 200 参数表单 HTML | 同上 |
| `GET /app.js,/scene.js,/style.css` | 200 固定 JS/CSS | 其他未列入路由 404 |
| `GET /parameters.js,/parameters.css` | 200 参数页资源 | 未知路径 404 |
| `GET /api/snapshot` | 200 版本 1 快照，加 age_ms/stale | 缺失、过大、坏格式/版本 503 |
| `POST /api/goal` | 202 `{"task_id":"...","status":"queued"}` | 400/403/409/503，见下文 |
| `GET /api/parameters` | 200 `{"files":[{"id","name","path"},...]}` | 服务未启用 503 |
| `GET /api/parameters?id=<id>` | 200 `id,content,revision,fields` | 未知 ID/非法文件/编码 400，服务未启用 503 |
| `POST /api/parameters/validate` | 200 `valid:true,saved:false,diff,revision,fields` | 400/403/409/503 |
| `POST /api/parameters/save` | 200；有改动时 saved:true、新 revision 和 backup | 400/403/409/503 |

统一响应设置 no-store、nosniff、同源 CSP。支持 `Accept-Encoding: gzip` 时，超过
1024 字节的响应使用 gzip level 1，并给出 Content-Encoding/Vary。错误体有 JSON
也有 text/plain，客户端应先检查 Content-Type，不能对所有错误无条件解析 JSON。

### 8.2 写请求通用约束

两个参数 POST 和目标 POST 均要求：`Content-Type: application/json`、
`X-Pure-Nav: 1`；不接受 Transfer-Encoding。必须提供正 Content-Length。
Origin 若存在，必须精确等于 `http://` + Host；省略 Origin 的命令行客户端仍需
自定义请求头。当前没有 TLS/代理头感知接口约定。

### 8.3 导航目标请求与信箱

请求必须恰好含 7 个字段，cancel 也必须包含全部字段：

```json
{"action":"go","x":4.0,"y":0.0,"z":0.0,"yaw":0.0,"frame":1,"session":"42"}
```

| 字段 | 约束 |
|---|---|
| action | go 或 cancel |
| x,y,z | 有限数字，绝对值 ≤100000，单位 m；bool 不作为数值 |
| yaw | 有限数字，绝对值 ≤100，rad |
| frame | 整数 1=Map 或 2=Odom，与当前快照相同 |
| session | 与当前 state.session 完全一致，使用读取到的十进制字符串 |

正文 ≤4096 字节。服务要求新鲜快照、`accepts_goals:true`、
`state.status==1`（Tracking）及 frame/session 匹配，才接受请求。
HTTP 服务不判断几何可达性；最终导航运行时仍会执行地形/规划/控制检查。

| 状态码 | 意义 |
|---|---|
| 202 | 已写入信箱，不表示导航已接收、更不表示到达 |
| 400 | 字段集合、数值、长度、JSON 等非法；部分快照解析失败也走该路径 |
| 403 | 自定义头/内容类型/Transfer-Encoding/Origin 不符合 |
| 409 | 当前模式、定位新鲜度、参考系或 session 不允许 |
| 503 | 快照/信箱文件 I/O 不可用 |

服务生成单调递增 task_id 字符串、Unix `issued_ms` 与 300 秒 `expires_ms`，
同目录临时文件原子替换 `<snapshot>.goal.json`。后写覆盖，单操作者模型。
导航 `GoalMailbox::poll(path,state,wall_ms,now_ns)` 由决策线程消费，将墙钟请求换成
短期单调 lease；启动前签发或超过 30 秒未消费的请求拒绝，任务最多 300 秒。
已接管后取消、过期、损坏或会话变化保持 Hold，不恢复后端旧任务。

通过 `GET /api/snapshot` 的 `goal.task_id/status` 观察消费情况：idle、accepted、
cancelled、expired、rejected、session_changed；disabled 不接收目标，stopped 为仿真停止。
使用前先读当前快照，将 session/frame 原样放入请求；不要复用手册示例值。

```bash
curl -s http://127.0.0.1:8080/api/snapshot
# request.json 根据上一条响应的 session/frame 构造。
curl -i http://127.0.0.1:8080/api/goal \
  -H 'Content-Type: application/json' -H 'X-Pure-Nav: 1' \
  --data-binary @request.json
```

### 8.4 参数表单读取模型

固定白名单位于 `parameters.CONFIGS`，API 返回当前列表，客户端不应硬编码文件数。
包含导航/驱动/SLAM/规划/控制/占据/自瞄四种检测/跟踪/解算/进程/UI/仿真。
没有任意路径读取或模型二进制上传接口。

`GET /api/parameters?id=onnxruntime` 示例结构：

```json
{
  "id":"onnxruntime",
  "content":"原 YAML 文本，含注释",
  "revision":"原始文件字节的 SHA256",
  "fields":[{
    "id":"[\"input_width\"]", "path":["input_width"],
    "label":"模型输入宽度", "group":"基本参数", "type":"integer",
    "value":640, "unit":"", "help":"", "readonly":false
  }]
}
```

字段 type 为 boolean/integer/number/string/vector/list；枚举字段可含
`options:[{value,label}]`。field.id 是 path 数组序列化的 JSON 字符串，嵌套字段例
`["algorithms","detector"]`。使用读取结果的 ID、类型和 options，不自行生成显示字段。
`algorithm/version` 只读；YAML 别名、重复键、过深结构或不支持的混合序列会拒绝。

### 8.5 参数校验、保存和冲突

请求恰好是下列一种形状，values/content 不能同时出现：

```json
{"id":"onnxruntime","values":{"[\"num_threads\"]":4},"revision":"读取时的 SHA256"}
```

旧工具可用 `{"id":"...","content":"完整 YAML","revision":"..."}`。
values 按原语法树位置替换改动值，保留其余注释/排版；修改列表长度可能改成行内表示。
结果由真实 C++ 配置加载器校验，不打开设备或初始化推理模型。

| 状态码 / 字段 | 规则 |
|---|---|
| 200 / valid | 通过语法、表单与原生模块配置校验 |
| saved | validate 恒 false；save 仅内容确有变化时为 true，无变化不备份 |
| diff | 当前文本到候选文本的 unified diff |
| revision | 未保存时保留请求版本，保存成功返回新 SHA256 |
| backup | 有改动且保存成功时出现，相对仓库的备份文件路径 |
| 400 | 参数结构、类型、范围、只读、未知字段、配置归属等无效 |
| 403 | 请求头/Origin 不符合 |
| 409 | revision 过期或校验期间文件被改动，需重新读取合并 |
| 503 | 校验程序缺失/超时、I/O 或备份失败、参数服务未启用 |

原文件最大 256 KiB；HTTP JSON 传输体上限为 `6*256KiB+4096`，用于容纳转义。
固定路径不得被符号链接或硬链接重定向。保存先校验同目录临时文件，再备份至
`run/parameter_backups/<id>-<time_ns>.yaml`，保留权限后原子替换。备份不自动清理。
服务内保存串行化；外部编辑器不受该锁控制，revision/再次比对用于检测冲突。

**保存不热更新已有工厂或进程，不自动重启。** UI 地址/端口也需重启生效。
客户端应展示 diff、结果和冲突，不能把 200 saved:false 当作已应用到运行中的设备。

### 8.6 可复用的 Python 接入接口

这些是源码级嵌入接口，不作为稳定 wheel 分发；导入路径为 `src/ui/web`。

| API | 参数与行为 |
|---|---|
| `server.load_snapshot(path: Path)` | 有界读取/解析版本 1，加 age_ms/stale；I/O 或格式错抛异常 |
| `server.access_urls(host,port)` | 返回可访问 URL；0.0.0.0 时枚举本机 IPv4 和回环 |
| `server.Handler(...,snapshot,parameters=None)` | HTTP handler；不传 ParameterStore 时参数接口 503 |
| `ParameterStore(root=ROOT,validator=None)` | 仓库路径和原生校验器；默认 `bin/pure_nav_config_check` |
| `catalog()/target(key)/read(key)` | 文件清单、已检查固定路径、内容+版本+公开字段 |
| `update(request,save=False)` | 校验或保存，返回 HTTP 路由使用的响应 dict；ConflictError 表示版本冲突 |
| `revision(raw)` | SHA256 原字节，不对重新序列化的 YAML 求摘要 |
| `fields_from_yaml(content,kind)` | 含源码定位的内部表单字段；不直接当外部 API 返回 |
| `public_fields(content,kind)` | 去除内部定位信息，供客户端使用 |
| `patch_fields(content,kind,values)` | 严格检查值并局部替换，返回新 YAML 文本 |

完整源码签名与 docstring 在 Python 符号附录。独立启动不需要快照已经存在：

```bash
python3 src/ui/web/server.py --snapshot run/navigation.json --host 127.0.0.1 --port 8080
```

## 9. 公共工具与 IMU 标定 API

### 9.1 YAML 配置工具

头文件 `config/yaml.hpp`，目标 `pure_nav_config`，命名空间 `pure::common::config`。

| API | 行为 |
|---|---|
| `load(path)` | 加载映射根，递归拒绝重复键；格式/I/O 的 YAML 错误转 invalid_argument |
| `uniqueKeys(node,context)` | 递归检查重复键，序列元素也检查 |
| `keys(node,allowed,context)` | 严格字段白名单，不代替必填值读取 |
| `value<T>(node,name)` | 必须存在且为 scalar，再按 YAML 转 T |
| `number(node,name,allow_zero=false)` | 有限正数，允许零时为非负 |
| `count(node,name)` | 正整数，范围须可放入 size_t |
| `version(root)` | 可省略 version，显式给出时只支持 1；模块可自行要求必填 |
| `resolve(file,name)` | 非空 name 相对 file 的绝对父目录解析，空字符串返回空路径 |
| `moduleFile(directory,filename="config.yaml")` | 模块目录须为绝对路径，结果文件存在，否则异常 |

配置路径通常相对 YAML 所在位置；日志环境目录等另有 cwd 约定，不能全局推断。
修改文件不更新已创建的算法工厂快照。

### 9.2 坐标变换树

`geometry/frame_transforms.hpp`，目标 `pure_nav_geometry`，
`pure::common::FrameTransforms`。坐标名称独立于 core::Frame 枚举。

| API | 参数 / 返回 |
|---|---|
| `setTransform(parent,child,parent_from_child)` | 每个 child 一个 parent；更新/重新挂接，拒绝空名称、环和非刚体 |
| `lookup(target,source)` | source→target 的 Eigen Isometry3d，同名为单位，不连通抛 out_of_range |
| `canTransform(target,source)` | 查询是否可组合 |
| `transformPoint(target,source,point)` | 旋转+平移 |
| `transformVector(target,source,vector)` | 只旋转 |
| `transformPose(target,source,source_from_object)` | 完整位姿变换 |

共享锁读取、独占锁更新；不包含时间历史、插值、时钟同步或去畸变。批量点云可先
lookup 一次再自行批量应用。所有长度单位由调用者统一。

### 9.3 环与驱动队列

| 类型 / 目标 | 方法与语义 |
|---|---|
| `pure::common::RingBuffer<T>` / `pure_nav_ring_buffer` | `write(ptr,count)/read(ptr,count)` 返回实际元素数；capacity/getOccupied/getFree/clear；满时部分写、不覆盖，非线程安全，构造后读写不分配 |
| 兼容 `ringbuffer<T>` | 进程内 RingBuffer 的全局别名 |
| `pure::common::SharedRingBuffer<T>` / `pure_nav_shared_ring` | 共享广播环，write/read/name；跨进程逐槽 seqlock，满时覆盖旧数据，见驱动章节 |
| `pure::driver::BlockingQueue<T>` | `reset(capacity,policy)/push(item)/pop(out,timeout_ms)/close()`，以及 size/capacity/dropped/closed；push 永不等空位，满时 DropOldest 或 DropNewest |
| `pure::driver::DriverFrequency` / 驱动支持目标 | `reset()/tick()/get()`，原子字段；一个采集线程记录、多个线程查询，少于两个样本为 0；产品停止时的返回由驱动控制 |

RingBuffer 只接受可平凡复制的非 cv 元素，容量/计数以元素为单位，不是字节。
BlockingQueue 默认空容量只用于稍后 reset；reset 需确认没有其他线程访问。
应用层带背压的 BoundedQueue 与上述丢弃式传感器队列不是同一类型。

### 9.4 日志库

`log/log.hpp`，`pure_nav_log`，命名空间 `pure::common::log`。

| API | 行为 |
|---|---|
| `parseLevel(string)` | trace/debug/info/warn/error/off，小写，非法抛 invalid_argument |
| `configure(Options)` | 验证并打开文件后替换配置，失败保留原配置 |
| `configureFromEnvironment(process)` | 读取 PURE_NAV_LOG_*，文件命名 `<process>-<pid>.log` |
| `enabled(level)` | 至少一路接收该等级时 true |
| `write(level,component,message,source=nullptr,line=0,function=nullptr)` | 线程安全同步输出，运行期异常不传播 |
| `flush()` | 刷新用户态缓冲，不执行 fsync |
| `PN_LOG_TRACE/DEBUG/INFO/WARN/ERROR(component,...)` | 流式拼接并附调用点，过滤时不计算消息参数 |

Options 有公共/终端/文件等级、console、file、color、max_file_bytes、backup_count。
默认 stderr INFO、自动终端颜色，文件未启用。默认轮转 10 MiB、保留三份备份。
环境变量为 `PURE_NAV_LOG_LEVEL/CONSOLE_LEVEL/FILE_LEVEL/COLOR/DIR`；DIR 相对 cwd。
文件写入/轮转失败时回退 stderr，重新 configure 可恢复。每个文件只允许一个进程
写入。同步日志含锁和磁盘 I/O，不承诺实时延迟，不能在信号处理函数里调用。

### 9.5 通用滤波与 B 样条

`filters.hpp`，目标 `pure_nav_common_libs`，命名空间 `pure::common`。
`Filter<T>` 提供 update(value)、apply(vector)、reset；当前显式实例化 float/double。
apply 会先 reset，输出与输入等长。各实例由调用者串行使用。

| 产品 | 构造参数 / 行为 |
|---|---|
| `SlidingWindowFilter<T>` / `MovingAverageFilter<T>` | 正窗口长度，未满窗口按已有样本均值 |
| `MedianFilter<T>` | 正窗口长度；偶数样本取两中值均值 |
| `FirstOrderLowPassFilter<T>` | alpha∈(0,1]；首样本为初值，EMA |
| `KalmanFilter1D<T>` | process_noise、measurement_noise、初值、初始误差；不会以首样本自动替换构造初值 |

`bspline_optimizer/bspline_optimizer.hpp`，目标 `pure_nav_bspline`，
`bspline_optimizer::BSplineOptimizer` 是独立二维几何优化工具：

| API | 输入 / 输出 |
|---|---|
| 构造 `BSplineConfig` | 阶数、平滑/距离/ESDF 权重、迭代数、走廊、安全距离等 |
| `fit(path)` | XY 航点拟合，返回 bool；完整 7 阶需足够点，短路径降低有效阶数 |
| `optimize(num_samples=200)` | 返回路径、曲率、控制点、代价和收敛指标的 BSplineResult |
| `sample(N)/curvatureAt(u)/computeCurvatureEnergy()` | 采样、局部曲率、积分曲率能量 |
| `isFitted()/state()/config()` | 查询及访问内部状态；可变 state 仅供懂得维护不变量的调用者 |

BSplineState 的 costmap/ESDF 数组是非拥有指针，调用期必须有效且布局/单位一致。
此工具输出不是底盘运动授权，导航产品仍执行地形和碰撞检查。BasisCache/detail
辅助结构是算法内部接口，不建议业务直接依赖。旧 `pure_math_tools.hpp` 只有一组
遗留函数声明，当前 common 目标未提供对应实现，不列为可链接的公共数学 API。

### 9.6 IMU 六面标定

头文件 `imu_calibration/calibrator.hpp`，目标 `pure_nav::imu_calibration`
（别名对应 `imu_calibration_core`），命名空间 `imu_calibration`。

| API | 合同 |
|---|---|
| `Settings::validate()/to_yaml()/from_yaml(node)` | 校验/序列化标定设置 |
| `Calibrator(settings={})` | 独占采样状态，不自动打开传感器 |
| `add(stamp,accel,gyro,frame_id="")` | stamp 秒、包含重力的比力 m/s²、gyro rad/s；返回 optional Event |
| `reset_pending()` | 清待采集状态，保留已完成面 |
| `completed_count()/has_face(index)/active_face()/remaining_faces()` | 已完成面数、单面、当前面及剩余描述 |
| `solve() const` | 六面求解与质量检查，返回 YAML::Node；条件不满足抛异常 |
| `write_result(path,result)` | 父目录须存在，同目录临时文件+fsync+原子 rename，失败保留旧结果 |

单线程 API，输入时刻须正且严格递增，frame_id 不可混用。移动、断流或坏样本可
重置当前面，完成面保留。默认每面静止 1.5 s、采样 5 s 且至少 200 点。输出为三轴
对角 bias/scale；静止六面不能辨识陀螺仪比例系数，结果会明确标记。

```cpp
imu_calibration::Calibrator calibrator;
auto event = calibrator.add(stamp_s, acceleration, angular_velocity, "livox_imu");
if (calibrator.completed_count() == 6) {
  auto result = calibrator.solve();
  // 在驱动收包线程之外保存；父目录由调用者创建。
}
```

更完整的采样单位、CLI、质量与噪声约定见
[标定说明](../../../src/utils/calibration/imu_calibration/README.md)。

## 10. 应用进程管理与线程 API

头文件位于 `app_common/`，命名空间 `pure::app`，通用头链接
`pure_nav_app_common`；进程监督实现由 `pure_nav` 等应用目标装配。
导航特有运行状态、设备回调和 Web 信箱见导航章节，自瞄回调见自瞄章节。

### 10.1 总入口进程监督

入口 `process_supervisor.hpp`，采用普通函数和 `Process` 结构，不要求继承管理类。

| API | 行为 |
|---|---|
| `Process{name,args,pid}` | args 包含可执行文件及参数，不经 shell 展开；pid 未启动为 -1 |
| `loadProcesses(path)` | 启动前验证全部启用进程，并解析 executable/config 绝对路径 |
| `startProcess(Process&)` | 启动独立进程组，记录组首 PID；失败抛异常 |
| `processExited(const vector<Process>&)` | 非阻塞检查，任一常驻子进程退出或回收错误时 true |
| `stopProcesses(vector<Process>&)` | 逆序停止，超时强制结束并回收进程组，已启动 PID 置 -1，可重复调用 |

`bin/pure_nav` 读取 `config/pure_nav.yaml`。子进程意外退出会使整组被停止，
不存在本接口承诺的自动重启策略。程序不是 shell，参数中的 `$变量`、通配符或管道
不会展开。子进程需响应信号并有界退出。

### 10.2 驱动进程配置

`DriverConfig` 保存 use_livox/use_serial/use_hik 和三个具体配置。
`loadDriverConfig(path)` 读取非空、不重复的 modules 列表，支持 livox/serial/hik，
再调用各驱动的默认参数加载器。模块选择文件不复制设备内部参数，未知模块拒绝。
该函数静态加载配置，不启动采集线程。

### 10.3 有界应用队列

`BoundedQueue<T>(capacity)` 要求容量正，采用 mutex/condition_variable。

| 方法 | 行为 |
|---|---|
| `push(value,stop,cancelled)` | 满时等待空位；关闭、停止或外部取消时 false |
| `pop(out,stop)` | 等待最早数据；停止或关闭且排空时 false |
| `close()` | 禁止新写入并唤醒等待者；未设置停止时消费者可排空已接收数据 |

取消标志不属于条件变量，等待以 10 ms 为轮询界限。close 没有重开 API；stop 为 true
时 pop 会停止而不继续排空。该队列用于任务管线背压，不适合直接阻塞硬件 SDK 收包回调。

### 10.4 WorkerGroup 和周期任务

| API | 行为 |
|---|---|
| `WorkerGroup::launch(work)` | 启动协作线程，返回索引；线程异常保存首个异常并请求整组停止 |
| `stopFlag()/requestStop()` | 只读 atomic 标志/请求协作停止，不强制中断算法 |
| `fail(exception_ptr)` | 保存首个异常并停止 |
| `join(index)/joinAll()` | 协调线程等待指定/全部线程 |
| `rethrowIfFailed()` | 全部回收后由协调线程重新抛异常 |
| 析构 | 请求停止并回收尚在运行的线程 |
| `runPeriodic(frequency_hz,stop,tick)` | tick 收到 steady_clock time_point 和实际 dt 秒；Hz∈(0,10000] |

WorkerGroup 的创建/launch/join 由协调线程串行执行，停止标志和异常登记可并发。
work/tick 必须有界返回或检查停止；框架不能中断阻塞设备调用。周期等待不会突发补算
错过的周期，实际控制必须使用传入 dt，而不是固定写死 1/frequency。

### 10.5 UI 进程的双端生命周期

UI 配置含 snapshot、visual.enabled、web.enabled、web.host/port，至少启用一种视图。
Web-only 模式直接 exec Python 服务；双端模式先启动 Web 子进程，再在主线程创建
Pangolin，窗口退出或父进程结束负责回收 Web。Web 异常退出会使 UI 报错，便于监督器
发现；该双端辅助类属于 `ui.cpp` 内部实现，不作为公共 C++ API。

## 11. 命令行、参数入口与可选依赖

下表列主要稳定入口；完整选项以相应程序 `--help` 和源码为准。
常驻程序通过 SIGINT/SIGTERM 退出。配置校验成功通常为退出码 0，失败为 1；
算法诊断、测试和标定工具的额外退出码分别说明。

### 11.1 可执行文件

| 程序 | 主要选项 / 作用 |
|---|---|
| `bin/pure_nav` | `--config FILE --check-config`，进程组总入口 |
| `bin/pure_nav_driver_process` | `--config FILE --check-config`；另保留 livox/serial/hik、baud、共享内存等覆盖参数 |
| `bin/pure_nav_navigation_process` | `--config FILE --backend LIB.so --check-config` |
| `bin/pure_nav_auto_aim_process` | `--config FILE --backend LIB.so --check-config` |
| `bin/pure_nav_ui_process` | `--config FILE --check-config` |
| `bin/pure_nav_config_check` | `kind candidate.yaml [original.yaml]`，供参数服务校验临时文件；kind 支持模块归属 |
| `bin/pure_nav_sim_navigation` | 真值闭环，支持 `--config`、`--snapshot`、`--planner`、`--controller`、`--spin-rate`、`--goal`、`--duration`、`--fast`、`--trace`、`--trace-poses`、`--render-sensors`、`--require-arrival`、`--check-config`、`--autoaim-config`、`--autoaim-snapshot` |
| `bin/tools/pure_nav_slam_cli` | `--algorithm superlio|pointlio|fasterlio|fastlio2 --config FILE [scan.txt ...]`；模式/先验/输出由配置读取 |
| `bin/tools/pure_nav_simulation_cli` | `--config FILE --check-config --steps N --fast`，同步物理入口 |
| `bin/tools/pure_nav_sim_robot` | vx/vy/yaw-rate/gimbal-yaw/gimbal-pitch/duration/output/fast/render-sensors，物理控制诊断 |
| `bin/tools/imu_calibration_cli` | `--input CSV|- --config FILE --frame-id NAME --output FILE` |
| `bin/test/test_driver_ui` | 驱动共享内存取流与诊断，可选图形能力，见驱动 README |
| `bin/test/test_armor_inference` | `backend model v5|v8 input_scale [image.rgb width height]`，真实网络检查 |

导航仿真用 `--profile` 输出分阶段耗时，用 `--record DIR` 启用自动 MCAP 录包。
`--record-start-motion`、`--record-stationary-stop`、`--record-event-hold` 均以秒为单位。
实机导航读取 `recording.directory`，详见[录包与性能采样](../guides/RECORDING_AND_PROFILING.md)。

不将示例 shell 中省略号当作实际命令参数；字符串路径通过单独 argv 传入。
IMU 标定 CLI 退出 0 成功、1 参数/格式/求解错误、2 输入结束但六面未完成；未完成不写结果。

### 11.2 配置组织与参数文件索引

进程配置选模块/算法，算法内部 YAML 保存参数；路径按该文件所在目录解析。
`--check-config` 不打开硬件、模型或物理引擎，不证明运行条件已满足。
旧工厂持有快照，保存 YAML 后重启或重建工厂才会生效。

下表自动同步参数 Web 白名单，是可由服务读取/修改的配置；SDK 网络 JSON、
原算法资源及其他部署文件不因存在于仓库就自动成为写接口。

| ID | 名称 | 文件 | 原生校验 kind |
|---|---|---|---|
| `navigation` | 导航进程 | [config/navigation.yaml](../../../config/navigation.yaml) | `navigation` |
| `driver` | 驱动选择 | [config/driver.yaml](../../../config/driver.yaml) | `driver` |
| `hik` | 海康相机 | [config/driver/hik.yaml](../../../config/driver/hik.yaml) | `hik` |
| `livox` | Livox 雷达 | [config/driver/livox.yaml](../../../config/driver/livox.yaml) | `livox` |
| `serial` | 底盘串口 | [config/driver/serial.yaml](../../../config/driver/serial.yaml) | `serial` |
| `pointlio` | Point-LIO | [config/slam/pointlio.yaml](../../../config/slam/pointlio.yaml) | `slam:pointlio` |
| `superlio` | Super-LIO | [config/slam/superlio.yaml](../../../config/slam/superlio.yaml) | `slam:superlio` |
| `fasterlio` | Faster-LIO | [config/slam/fasterlio.yaml](../../../config/slam/fasterlio.yaml) | `slam:fasterlio` |
| `fastlio2` | FAST-LIO2 | [config/slam/fastlio2.yaml](../../../config/slam/fastlio2.yaml) | `slam:fastlio2` |
| `rog_map` | ROG-Map 占据地图 | [config/perception/rog_map.yaml](../../../config/perception/rog_map.yaml) | `rog_map` |
| `astar` | A* 规划 | [src/navigation/nav_common/planner/backends/astar/config.yaml](../../../src/navigation/nav_common/planner/backends/astar/config.yaml) | `planner:astar` |
| `astar_bspline` | A* B-Spline 规划 | [src/navigation/nav_common/planner/backends/astar_bspline/config.yaml](../../../src/navigation/nav_common/planner/backends/astar_bspline/config.yaml) | `planner:astar_bspline` |
| `pct` | PCT 分层规划 | [src/navigation/nav_common/planner/backends/pct/config.yaml](../../../src/navigation/nav_common/planner/backends/pct/config.yaml) | `planner:pct` |
| `jps` | JPS 规划 | [src/navigation/nav_common/planner/backends/jps/config.yaml](../../../src/navigation/nav_common/planner/backends/jps/config.yaml) | `planner:jps` |
| `grid_esdf_ego` | 2D ESDF + EGO 局部规划 | [src/navigation/nav_common/planner/backends/grid_esdf_ego/config.yaml](../../../src/navigation/nav_common/planner/backends/grid_esdf_ego/config.yaml) | `planner:grid_esdf_ego` |
| `grid_esdf_minco` | 2D ESDF + MINCO 局部规划 | [src/navigation/nav_common/planner/backends/grid_esdf_minco/config.yaml](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco/config.yaml) | `planner:grid_esdf_minco` |
| `grid_esdf_minco_opt` | 2D ESDF + MINCO 优化局部规划 | [src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml](../../../src/navigation/nav_common/planner/backends/grid_esdf_minco_opt/config.yaml) | `planner:grid_esdf_minco_opt` |
| `grid_esdf_neupan` | 2D ESDF + NeuPAN 局部规划 | [src/navigation/nav_common/planner/backends/grid_esdf_neupan/config.yaml](../../../src/navigation/nav_common/planner/backends/grid_esdf_neupan/config.yaml) | `planner:grid_esdf_neupan` |
| `grid_esdf_mppi` | 2D ESDF + MPPI 局部规划 | [src/navigation/nav_common/planner/backends/grid_esdf_mppi/config.yaml](../../../src/navigation/nav_common/planner/backends/grid_esdf_mppi/config.yaml) | `planner:grid_esdf_mppi` |
| `jps_bspline` | JPS B-Spline 规划 | [src/navigation/nav_common/planner/backends/jps_bspline/config.yaml](../../../src/navigation/nav_common/planner/backends/jps_bspline/config.yaml) | `planner:jps_bspline` |
| `omni_pid` | 全向 PID 控制 | [src/navigation/nav_common/controller/backends/omni_pid/config.yaml](../../../src/navigation/nav_common/controller/backends/omni_pid/config.yaml) | `controller:omni_pid` |
| `mpc` | MPC 控制 | [src/navigation/nav_common/controller/backends/mpc/config.yaml](../../../src/navigation/nav_common/controller/backends/mpc/config.yaml) | `controller:mpc` |
| `autoaim` | 自瞄进程 | [config/autoaim.yaml](../../../config/autoaim.yaml) | `autoaim` |
| `color_detector` | 自瞄颜色检测 | [src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/color_detector/config.yaml) | `detector:color_detector` |
| `cuda` | 装甲板检测 · TensorRT/CUDA | [src/auto_aim/autoaim_common/detector/backends/cuda/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/cuda/config.yaml) | `detector:cuda` |
| `onnxruntime` | 装甲板检测 · ONNX Runtime | [src/auto_aim/autoaim_common/detector/backends/onnxruntime/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/onnxruntime/config.yaml) | `detector:onnxruntime` |
| `openvino` | 装甲板检测 · OpenVINO | [src/auto_aim/autoaim_common/detector/backends/openvino/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/openvino/config.yaml) | `detector:openvino` |
| `rune_onnxruntime` | 能量机关检测 · ONNX Runtime | [src/auto_aim/autoaim_common/detector/backends/rune_onnxruntime/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/rune_onnxruntime/config.yaml) | `detector:rune_onnxruntime` |
| `rune_openvino` | 能量机关检测 · OpenVINO | [src/auto_aim/autoaim_common/detector/backends/rune_openvino/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/rune_openvino/config.yaml) | `detector:rune_openvino` |
| `rune_cuda` | 能量机关检测 · TensorRT | [src/auto_aim/autoaim_common/detector/backends/rune_cuda/config.yaml](../../../src/auto_aim/autoaim_common/detector/backends/rune_cuda/config.yaml) | `detector:rune_cuda` |
| `outpost` | 前哨站预测 | [src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/outpost/config.yaml) | `tracker:outpost` |
| `rune_small` | 小能量机关预测 | [src/auto_aim/autoaim_common/tracker/backends/rune_small/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/rune_small/config.yaml) | `tracker:rune_small` |
| `rune_large` | 大能量机关预测 | [src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/rune_large/config.yaml) | `tracker:rune_large` |
| `constant_velocity` | 自瞄恒速跟踪 | [src/auto_aim/autoaim_common/tracker/backends/constant_velocity/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/constant_velocity/config.yaml) | `tracker:constant_velocity` |
| `vehicle_ekf` | 自瞄整车 EKF | [src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml](../../../src/auto_aim/autoaim_common/tracker/backends/vehicle_ekf/config.yaml) | `tracker:vehicle_ekf` |
| `gimbal` | 自瞄云台解算 | [src/auto_aim/autoaim_common/solver/backends/gimbal/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal/config.yaml) | `solver:gimbal` |
| `gimbal_ballistic` | 云台弹道与发射许可 | [src/auto_aim/autoaim_common/solver/backends/gimbal_ballistic/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_ballistic/config.yaml) | `solver:gimbal_ballistic` |
| `gimbal_pid` | 云台 PID 控制 | [src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_pid/config.yaml) | `solver:gimbal_pid` |
| `gimbal_mpc` | 云台 MPC 控制 | [src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml](../../../src/auto_aim/autoaim_common/solver/backends/gimbal_mpc/config.yaml) | `solver:gimbal_mpc` |
| `processes` | 进程总入口 | [config/pure_nav.yaml](../../../config/pure_nav.yaml) | `processes` |
| `ui` | 调试界面 | [config/ui.yaml](../../../config/ui.yaml) | `ui` |
| `simulation_autoaim` | 自瞄虚拟相机仿真 | [config/simulation/autoaim.yaml](../../../config/simulation/autoaim.yaml) | `simulation_autoaim` |
| `simulation` | guganav 场景仿真 | [config/simulation.yaml](../../../config/simulation.yaml) | `simulation` |

完整字段规则见各模块章节和 [参数体系](../guides/CONFIGURATION.md)，入口速查见
[参数目录索引](../../../config/README.md)。
默认共享内存、端口和模型等只是配置默认值，不能据文档跳过读取运行配置。

### 11.3 构建与脚本

```bash
bash scripts/autoBuild.sh project
bash scripts/autoBuild.sh project --tests
ctest --test-dir build --output-on-failure
```

应用输出 `bin/`，手动工具输出 `bin/tools/`，名称含 test 的程序输出 `bin/test/`，库输出 `build/lib/`。
`autoBuild.sh thirdparty` 单独准备第三方，project 使用预编译安装前缀。
基础依赖为 C++17、CMake≥3.22、Eigen、yaml-cpp；网络检测需 OpenCV core/imgproc，
SLAM 需 PCL/Boost 等。具体可复现构建规则见 [BUILD](../getting-started/BUILD.md)。

| 开关 / 路径 | 作用 |
|---|---|
| `PURE_NAV_BUILD_TESTS` | 注册自动化测试；手工诊断程序仍按相应默认构建规则生成 |
| `PURE_NAV_UI_VISUAL` | Pangolin 本地窗口；OFF 时仍可运行 Web |
| `PURE_NAV_WITH_GAZEBO_SIM` / `PURE_NAV_WITH_GAZEBO_CLASSIC` | Sim 8 / Classic 11 SDK |
| `PURE_NAV_TEST_RENDERING` | 运行需要 Ogre2/EGL 的传感器测试，不是核心算法能力开关 |
| `PURE_NAV_DETECTOR_TENSORRT/ONNXRUNTIME/OPENVINO` | AUTO/ON/OFF；SDK 自动发现/强制存在/禁用 |
| `PURE_NAV_THIRDPARTY_PREFIX` | 默认 `build/thirdparty/install` |
| `TENSORRT_ROOT,ONNXRUNTIME_ROOT,OpenVINO_DIR,Pangolin_DIR` | 外部 SDK 查找提示 |
| `PURE_NAV_BUILD_IMU_CALIBRATION` | IMU 标定库与 CLI |
| `PURE_NAV_BIN_DIR` | 自定义可执行文件根目录，保留 tools 和 test 子目录 |

`*_ONLY/STANDALONE` 是互斥的独立验证构建方式，不能替代默认完整构建验收。
脚本会清除部分旧独立模式缓存再应用本次显式 -D，详细行为以 autoBuild.sh 为准。

| 脚本（相对于 `scripts/`） | 接入入口 |
|---|---|
| `runSimulation.sh` | 世界/模型/队伍选择和仿真应用启动；`--help` 查资源选项 |
| `simulation/prepareGuganavSimulation.py` | 生成本工程使用的派生 SDF / 仿真资源，不启动原 ROS 导航 |
| `simulation/prepareGuganavVisuals.py` | 为异常 STL 法向量生成视觉缓存，保持碰撞原资源 |
| `simulation/guganavAssets.py` / `simulation/guganavResources.sh` | 校验/准备仿真资源；目录与清单见 assets/simulation |
| `fetchArmorModel.py --format all|onnx|openvino --output-dir DIR` | 固定版本模型 SHA256 下载；不会创建 TensorRT engine |
| `buildDocs.py` / `generateApiManual.py` / `testDocs.py` | 门户生成与校验、API 手册再生成 |

运行时和文档入口以 [scripts/README.md](../../../scripts/README.md) 为准。研究录像和
实验脚本属于开发工具，不是机器人运行时 API；第三方原仓库的全部
C++/ROS 接口、生成网格和论文资料不列为本工程承诺的对外接口。

## 12. 验证范围与文档维护

### 12.1 文档来源和再生成

手册说明源在 `assets/docs/reference/api/*.md`，导航说明来自原 `NAVIGATION_API.md` 的正文，
自瞄说明来自重写后的 `AUTO_AIM_API.md`。精确 C++ 附录读取当前头文件，Python 签名
通过 AST 读取，参数白名单从 `parameters.py` 的 CONFIGS 读取；不导入或启动业务服务。

```bash
python3 scripts/generateApiManual.py
python3 scripts/generateApiManual.py --check
```

需要仓库已有的 `python3-markdown`（Python 模块 markdown）。第一条同时更新导航、
自瞄和统一手册的 Markdown/HTML；第二条只检查生成物一致性和本地链接，不写文件。
HTML 无 CDN、远程字体或在线脚本依赖，可直接打开；Ctrl+K 搜索、Enter/Shift+Enter
切换匹配，浏览器打印可保存 PDF。API 文档不会自动代表二进制 ABI 版本保证。

接口改动时应更新说明源及生成器清单，再重新生成。新增公开头文件要加入清单并
注明稳定入口还是模块扩展；不要只改生成后的附录。只改文档不要求重新运行全部
C++ 构建；业务接口代码改动仍遵守仓库 `AGENTS.md` 的构建验收。

### 12.2 模块测试与真实设备边界

| 模块 | 主要测试 / 验证入口 |
|---|---|
| core / 工厂 | core_contracts、motion_factories、autoaim_contracts |
| 驱动 / IPC | driver_configuration、driver_contracts、hik_shared_memory、driver_monitor、test_livox_driver |
| 定位 / 导航 | SLAM 工厂测试、rog_map/rog_map_runtime、app_runtime/app_backend、nav_jps/nav_pid/mpc_tracking |
| 自瞄网络 | autoaim_armor_detector、app_autoaim_config_validation、test_armor_inference |
| 快照 / Web | ui_snapshot、ui_web、ui_web_client、ui_parameters、goal_command |
| 仿真 | simulation_contracts、gazebosim_contracts、simulation_lidar_projection、simulation_mesh_rays、仿真闭环到达测试 |
| 公共工具 / 标定 | 环形缓冲、滤波、几何变换、日志和 IMU 标定各模块测试 |

实际已注册测试名可用 `ctest --test-dir build -N` 查询；可选构建会改变列表。
HTTP 测试需允许 localhost socket；Gazebo Transport/渲染和 Pangolin 需对应运行环境。
模型推理测试需 SDK 与权重；驱动模拟测试不能证明真实设备能取流。
仿真导航使用真值输入，不能替代实车时间同步、LIO 精度、地形估计、云台零位或
设备协议验证。手册中的示例仅表达接口调用，不能当作独立运动授权。

### 12.3 接入前的错误定位

| 现象 | 先检查 |
|---|---|
| 配置校验成功但 init 失败 | 模型/世界/设备存在性、SDK 编译开关、驱动、权限、同名共享内存 |
| 无检测 | 成功空检测与 kInvalid 分开；模型契约、input_scale、target_color，读取 lastError |
| tracker Lost / 解算无效 | 图像时刻和观察者对齐、标定、严格递增时间、期限和参考系 |
| 导航返回零速 | 定位 Tracking、新鲜地形、机器人能力、任务、轨迹期限和地图身份 |
| HTTP 200 但画面过期 | stale/age_ms/state_age_ms、发布者是否更新、实际时钟域 |
| 目标 queued 但没有运动 | 快照 goal 回执、任务期限、地形/规划状态；202 不表示可达 |
| 参数保存后没有变化 | 已创建工厂持有快照；保存不热更新、不自动重启 |
| 共享内存无新消息 | 会话是否重启需要重连、容量/布局一致、missed 是否增加 |

## 13. 精确 C++ 声明附录

按模块收录当前工作区头文件原文并去重。附录可能含模板 inline 实现和私有成员，
用于核对真实签名、字段默认值及所有权约束；不因此将内部成员升级为稳定公共 API。
源码链接指向仓库文件，声明名称可以在离线 HTML 中全文搜索。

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

### src/core/data/autoaim_ds.hpp

[查看源文件](../../../src/core/data/autoaim_ds.hpp)

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "data/nav_ds.hpp"
#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 相机像素布局；应用层负责厂商缓冲转换。
  enum class PixelFormat : std::uint8_t { kUnknown, kMono8, kBgr8, kRgb8 };
  /// @brief 拥有像素数据的图像；不借用已经归还的相机缓冲。
  struct Image {
    DataHeader header;  ///< 曝光中点时刻，坐标系为相机。
    std::uint32_t width{0}, height{0}, stride_bytes{0};  ///< 图像尺寸及行跨度。
    PixelFormat format{PixelFormat::kUnknown};           ///< 像素格式。
    std::vector<std::uint8_t> pixels;  ///< 至少 stride_bytes * height 字节。
  };
  /// @brief 图像中的矩形区域，以左上角为原点。
  struct ImageRect {
    double x{0}, y{0}, width{0}, height{0};  ///< 像素单位。
  };
  /// @brief 图像关键点，用于目标几何与位姿估计。
  struct ImagePoint {
    double x{0}, y{0};  ///< 像素坐标，顺序由检测模型契约定义。
  };
  /** @brief 模型任务域，防止符激活类别与装甲板数字类别混用。 */
  enum class DetectionKind : std::uint8_t { kArmor, kRune };
  /// @brief 一次比赛目标检测，尚不代表已经获得三维位置。
  struct DetectResult {
    ImageRect bounding_box;  ///< 图像框。
    double confidence{0};    ///< [0,1]。
    int class_id{-1};        ///< 模型类别，-1 表示未知。
    int color_id{-1};        ///< -1 未知；装甲板模型为 0 蓝、1 红、2 白、3 紫。
    std::vector<ImagePoint>
        keypoints;  ///< 可选几何关键点，缺失时估计器应降级。
    DetectionKind kind{DetectionKind::kArmor};  ///< 分类编号所属模型任务域。
  };
  using DetectResults = std::vector<DetectResult>;  ///< 单帧检测集合。
  /// @brief 带来源与状态的单帧检测，空结果可表示有效的未检出。
  struct DetectionFrame {
    DataHeader header;  ///< 原图时刻、序号和相机坐标系。
    DataStatus status{DataStatus::kUnavailable};  ///< 检测是否成功执行。
    DetectResults detections;                     ///< 检测集合。
  };
  /// @brief 云台反馈，角度方向为右手系，零位与外参由标定定义。
  struct GimbalState {
    DataHeader header;                            ///< 反馈时刻，参考系为车体。
    double pitch{0}, yaw{0}, roll{0};             ///< rad。
    double pitch_rate_rps{0}, yaw_rate_rps{0};    ///< rad/s。
    DataStatus status{DataStatus::kUnavailable};  ///< 是否有效。
  };
  /// @brief 已标定的相机参数，矩阵和畸变模型由估计器解释。
  struct CameraModel {
    bool calibrated{false};  ///< 是否完成本相机标定。
    Eigen::Matrix3d intrinsics{Eigen::Matrix3d::Identity()};  ///< 像素内参。
    std::vector<double> distortion;  ///< 模型约定的畸变系数。
    Pose3D camera_in_gimbal;         ///< 相机到云台的外参。
  };
  /// @brief 目标跟踪状态。
  enum class TrackingState : std::uint8_t {
    kLost,
    kAcquiring,
    kTracking,
    kPredicting
  };
  /// @brief 同步后的观察者状态，防止历史图像配上最新位姿。
  struct ObserverState {
    DataHeader header;   ///< 参考系与曝光时刻。
    Pose3D base_pose;    ///< 车体在参考系中的姿态，含坡面俯仰横滚。
    GimbalState gimbal;  ///< 插值到曝光时刻的云台反馈。
    DataStatus status{DataStatus::kUnavailable};  ///< 同步是否有效。
  };
  /**
   * @brief 两组对向装甲板的几何估计，不表示四块板均已被实际观测。
   * @note A 组为面 0/2，B 组为面 1/3；高度差为 B 组减 A 组。
   */
  struct VehicleGeometry {
    std::array<double, 2> radii_m{};  ///< A/B 组半径，m。
    double height_difference_m{0};    ///< B-A 高度差，m。
    Eigen::Matrix3d covariance{Eigen::Matrix3d::Zero()};
    ///< 参数顺序 [r_A,r_B,delta_h]，元素单位 m²，保留交叉协方差。
    std::array<double, 3> stddev_m{};  ///< 上述协方差对角线的平方根，m。
    std::array<std::uint64_t, 2> observation_count{};  ///< A/B 有效量测数。
    std::array<bool, 3> ready{};  ///< 各参数满足观测次数及标准差门限。
    bool all_ready{false};        ///< ready 全为真；不等同于实车精度保证。
  };
  /** @brief 由整车模型生成的单面状态；坐标系、时刻继承 TargetState。 */
  struct ArmorState {
    Pose3D pose;  ///< 板中心位姿；局部 +x 指向车辆中心，+z 为参考系向上。
    Vec3d velocity{Vec3d::Zero()};  ///< 包括整车平移和绕中心转动，m/s。
    Eigen::Matrix4d covariance{Eigen::Matrix4d::Zero()};
    ///< [x,y,z,yaw] 协方差，单位依次为 m、m、m、rad 的乘积。
  };
  /**
   * @brief 11 维、两组半径/高度的四装甲板整车状态。
   * @note covariance 顺序为 [cx,vx,cy,vy,z_A,vz,theta,omega,r_A,r_B,
   * delta_h]；各维单位依次为 m,m/s,m,m/s,m,m/s,rad,rad/s,m,m,m。
   * 面索引在一次 track_id 内固定，以首次观测面为 0，逆时针每面增加 pi/2；
   * 不对应裁判系统编号。目标假定直立，四面水平法向相隔 pi/2。
   */
  struct VehicleState {
    Vec3d center_position{Vec3d::Zero()};  ///< xy 为中心，z 为 A 组板高，m。
    Vec3d linear_velocity{Vec3d::Zero()};  ///< 中心平移速度，m/s。
    double yaw_rad{0}, yaw_rate_rps{0};    ///< 面 0 内向法向及角速度。
    VehicleGeometry geometry;              ///< 几何参数及不确定度。
    Eigen::Matrix<double, 11, 11> covariance{
        Eigen::Matrix<double, 11, 11>::Zero()};  ///< 完整状态协方差。
    std::array<ArmorState, 4> armors;    ///< 含遮挡面的模型估计，不是伪量测。
    std::uint8_t observed_face_mask{0};  ///< 本帧接受量测的面，bit i 对应面 i。
    int selected_face_index{0};  ///< TargetState.pose/velocity 对应的面。
  };
  /** @brief 三板前哨站状态，坐标、时间继承 TargetState。 */
  struct OutpostState {
    Vec3d center_position{Vec3d::Zero()};  ///< 固定旋转中心，m。
    double radius_m{0}, phase_rad{0},
        angular_speed_rps{0};  ///< 几何先验与运动。
    Eigen::Matrix<double, 5, 5> covariance{Eigen::Matrix<double, 5, 5>::Zero()};
    ///< [cx,cy,z,phase,omega] 协方差，不含固定半径的标定误差。
    std::array<ArmorState, 3> armors;          ///< 当前三面，非实际检测结果。
    std::array<Vec3d, 3> predicted_positions;  ///< horizon_s 后的三面位置，m。
    double horizon_s{0};                       ///< 预测时长，s。
    unsigned observed_face_mask{0};            ///< 当前真实接受量测面位图。
    int selected_face{0};                      ///< TargetState 对应面。
  };
  /** @brief 能量机关状态，世界参考系中三维圆周与连续运动拟合。 */
  struct RuneState {
    bool large{false}, motion_ready{false};  ///< 大符标识、完整运动拟合就绪。
    Vec3d center_position{Vec3d::Zero()};    ///< R 中心，m。
    Vec3d plane_normal{Vec3d::UnitX()};      ///< 有向旋转轴，单位向量。
    double radius_m{0}, phase_rad{0}, angular_speed_rps{0};  ///< 被选扇叶运动。
    double fit_rms_rad{0};  ///< 角度域拟合误差；未就绪时可为 inf。
    double horizon_s{0};    ///< 预测时长，s。
    Vec3d predicted_position{Vec3d::Zero()};  ///< horizon_s 后靶心，m。
  };
  /// @brief 三维目标状态，用于比赛目标观测和云台跟随。
  struct TargetState {
    DataHeader header;                             ///< 估计时间和位置参考系。
    std::uint64_t track_id{0};                     ///< 会话内跟踪标识。
    Pose3D pose;                                   ///< 目标位姿。
    Vec3d velocity{Vec3d::Zero()};                 ///< 同一参考系速度，m/s。
    TrackingState tracking{TrackingState::kLost};  ///< 跟踪状态。
    double confidence{0};                          ///< [0,1]。
    Timestamp valid_until_ns{0};                   ///< 预测有效期限。
    std::optional<VehicleState> vehicle;  ///< 整车后端的扩展输出，旧后端为空。
    std::optional<OutpostState> outpost;  ///< 前哨站专用输出。
    std::optional<RuneState> rune;        ///< 大小能量机关专用输出。
    bool lidar_assisted{false};  ///< 当前估计是否依赖雷达动态航迹保持。
  };
  /** @brief 控制器向预测器请求的采样网格，包含控制时刻本身。 */
  struct TargetPredictionRequest {
    Timestamp start_ns{0};        ///< 首元素的绝对单调时间，ns。
    Timestamp step_ns{10000000};  ///< 相邻元素间隔，ns，必须为正。
    std::size_t count{1};  ///< 含首元素的样本数，[1,201]，总跨度不超过 2 s。
  };
  /** @brief 某个绝对时刻、固定参考系内的被选目标状态。 */
  struct TargetPredictionPoint {
    Timestamp stamp_ns{0};          ///< 样本绝对时间，ns。
    Pose3D pose;                    ///< 该时刻的靶位和朝向。
    Vec3d velocity{Vec3d::Zero()};  ///< 该时刻同参考系中的瞬时速度，m/s。
  };
  /**
   * @brief 预测器生成的目标状态序列，控制器只做几何变换，不重建运动模型。
   * @note header 保留估计快照的时间/参考系/来源，不能用未来样本刷新其年龄。
   * points.front() 为请求的当前控制时刻；后续点严格按请求网格排列。
   * 序列不跨 track_id、面或扇叶；超过 valid_until_ns 的尾部截断。
   * 失效、获取中或过期输出为空；消费者须检查覆盖范围，禁止补造预测点。
   */
  struct TargetPrediction {
    DataHeader header;          ///< 原始估计时刻与样本共用的参考系。
    std::uint64_t track_id{0};  ///< 整个序列的目标身份。
    TrackingState tracking{TrackingState::kLost};
    double confidence{0};                       ///< 估计快照置信度。
    Timestamp valid_until_ns{0};                ///< 整个序列的有效期限。
    std::vector<TargetPredictionPoint> points;  ///< 当前状态及模型预测状态。
    bool lidar_assisted{false};  ///< 序列是否来自雷达辅助的视觉丢失保持。
  };
  /** @brief 由设备/操作手显式选择，分类器不推断大小符工作模式。 */
  enum class AutoAimMode : std::uint8_t {
    kVehicle,
    kOutpost,
    kSmallRune,
    kLargeRune
  };
  /// @brief 单帧自瞄输入快照，标定与同步由应用层提供。
  struct AutoAimInput {
    Image image;                              ///< 当前图像。
    CameraModel camera;                       ///< 对应相机标定。
    ObserverState observer;                   ///< 曝光时刻的姿态和云台反馈。
    AutoAimMode mode{AutoAimMode::kVehicle};  ///< 本帧需输出的目标类型。
    std::vector<DynamicObstacle> lidar_obstacles;
    ///< 可选雷达动态航迹，参考系须与 observer 相同；仅用于视觉丢失辅助。
  };
  /** @brief 云台输出语义；设备后端必须按此字段选择位置环或速度环。 */
  enum class AimControlMode : std::uint8_t { kPosition, kVelocity };
  /// @brief 云台跟随解算结果，不代表驱动已经执行。
  struct AimSolution {
    DataHeader header;                ///< 生成时刻，相对车体的云台角度。
    std::uint64_t track_id{0};        ///< 对应目标。
    double yaw_rad{0}, pitch_rad{0};  ///< 标定零位下的目标参考角，rad。
    Timestamp valid_until_ns{0};      ///< 解算有效期限。
    DataStatus status{DataStatus::kUnavailable};             ///< 有效性。
    AimControlMode control_mode{AimControlMode::kPosition};  ///< 执行模式。
    double yaw_rate_rps{0}, pitch_rate_rps{0};  ///< 速度模式的指令，rad/s。
    double flight_time_s{0};      ///< 弹丸预计飞行时间，s；0 表示未做弹道解算。
    bool fire_authorized{false};  ///< 当前云台对准与预测均满足发射条件。
  };
}  // namespace pure::core
```

### src/core/factory/autoaim_factory.hpp

[查看源文件](../../../src/core/factory/autoaim_factory.hpp)

```cpp
#pragma once

#include "data/autoaim_ds.hpp"
#include "factory/abstract.hpp"

namespace pure::core {
  /// @brief 自瞄算法模块类别。
  enum class AutoAimModule : std::uint8_t { kDetector, kTracker, kSolver };
  /// @brief 自瞄产品公共接口，不负责相机采集或串口收发。
  class IAutoAimProduct : public IProduct {
  public:
    /// @brief 返回模块类别。
    virtual AutoAimModule module() const noexcept = 0;
  };
  /// @brief 自瞄工厂接口，只接受自瞄产品。
  class IAutoAimFactory : public ITypedFactory<IAutoAimProduct> {};
  /// @brief 使用具体算法或构造回调创建自瞄产品。
  /// @tparam Product 具体自瞄产品类。
  template <typename Product>
  using AutoAimFactory = ConcreteFactory<Product, IAutoAimFactory>;
  /// @brief 从图像中检测比赛目标，推理结果保留原图身份。
  class IDetector : public IAutoAimProduct {
  public:
    /// @brief 返回检测模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kDetector;
    }
    /// @brief 处理单帧图像；有效的空检测与推理失败必须区分。
    /// @param image 拥有数据且像素布局明确的输入。
    virtual DetectionFrame detect(const Image& image) = 0;
  };
  /// @brief 结合标定和同步姿态估计三维目标并保持跟踪身份。
  class ITracker : public IAutoAimProduct {
  public:
    /// @brief 返回跟踪模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kTracker;
    }
    /// @brief 更新三维估计；无观测时只能在有效期限内预测。
    /// @param input 原图、标定及曝光时刻的观察者状态。
    /// @param detections 与原图时间、会话、序号一致的检测。
    virtual TargetState track(const AutoAimInput& input,
                              const DetectionFrame& detections) = 0;
    /**
     * @brief 从最近 track 快照生成控制预测序列，不改变滤波/关联历史。
     * @param request 含控制时刻和后续采样网格的请求。
     * @return 依据该算法运动模型产生的序列；失效或过期时为空。
     * @note 与 track 不可并发；非法网格抛 invalid_argument。
     */
    virtual TargetPrediction predict(
        const TargetPredictionRequest& request) const = 0;
  };
  /// @brief 使用三维目标和观察者反馈解算云台角度或闭环角速度。
  class IAimSolver : public IAutoAimProduct {
  public:
    /// @brief 返回解算模块类别。
    AutoAimModule module() const noexcept final {
      return AutoAimModule::kSolver;
    }
    /// @brief 解算云台输出，过期目标或无效姿态返回无效结果。
    /// @param target 预测器提供的序列，首点必须为 now_ns；PID 读取首点。
    /// @param observer 当前观察者状态，包含坡面姿态。
    /// @param now_ns 当前单调时钟时间。
    /// @return 由 control_mode 指明执行语义的角度或角速度指令。
    virtual AimSolution solve(const TargetPrediction& target,
                              const ObserverState& observer,
                              Timestamp now_ns) = 0;
    /** @brief 返回本控制器需要的预测网格；默认只请求当前时刻。 */
    virtual TargetPredictionRequest predictionRequest(Timestamp now_ns) const {
      return {now_ns, 10000000, 1};
    }
  };
}  // namespace pure::core
```

### src/auto_aim/autoaim_common/detector.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/detector.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回检测模块内部参数路径，不依赖启动目录。
  /// @param algorithm
  /// 检测名称：color_detector、cuda（TensorRT）、onnxruntime、openvino。
  std::filesystem::path defaultDetectorConfigPath(
      const std::string& algorithm = "color_detector");

  /// @brief 按名称选择检测算法，由模块定位自己的内部参数。
  /// @param algorithm
  /// 检测名称：color_detector、cuda（TensorRT）、onnxruntime、openvino。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的检测工厂。
  /// @param config_path 检测算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactory(
      const std::filesystem::path& config_path = defaultDetectorConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/tracker.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回跟踪模块内部参数路径，不依赖启动目录。
  /// @param algorithm constant_velocity 或 vehicle_ekf。
  std::filesystem::path defaultTrackerConfigPath(
      const std::string& algorithm = "constant_velocity");

  /// @brief 按名称选择跟踪算法，由模块定位自己的内部参数。
  /// @param algorithm constant_velocity 或 vehicle_ekf。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的跟踪工厂。
  /// @param config_path 跟踪算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactory(
      const std::filesystem::path& config_path = defaultTrackerConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/solver.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/solver.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {

  /// @brief 返回解算模块内部参数路径，不依赖启动目录。
  /// @param algorithm 已支持的解算算法名称。
  std::filesystem::path defaultSolverConfigPath(
      const std::string& algorithm = "gimbal");

  /// @brief 按名称选择解算算法，由模块定位自己的内部参数。
  /// @param algorithm 已支持的解算算法名称。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactoryFor(
      const std::string& algorithm);

  /// @brief 校验参数并创建持有只读配置快照的解算工厂。
  /// @param config_path 解算算法内部参数文件。
  std::unique_ptr<core::IAutoAimFactory> makeSolverFactory(
      const std::filesystem::path& config_path = defaultSolverConfigPath());

}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/runtime/autoaim_backend.hpp)

```cpp
#pragma once

#include <filesystem>
#include <functional>
#include <memory>

#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "factory/autoaim_factory.hpp"

namespace pure::app {

  /// @brief 后端取帧结果；暂时无数据与输入结束必须明确区分。
  enum class AutoAimInputStatus { kWaiting, kReady, kFinished };

  /// @brief 自瞄设备适配表，不要求后端继承应用层基类。
  /// @note next 有界返回；publish 按 control_mode 执行角度或角速度输出。
  /// 使用同一单调时钟；设备端须检查 status/valid_until_ns，失效时停止速度输出。
  struct AutoAimBackend {
    std::function<AutoAimInputStatus(core::AutoAimInput&)>
        next;  ///< 同步输入，包含图像、标定与同步观察者状态。
    std::function<void(const core::AimSolution&)> publish;  ///< 云台控制输出。
    std::function<void(const autoaim::ParallelTargets&)> publish_targets;
    ///< 可选四路诊断快照回调，在进程线程调用；调用结束后引用失效。
    /// 结构与 AutoAimInput 已扩展，设备动态库必须与本工程一同重新编译。
  };

  using CreateAutoAimBackend = AutoAimBackend* (*)(const char*);
  using DestroyAutoAimBackend = void (*)(AutoAimBackend*);
  using AutoAimBackendHandle =
      std::unique_ptr<AutoAimBackend, std::function<void(AutoAimBackend*)>>;

  /// @brief 载入后端并绑定销毁逻辑，后端释放后才卸载动态库。
  /// @param library_path 导出 pure_nav_create_autoaim_backend 与
  ///        pure_nav_destroy_autoaim_backend 的动态库。
  /// @param config_path 交给后端读取的自瞄配置。
  /// @return 持有设备适配表和动态库生命周期的句柄。
  /// @note 后端需使用相同编译器/C++ ABI 重编译；销毁函数不得抛异常。
  AutoAimBackendHandle loadAutoAimBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path);

}  // namespace pure::app
```

### src/auto_aim/autoaim_common/runtime/autoaim_config.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/runtime/autoaim_config.hpp)

```cpp
#pragma once

#include <filesystem>
#include <string>

namespace pure::app {

  /** @brief 自瞄进程的算法选择与设备后端配置。 */
  struct AutoAimConfig {
    std::string detector_algorithm;        ///< 检测算法名。
    std::string predictor_algorithm;       ///< 跟踪算法名。
    std::string gimbal_algorithm;          ///< 解算算法名。
    bool parallel_special_targets{false};  ///< 旧配置缺省为单路，实战配置启用。
    std::string rune_detector_algorithm{
        "rune_onnxruntime"};        ///< 独立符检测后端。
    std::filesystem::path debug_snapshot;  ///< 空路径关闭诊断输出。
    std::filesystem::path backend;  ///< 相对配置文件解析的绝对路径，可为空。
  };

  /**
   * @brief 读取自瞄进程配置，供进程入口与 UI 校验器共用。
   * @param[in] path 进程 YAML 文件路径。
   * @return 算法名称与已解析的设备后端路径。
   * @throws std::invalid_argument 配置结构、版本或字段不合法。
   * @note 算法名与内部参数由对应工厂校验；此函数不加载设备动态库。
   */
  AutoAimConfig loadAutoAimConfig(const std::filesystem::path& path);

}  // namespace pure::app
```

### src/auto_aim/detector/color_detector.hpp

[查看源文件](../../../src/auto_aim/detector/color_detector.hpp)

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace pure::autoaim::detector {

  /// @brief 颜色连通域检测参数。
  struct Options {
    std::array<double, 3> target_rgb{
        {0, 0, 255}
    };               ///< 目标 RGB，0-255。
    double tolerance{80};           ///< 颜色欧氏距离阈值，0-255*sqrt(3)。
    std::size_t min_area{16};       ///< 连通域最小像素数，用于滤除噪点。
    std::size_t max_detections{8};  ///< 最多输出检测数。
  };

  /// @brief 一个连通域的检测结果，坐标单位为像素。
  struct Detection {
    double x{0}, y{0};                ///< 外接框左上角。
    double width{0}, height{0};       ///< 外接框尺寸。
    double center_x{0}, center_y{0};  ///< 面积质心。
    double confidence{0};             ///< 框内前景占比，即紧凑度。
  };

  /// @brief 从 RGB 三通道像素分割颜色连通域。
  /// @param[in] rgb 连续 RGB 像素，每像素 3 字节，行跨度 stride_bytes。
  /// @param[in] width 图像宽，像素；height 图像高，像素。
  /// @param[in] stride_bytes 每行字节数，必须不小于 width*3。
  /// @param[in] options 已校验的检测参数。
  /// @return 按面积降序、面积不低于 min_area 的检测，最多 max_detections 个。
  std::vector<Detection> detect(const std::uint8_t* rgb, std::size_t width,
                                std::size_t height, std::size_t stride_bytes,
                                const Options& options);

}  // namespace pure::autoaim::detector
```

### src/auto_aim/predictor/constant_velocity.hpp

[查看源文件](../../../src/auto_aim/predictor/constant_velocity.hpp)

```cpp
#pragma once

#include <Eigen/Core>

namespace pure::autoaim::predictor {

  /// @brief 用针孔模型与目标已知尺寸恢复相机系三维位置。
  /// @param[in] fx,fy,cx,cy 相机内参，fx/fy 为正。
  /// @param[in] width_px,height_px 检测框宽高，像素。
  /// @param[in] u,v 检测框中心，像素。
  /// @param[in] target_width,target_height 目标实际宽高，m，为正。
  /// @param[out] point 相机系三维位置（光轴 +z、向右 +x、向下 +y）。
  /// @return 能否恢复有限正深度。
  bool triangulate(double fx, double fy, double cx, double cy, double width_px,
                   double height_px, double u, double v, double target_width,
                   double target_height, Eigen::Vector3d& point);

  /// @brief 六维恒速卡尔曼滤波器，状态为位置与速度。
  /// @note 位置与速度处于同一参考系；单目标单测线程使用，不承诺线程安全。
  class Filter {
  public:
    /// @brief 持有噪声参数，初始为未初始化状态。
    /// @param[in] process_noise 加速度过程噪声，m/s²。
    /// @param[in] measurement_noise 位置测量噪声，m。
    Filter(double process_noise, double measurement_noise);

    /// @brief 以观测位置重置滤波，速度置零，协方差取先验。
    void reset(const Eigen::Vector3d& position);

    /// @brief 按恒速模型外推 dt 秒；未初始化时不产生状态。
    void predict(double dt);

    /// @brief 用位置观测执行卡尔曼量测更新。
    void update(const Eigen::Vector3d& position);

    /**
     * @brief 用速度观测执行卡尔曼量测更新。
     * @param[in] velocity 同一参考系中的目标速度，m/s。
     * @param[in] variance 速度量测噪声方差，m²/s²，必须为有限正数。
     * @note 只用于视觉丢失时的雷达动态航迹辅助保持；视觉量测仍是主观测。
     */
    void updateVelocity(const Eigen::Vector3d& velocity, double variance);

    /// @brief 当前位置估计。
    Eigen::Vector3d position() const;

    /// @brief 当前速度估计。
    Eigen::Vector3d velocity() const;

    /// @brief 是否已初始化（完成过 reset 或首次观测）。
    bool initialized() const noexcept;

  private:
    double process_noise_;
    double measurement_noise_;
    bool initialized_{false};
    Eigen::Matrix<double, 6, 1> state_;
    Eigen::Matrix<double, 6, 6> covariance_;
  };

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/predictor/vehicle_ekf.hpp

[查看源文件](../../../src/auto_aim/predictor/vehicle_ekf.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <vector>

namespace pure::autoaim::predictor {

  using VehicleVector = Eigen::Matrix<double, 11, 1>;       ///< 11 维整车状态。
  using VehicleCovariance = Eigen::Matrix<double, 11, 11>;  ///< 状态协方差。

  /** @brief 已变换至固定参考系的单块装甲板量测，不包含虚构遮挡面。 */
  struct ArmorObservation {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 板中心位置，m。
    double yaw_rad{0};     ///< 板指向车心的水平法向，rad，允许跨越 +-pi。
    double confidence{1};  ///< [0,1]，仅用于首次选车和输出面选择。
    int class_id{-1}, color_id{-1};  ///< 车辆类别及颜色，-1 代表未知。
  };

  /** @brief 整车 EKF 的噪声、几何先验、关联与就绪门限。 */
  struct VehicleEkfOptions {
    double initial_radius_m{0.25};        ///< 两组半径初值，m。
    double initial_radius_std_m{0.08};    ///< 半径先验标准差，m。
    double initial_height_std_m{0.08};    ///< 高度差先验标准差，m。
    double acceleration_std{3};           ///< 平移白噪声加速度谱幅，m/s^(3/2)。
    double angular_acceleration_std{10};  ///< 角加速度谱幅，rad/s^(3/2)。
    double geometry_process_std{0.0005};  ///< 几何随机游走谱幅，m/sqrt(s)。
    double position_std_m{0.03};          ///< 各轴位置量测标准差，m。
    double yaw_std_rad{0.08};             ///< 法向 yaw 量测标准差，rad。
    double gate_distance_m{0.7};          ///< 位置残差硬门限，m。
    double gate_yaw_rad{0.9};             ///< yaw 残差硬门限，rad，小于 pi/2。
    double gate_mahalanobis_sq{18.47};    ///< 四维创新马氏距离平方门限。
    double min_radius_m{0.08}, max_radius_m{0.5};  ///< 两组半径允许范围，m。
    double max_height_difference_m{0.25};          ///< 高度差绝对值上限，m。
    double radius_ready_std_m{0.025};              ///< 半径就绪标准差上限，m。
    double height_ready_std_m{0.025};            ///< 高度差就绪标准差上限，m。
    std::uint64_t min_geometry_observations{5};  ///< 每组最少有效量测数。
  };

  /**
   * @brief 11 维整车 EKF：运动预测、四面一对一关联及几何协方差。
   * @note 状态为 [cx,vx,cy,vy,z_A,vz,theta,omega,r_A,r_B,delta_h]。
   * 面 i 的内向法向为 theta+i*pi/2；偶数面用 r_A/z_A，奇数面用
   * r_B/z_A+delta_h。参考系必须连续、重力对齐；仅支持直立四板刚体。
   * 调用线程独占；无输入缓存和时钟，时间与来源校验由接入层负责。
   */
  class VehicleEkf {
  public:
    /** @brief 校验配置并构造未初始化滤波器；非法配置抛 invalid_argument。 */
    explicit VehicleEkf(VehicleEkfOptions options = {});

    /** @brief 清空状态、关联身份及观测计数；配置保持不变。 */
    void clear();

    /**
     * @brief 以真实观测建立面 0，保留半径与车心的先验相关性。
     * @note 本次量测已被使用，不得在同一帧再次 update 同一观测。
     * @throws std::invalid_argument 量测非有限或置信度不在 [0,1]。
     */
    void initialize(const ArmorObservation& observation);

    /**
     * @brief 按恒速/恒角速度预测一次，清空本帧观测位图。
     * @param dt 非负有限秒数；接入层应在丢失超期后重新初始化。
     * @throws std::logic_error 未初始化。
     */
    void predict(double dt);

    /**
     * @brief 基于同一先验全局关联，再逐量测更新；每面最多接受一个观测。
     * @param observations 同一时刻真实观测，最多 16 个；坏值或其他类别被忽略。
     * @return 各观测匹配的面索引，未匹配或更新被拒为 -1。
     * @note 不推进时间，角度残差归一化到 [-pi,pi)。Joseph 形式更新协方差；
     * 导致非物理半径/高度的量测不提交，不靠裁剪伪造低不确定度。
     */
    std::vector<int> update(const std::vector<ArmorObservation>& observations);

    /** @brief 是否已用真实量测完成初始化。 */
    bool initialized() const noexcept;
    /** @brief 当前状态只读引用；直到下一次修改有效。 */
    const VehicleVector& state() const noexcept;
    /** @brief 完整状态协方差只读引用，与 state 同序。 */
    const VehicleCovariance& covariance() const noexcept;
    /** @brief 由状态生成某个面的 [x,y,z,内向 yaw]；索引必须为 0..3。 */
    Eigen::Vector4d armor(int face) const;
    /** @brief 由状态生成某个面的线速度，包含旋转分量，m/s。 */
    Eigen::Vector3d armorVelocity(int face) const;
    /** @brief 某个面 [x,y,z,yaw] 的协方差 H*P*H^T。 */
    Eigen::Matrix4d armorCovariance(int face) const;
    /** @brief 累计 A/B 两组有效观测数，不因短时遮挡清零。 */
    const std::array<std::uint64_t, 2>& observationCounts() const noexcept;
    /** @brief [r_A,r_B,delta_h] 是否满足标准差与真实观测次数门限。 */
    std::array<bool, 3> geometryReady() const;
    /** @brief 本帧真实接受观测的面位图。 */
    std::uint8_t observedFaceMask() const noexcept;
    /** @brief 最近更新中置信度最高的已匹配面；预测时保留上一面。 */
    int selectedFace() const noexcept;

  private:
    using MeasurementJacobian = Eigen::Matrix<double, 4, 11>;
    MeasurementJacobian jacobian(int face) const;
    bool correct(const ArmorObservation& observation, int face);
    bool physical(const VehicleVector& state) const;
    Eigen::Matrix4d measurementCovariance() const;

    VehicleEkfOptions options_;
    VehicleVector state_{VehicleVector::Zero()};
    VehicleCovariance covariance_{VehicleCovariance::Zero()};
    bool initialized_{false};
    int class_id_{-1}, color_id_{-1}, selected_face_{0};
    std::uint8_t observed_mask_{0};
    std::array<std::uint64_t, 2> observation_counts_{};
  };

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/predictor/armor_pose.hpp

[查看源文件](../../../src/auto_aim/predictor/armor_pose.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <optional>
#include <vector>

namespace pure::autoaim::predictor {

  /** @brief 四点平面 PnP 的相机系结果，不含滤波和参考系变换。 */
  struct ArmorPose {
    Eigen::Vector3d position{
        Eigen::Vector3d::Zero()};  ///< 光轴 +z 的相机系，m。
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
    ///< 板坐标到相机坐标的旋转；板 +x 向右、+y 向下、+z 指向车内。
    double reprojection_rmse_px{0};  ///< 四角点欧氏重投影误差的 RMS，px。
  };

  /**
   * @brief 用四角点及真实板宽高估计位姿，选择正深度的最小误差 IPPE 解。
   * @param corners 原图 [左上,左下,右下,右上]，单位 px；必须为有限凸四边形。
   * @param intrinsics 针孔内参，fx/fy 为正，末行为 [0,0,1]。
   * @param distortion OpenCV 畸变系数，空或长度 4/5/8/12/14。
   * @param size_m 装甲板宽高，单位 m，均为正。
   * @param max_reprojection_error_px 最大允许 RMS，正有限数。
   * @return 最佳位姿；标定、点序、深度或误差不合法时返回 nullopt。
   * @note 不使用外接框替代角点。平面姿态存在二义性，最小重投影误差不保证
   * 真实朝向；下游还须结合连续帧与朝向创新门限拒绝跳解。
   */
  std::optional<ArmorPose> estimateArmorPose(
      const std::array<Eigen::Vector2d, 4>& corners,
      const Eigen::Matrix3d& intrinsics, const std::vector<double>& distortion,
      const std::array<double, 2>& size_m, double max_reprojection_error_px);

}  // namespace pure::autoaim::predictor
```

### src/auto_aim/gimbal/gimbal_solver.hpp

[查看源文件](../../../src/auto_aim/gimbal/gimbal_solver.hpp)

```cpp
#pragma once

#include <Eigen/Core>

namespace pure::autoaim::gimbal {

  /// @brief 由云台原点到目标的向量解算跟随角度。
  /// @param[in] delta 目标相对云台原点的位置，m。
  /// @param[out] yaw_rad 绕 +z 的偏航角，rad。
  /// @param[out] pitch_rad 绕 +y 的俯仰角，向上为正，rad。
  /// @return 水平距离为零或角度非有限时返回 false。
  bool solve(const Eigen::Vector3d& delta, double& yaw_rad, double& pitch_rad);

}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/gimbal/ballistics.hpp

[查看源文件](../../../src/auto_aim/gimbal/ballistics.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <vector>

namespace pure::autoaim::gimbal {
  /// @brief 某时刻在发射参考系中的目标位置样本。
  struct BallisticSample {
    double time_s{0};  ///< 相对解算起点的时刻，s。
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 目标位置，m。
  };

  /// @brief 无空气阻力弹道模型参数。
  struct BallisticOptions {
    double initial_speed_mps{25.0};  ///< 弹丸离开枪口时的速度，m/s。
    double gravity_mps2{9.80665};    ///< 重力加速度，m/s²。
    double launch_latency_s{0.0};    ///< 解算时刻到实际发射的延迟，s。
    double max_flight_time_s{1.0};   ///< 最大允许飞行时间，s。
    double search_step_s{0.002};     ///< 飞行时间扫描步长，s。
  };

  /// @brief 弹道拦截结果；角度约定与 gimbal::solve 一致。
  struct BallisticSolution {
    bool valid{false};                ///< 是否求到有效低弹道解。
    double yaw_rad{0}, pitch_rad{0};  ///< 发射方向，rad。
    double flight_time_s{0};          ///< 发射到命中的飞行时间，s。
    Eigen::Vector3d aim_position{Eigen::Vector3d::Zero()};
    ///< 命中时刻目标相对枪口的位置，m。
  };

  /**
   * @brief 求无阻力弹道的低弧拦截解。
   * @param[in] samples 按时间递增的目标位置样本；位置在包含重力的同一参考系。
   * @param[in] gravity 该参考系中的重力加速度向量，m/s²。
   * @param[in] options 初速、延迟、扫描范围。
   * @return 求到首个满足 p_target(t_launch+T) = 0.5 g T² + v₀ T d 的 T。
   * @note 目标样本必须覆盖 t_launch 到 t_launch+T；不外推缺失样本。无解、
   *       目标样本不足、枪口与目标重合或方向退化时 valid=false。
   */
  BallisticSolution solve(const std::vector<BallisticSample>& samples,
                          const Eigen::Vector3d& gravity,
                          const BallisticOptions& options);
}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/gimbal/pid_controller.hpp

[查看源文件](../../../src/auto_aim/gimbal/pid_controller.hpp)

```cpp
#pragma once

namespace pure::autoaim::gimbal {
  /** @brief 单轴角度 PID 的参数，输出为设备速度环的角速度指令。 */
  struct PidOptions {
    double kp{8};                  ///< 角度比例增益，1/s。
    double ki{1};                  ///< 角度积分增益，1/s²。
    double kd{0.1};                ///< 角速度误差增益，无量纲。
    double integral_limit_rps{1};  ///< 积分项幅值限制，rad/s。
  };

  /** @brief 单轴 PID，含参考速度前馈及条件积分抗饱和，实例非线程安全。 */
  class PidController {
  public:
    /** @brief 构造控制器；参数由接入层校验。 */
    explicit PidController(PidOptions options);
    /** @brief 清除积分，换目标或输入失效后调用。 */
    void reset();
    /**
     * @brief 计算有界角速度；微分项使用反馈速度，避免目标角阶跃微分冲击。
     * @param[in] error 最短路径角度误差，rad，由调用者处理 yaw 环绕。
     * @param[in] reference_rate 目标角速度，rad/s。
     * @param[in] measured_rate 当前角速度，rad/s。
     * @param[in] dt_s 实际采样间隔，s，须为正且有限。
     * @param[in] max_rate_rps 指令幅值上限，rad/s，须为正且有限。
     * @return 角速度指令，rad/s；参数或计算非有限时重置并返回 NaN。
     */
    double step(double error, double reference_rate, double measured_rate,
                double dt_s, double max_rate_rps);

  private:
    PidOptions options_;
    double integral_rps_{0};
  };
}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/gimbal/mpc_controller.hpp

[查看源文件](../../../src/auto_aim/gimbal/mpc_controller.hpp)

```cpp
#pragma once

#include <Eigen/Core>
#include <vector>

namespace pure::autoaim::gimbal {
  /** @brief 单轴云台速度环一阶响应模型的有限时域 MPC 参数。 */
  struct MpcOptions {
    int horizon{20};               ///< 预测步数，[2,80]。
    int iterations{300};           ///< 盒约束坐标下降迭代上限，[1,2000]。
    double step_s{0.01};           ///< 模型步长，s。
    double response_time_s{0.04};  ///< 设备速度环时间常数，s，需实测标定。
    double angle_weight{100};      ///< 角度跟踪误差权重。
    double rate_weight{1};         ///< 角速度跟踪误差权重。
    double effort_weight{0.05};    ///< 指令幅值权重，须大于零以保证严格凸。
    double slew_weight{0.2};       ///< 相邻指令差的软惩罚，非加速度硬约束。
    double terminal_weight{3};     ///< 终端跟踪权重倍数。
    double tolerance{1e-5};        ///< 对角缩放投影梯度残差阈值，rad/s。
  };

  /** @brief 预测时刻的参考，角度须相对当前角连续展开。 */
  struct AxisReference {
    double angle_rad{0};  ///< 相对当前反馈角的角度，rad。
    double rate_rps{0};   ///< 目标角速度，rad/s。
  };

  /** @brief 优化结果；不收敛或数值异常时 valid=false、rate_rps=0。 */
  struct MpcResult {
    bool valid{false};
    double rate_rps{0};
    double residual{0};  ///< 对角缩放投影梯度的无穷范数。
  };

  /**
   * @brief 以有界角速度为输入，预测角度与实际速度的单轴 MPC。
   * @note 无 core/设备依赖，实例独占状态且非线程安全。
   */
  class MpcController {
  public:
    /** @brief 构造并预计算凸 QP；非法参数抛出 std::invalid_argument。 */
    explicit MpcController(MpcOptions options);
    /** @brief 清除热启动和前次指令。 */
    void reset();
    /**
     * @brief 求解固定时域 QP，输入限幅在优化中施加。
     * @param[in] measured_rate 当前速度反馈，rad/s。
     * @param[in] reference 后续 horizon 个预测时刻（不含当前）的参考。
     * @param[in] max_rate_rps 速度指令绝对值上限，rad/s。
     * @return 首步速度指令及收敛状态；失败时重置热启动。
     */
    MpcResult step(double measured_rate,
                   const std::vector<AxisReference>& reference,
                   double max_rate_rps);

  private:
    MpcOptions options_;
    Eigen::Matrix2d transition_;
    Eigen::MatrixXd angles_, rates_, hessian_;
    Eigen::VectorXd free_angles_, free_rates_, warm_;
    double previous_rate_{0};
  };
}  // namespace pure::autoaim::gimbal
```

### src/auto_aim/autoaim_common/solver/controller_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/solver/controller_product.hpp)

```cpp
#pragma once

#include <array>
#include <memory>

#include "autoaim_common/solver/product.hpp"
#include "gimbal/mpc_controller.hpp"
#include "gimbal/pid_controller.hpp"

namespace pure::autoaim::detail {
  /**
   * @brief 双轴云台闭环产品，复用几何瞄准并输出显式速度模式指令。
   * @note 单线程调用；init、输入失效、目标/会话切换及长间隔会清除历史。
   */
  class GimbalController final : public core::IAimSolver {
  public:
    /** @brief 由工厂校验的参数，轴数组顺序为 yaw、pitch。 */
    struct Options {
      GimbalSolver::Options geometry;
      bool use_mpc{false};
      std::array<double, 2> max_rate_rps{6, 4};  ///< 速度指令幅值，rad/s。
      double max_feedback_age_s{0.1};            ///< 输入及反馈最大年龄，s。
      double reset_interval_s{0.1};              ///< 控制长间隔重置阈值，s。
      std::array<gimbal::PidOptions, 2> pid;
      gimbal::MpcOptions mpc;
    };

    /** @brief 构造独立控制实例；参数由工厂校验。 */
    explicit GimbalController(Options options);
    /** @brief 清除 PID 积分、MPC 热启动及消息身份。 */
    void init() override;
    /** @brief 返回建议调用频率，Hz；进程仍按输入帧调度。 */
    double getFreq() const noexcept override;
    /** @brief PID 请求一个当前点，MPC 请求 horizon+1 个等间隔状态点。 */
    core::TargetPredictionRequest predictionRequest(
        core::Timestamp now_ns) const override;
    /**
     * @brief 使用同步云台反馈进行闭环控制，无效输入返回无效零速。
     * @note yaw 取最短旋转方向；pitch 使用非周期误差。使用当前 base 位姿
     * 变换预测序列，不包含底盘未来运动、弹道或电机电流环。
     * @param[in] target 同一参考系中有限且未过期的目标。
     * @param[in] observer 含 base 位姿和曝光时刻同步的 kBase 云台反馈。
     * @param[in] now_ns 当前单调时钟，ns，重复或倒退时间使输出失效。
     * @return yaw/pitch 为当前瞄准角参考，速度字段为实际控制指令。
     */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
    std::array<gimbal::PidController, 2> pid_;
    std::array<std::unique_ptr<gimbal::MpcController>, 2> mpc_;
    bool active_{false};
    core::Timestamp previous_ns_{0};
    std::uint64_t track_id_{0}, target_session_{0}, observer_session_{0},
        gimbal_session_{0};
    core::Frame frame_{core::Frame::kUnknown};
  };
}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/detector/neural_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/detector/neural_product.hpp)

```cpp
#pragma once

#include <memory>
#include <string>

#include "detector/armor_network.hpp"
#include "factory/autoaim_factory.hpp"

namespace pure::autoaim::detail {

  /** @brief 神经网络检测产品公共生命周期与 core 数据转换。
   * @note 实例由调度线程串行调用；init 失败抛异常，detect 失败返回 kInvalid。
   */
  class NeuralDetector : public core::IDetector {
  public:
    /** @brief 工厂持有的只读配置快照。 */
    struct Options {
      detector::NetworkOptions network;  ///< 模型、设备和后处理参数。
      double frequency_hz{60};           ///< 建议调度频率，Hz。
    };
    /** @brief SDK 工厂，调用时才初始化设备与模型。 */
    using EngineCreator = std::unique_ptr<detector::InferenceEngine> (*)(
        const detector::NetworkOptions&);

    /** @brief 加载或重新加载模型；失败清除旧会话并抛异常。 */
    void init() final;
    /** @brief 返回配置的建议频率，Hz。 */
    double getFreq() const noexcept final;
    /** @brief 同步检测当前帧，保留图像头；未初始化或失败返回 kInvalid。 */
    core::DetectionFrame detect(const core::Image& image) final;
    /** @brief 最近一次初始化/检测失败原因；成功检测后清空。 */
    const std::string& lastError() const noexcept;

  protected:
    /** @brief 保存参数及引擎工厂，不加载模型；非法参数抛 invalid_argument。 */
    NeuralDetector(Options options, EngineCreator creator);

  private:
    Options options_;
    EngineCreator creator_;
    std::unique_ptr<detector::InferenceEngine> engine_;
    std::string last_error_;
  };

  /** @brief NVIDIA 机载设备的 TensorRT/CUDA IDetector 实例。 */
  class CudaDetector final : public NeuralDetector {
  public:
    /** @brief 保存 TensorRT engine 配置；调用 init 时分配 CUDA 资源。 */
    explicit CudaDetector(Options options);
  };

  /** @brief 通用 CPU 机载设备的 ONNX Runtime IDetector 实例。 */
  class OnnxRuntimeDetector final : public NeuralDetector {
  public:
    /** @brief 保存 ONNX 配置；调用 init 时建立优化推理会话。 */
    explicit OnnxRuntimeDetector(Options options);
  };

  /** @brief Intel CPU/GPU 等 OpenVINO 支持设备的 IDetector 实例。 */
  class OpenVinoDetector final : public NeuralDetector {
  public:
    /** @brief 保存 ONNX/IR 配置；调用 init 时在指定设备编译模型。 */
    explicit OpenVinoDetector(Options options);
  };

}  // namespace pure::autoaim::detail
```

### src/auto_aim/detector/armor_network.hpp

[查看源文件](../../../src/auto_aim/detector/armor_network.hpp)

```cpp
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace pure::autoaim::detector {

  /** @brief RobotPilots 装甲板网络输出契约，不适用于普通 YOLO 检测模型。 */
  enum class ArmorModel {
    kRobotPilotsV5,
    kRobotPilotsV8,
    kRobotPilotsRuneV8  ///< 独立五关键点符模型 [1,18,N]。
  };

  /** @brief 三个推理后端共用的模型与后处理配置。 */
  struct NetworkOptions {
    std::filesystem::path
        model_path;  ///< ONNX、OpenVINO IR 或 TensorRT engine。
    ArmorModel model{ArmorModel::kRobotPilotsV8};  ///< V8 为 [1,21,N]。
    int input_width{640}, input_height{480};  ///< 固定 NCHW 输入，batch=1。
    double input_scale{1.0 / 255.0};   ///< RGB 像素乘数，须与导出模型一致。
    double confidence_threshold{0.5};  ///< (0,1)。
    double keypoint_threshold{0.5};    ///< 符模型五点均须达到此置信度。
    double rune_nms_distance_px{30};   ///< 原图符叶中心距离抑制门限。
    double nms_threshold{0.2};         ///< IoU 阈值，(0,1]。
    std::size_t max_detections{32};    ///< NMS 后输出上限。
    int target_color{-1};  ///< -1 保留蓝红白；0 蓝、1 红、2 白；紫色始终丢弃。
    std::string device{"CPU"};  ///< OpenVINO 设备；TensorRT 使用 device_id。
    int device_id{0};           ///< CUDA 设备编号。
    int num_threads{1};         ///< ONNX Runtime CPU intra-op 线程数。
  };

  /** @brief 连续的单精度张量；引擎负责转换 FP16 输入输出。 */
  struct Tensor {
    std::vector<std::int64_t> shape;  ///< 按模型端口定义的维度。
    std::vector<float> values;        ///< 拥有数据，不借用 SDK 请求缓冲。
  };

  /** @brief 非拥有图像视图，调用期间像素必须有效。 */
  struct ImageView {
    const std::uint8_t* data{nullptr};  ///< 图像首地址。
    int width{0}, height{0};            ///< 像素尺寸。
    std::size_t stride{0};              ///< 行跨度，字节。
    int channels{3};                    ///< 1 为灰度，3 为 RGB 或 BGR。
    bool bgr{false};                    ///< 三通道时是否需要 BGR → RGB。
  };

  /** @brief 同一帧预处理结果及坐标还原参数。 */
  struct NetworkInput {
    Tensor tensor;           ///< RGB、NCHW、float、乘 input_scale。
    double scale{1};         ///< 等比例缩放系数。
    int pad_x{0}, pad_y{0};  ///< 居中填充偏移，像素。
    int origin_width{0}, origin_height{0};  ///< 原图尺寸，像素。
  };

  /** @brief 解码后的目标；装甲板 LT/LB/RB/RT，符 top/left/R/right/bottom。 */
  struct ArmorDetection {
    std::array<std::array<double, 2>, 5> points{};  ///< 原图像素坐标。
    std::size_t point_count{4};                     ///< 装甲板 4 点；符 5 点。
    double confidence{0};                           ///< [0,1]。
    int class_id{-1}, color_id{-1};                 ///< 上游类别与颜色编号。
  };

  /** @brief 校验数值配置；不读取模型、不初始化设备，失败抛 invalid_argument。
   */
  void validate(const NetworkOptions& options);

  /** @brief 计算张量元素数，拒绝非正维度及乘法溢出。 */
  std::size_t elementCount(const std::vector<std::int64_t>& shape);

  /** @brief 检查输入是否匹配配置；负维度作为动态维度，失败抛异常。 */
  void validateInputShape(const std::vector<std::int64_t>& shape,
                          const NetworkOptions& options);

  /** @brief 校验 batch=1 的 V5 [1,N,22] / V8 [1,21,N] 输出。 */
  void validateOutputShape(const std::vector<std::int64_t>& shape,
                           ArmorModel model);

  /** @brief RGB 转换、双线性缩放、居中填充 124 与 NCHW 像素缩放。
   * @pre options 已经 validate 校验；ImageView 数据长度由调用者检查。
   */
  NetworkInput preprocess(const ImageView& image,
                          const NetworkOptions& options);

  /** @brief 按 RobotPilots 契约解码、还原四角点并执行跨类别 NMS。
   * @pre options 已经 validate 校验。
   * @throws std::invalid_argument 输出张量形状或缓冲长度错误。
   * @note 不包含上游的白色装甲板历史关联策略；按 target_color 静态筛选。
   */
  std::vector<ArmorDetection> postprocess(const Tensor& output,
                                          const NetworkInput& input,
                                          const NetworkOptions& options);

  /** @brief IEEE 754 binary16 转 float，保留无穷与 NaN。 */
  float halfToFloat(std::uint16_t value) noexcept;

  /** @brief float 转 binary16，按最近值、偶数舍入。 */
  std::uint16_t floatToHalf(float value) noexcept;

  /** @brief 独占同步推理会话；实例不得并发调用，输入输出均为自有缓冲。 */
  class InferenceEngine {
  public:
    virtual ~InferenceEngine() = default;
    /** @brief 执行 batch=1 推理；失败抛异常，不返回伪造空检测。 */
    virtual Tensor infer(const Tensor& input) = 0;
  };

  /** @brief 创建 TensorRT 10+ 会话与 CUDA 缓冲；不可用或初始化失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeTensorRtEngine(
      const NetworkOptions& options);
  /** @brief 创建 ONNX Runtime CPU 会话并启用图优化；失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeOnnxRuntimeEngine(
      const NetworkOptions& options);
  /** @brief 在配置设备上编译 OpenVINO 模型并创建同步请求；失败抛异常。 */
  std::unique_ptr<InferenceEngine> makeOpenVinoEngine(
      const NetworkOptions& options);

}  // namespace pure::autoaim::detector
```

### src/auto_aim/autoaim_common/tracker/product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/product.hpp)

```cpp
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "factory/autoaim_factory.hpp"
#include "predictor/constant_velocity.hpp"

namespace pure::autoaim::detail {

  /** @brief 恒速卡尔曼跟踪产品，包装 predictor 目录的滤波与三角化内核。 */
  class ConstantVelocityTracker final : public core::ITracker {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 2> target_size_m{0.135, 0.055};  ///< 目标宽高 m。
      double frequency_hz{30};                            ///< 建议调度频率。
      double max_prediction_s{0.3};    ///< 无观测最长预测时长。
      double process_noise{5.0};       ///< 加速度过程噪声，m/s²。
      double measurement_noise{0.05};  ///< 位置测量噪声，m。
      double gate_distance_m{1.0};     ///< 关联门限，m。
      double min_confidence{0.3};      ///< 采用检测的最低置信度。
      bool lidar_assist{false};        ///< 视觉丢失时启用雷达动态航迹辅助。
      double lidar_max_age_s{0.3};     ///< 雷达快照最大年龄，s。
      double lidar_association_gate_m{1.0};  ///< 与视觉航迹的关联门限，m。
      double lidar_velocity_noise_mps{0.3};  ///< 雷达速度伪量测标准差，m/s。
      double lidar_max_hold_s{1.2};  ///< 视觉丢失后最长辅助保持时间，s。
    };

    /** @brief 使用已校验的参数构造滤波器。 */
    explicit ConstantVelocityTracker(Options options);

    /** @brief 重置滤波器、跟踪身份与观测时间。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 更新目标估计；必须先初始化，输入时间使用单调时钟。 */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    /** @brief 将相机系点变换到观察者消息头参考系，单位 m。 */
    std::optional<core::Vec3d> toReference(const core::AutoAimInput& input,
                                           const core::Vec3d& point) const;

    Options options_;
    bool initialized_{false};
    std::uint64_t track_id_{0};
    std::optional<core::Timestamp> last_now_ns_;
    std::optional<core::Timestamp> last_obs_ns_;
    predictor::Filter filter_;
  };

}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/tracker/prediction.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/prediction.hpp)

```cpp
#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "data/autoaim_ds.hpp"

namespace pure::autoaim::detail {
  /**
   * @brief 以预测器专属采样函数构造公共序列，统一网格、期限和数值检查。
   * @param state 最近一次 track 快照，包括无效快照。
   * @param request 有界的绝对时间采样网格，不能早于估计快照。
   * @param sample 接受距估计时刻的秒数，返回该算法的真实模型预测点。
   * @return 保留估计来源的序列；到期限截断，模型数值异常使全序列失效。
   */
  template <typename Sample>
  core::TargetPrediction buildPrediction(
      const core::TargetState& state,
      const core::TargetPredictionRequest& request, Sample sample) {
    if (request.start_ns < 0 || request.step_ns <= 0 || request.count == 0
        || request.count > 201 || request.step_ns > 2000000000LL
        || static_cast<core::Timestamp>(request.count - 1)
               > 2000000000LL / request.step_ns) {
      throw std::invalid_argument("invalid target prediction grid");
    }
    const auto span = static_cast<core::Timestamp>(request.count - 1)
                    * request.step_ns;
    if (request.start_ns > std::numeric_limits<core::Timestamp>::max() - span) {
      throw std::invalid_argument("target prediction time overflows");
    }
    core::TargetPrediction result;
    result.header = state.header;
    result.track_id = state.track_id;
    result.tracking = state.tracking;
    result.confidence = state.confidence;
    result.valid_until_ns = state.valid_until_ns;
    result.lidar_assisted = state.lidar_assisted;
    if (state.header.stamp_ns < 0 || state.header.frame == core::Frame::kUnknown
        || request.start_ns < state.header.stamp_ns
        || request.start_ns >= state.valid_until_ns
        || (state.tracking != core::TrackingState::kTracking
            && state.tracking != core::TrackingState::kPredicting)) {
      return result;
    }
    result.points.reserve(request.count);
    for (std::size_t i = 0; i < request.count; ++i) {
      const core::Timestamp stamp =
          request.start_ns + static_cast<core::Timestamp>(i) * request.step_ns;
      if (stamp > state.valid_until_ns) {
        break;
      }
      auto point = sample(static_cast<double>(stamp - state.header.stamp_ns)
                          * 1e-9);
      point.stamp_ns = stamp;
      if (!point.pose.position.allFinite() || !point.velocity.allFinite()
          || !point.pose.orientation.coeffs().allFinite()
          || std::abs(point.pose.orientation.norm() - 1) > 1e-6) {
        result.points.clear();
        result.tracking = core::TrackingState::kLost;
        return result;
      }
      result.points.push_back(std::move(point));
    }
    return result;
  }
}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/tracker/special_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/special_product.hpp)

```cpp
#pragma once

#include <optional>

#include "factory/autoaim_factory.hpp"
#include "predictor/outpost.hpp"
#include "predictor/rune_motion.hpp"

namespace pure::autoaim::detail {
  /** @brief 专用固定目标预测器；不与四板整车共享轨迹或滤波状态。 */
  class SpecialTracker final : public core::ITracker {
  public:
    /** @brief 独立产品模式，由工厂固定，不根据检测类别猜测大小符。 */
    enum class Kind { kOutpost, kSmallRune, kLargeRune };
    /** @brief 相机几何、生命周期与算法参数，长度单位 m、时间单位 s。 */
    struct Options {
      Kind kind{Kind::kOutpost};
      double frequency_hz{100}, max_prediction_s{0.25};
      double min_confidence{0.5}, max_reprojection_error_px{5};
      double prediction_horizon_s{0.1};
      std::uint64_t min_tracking_frames{5};
      std::array<double, 2> armor_size_m{0.135, 0.055};  ///< 前哨板尺寸。
      double rune_radius_m{0.7}, rune_half_width_m{0.15},
          rune_half_height_m{0.15};
      double center_gate_m{0.5},
          radius_gate_m{0.2};  ///< 符心和半径量测门限，m。
      predictor::OutpostOptions outpost;
      predictor::RuneMotionOptions motion;
    };
    /** @brief 保存并校验快照；不访问模型或设备。 */
    explicit SpecialTracker(Options options);
    /** @brief 清空本实例状态。 */
    void init() override;
    /** @brief 返回建议处理频率，Hz，不创建线程。 */
    double getFreq() const noexcept override;
    /**
     * @brief 同帧检测、标定和同步观察者更新专用目标。
     * @note 须使用 kMap/kOdom 连续参考系。重复、乱序或无效快照返回 lost
     * 且不污染历史；来源变化/超期重新建轨。颜色白板不用于首次建前哨轨。
     * 符只接受 DetectionKind::kRune 的未击打类 0，激活类 1/2 不参与瞄准。
     * TargetState.pose 为当前靶位，扩展字段提供非线性未来位置。
     */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    void clear();
    bool updateOutpost(const core::AutoAimInput& input,
                       const core::DetectionFrame& detections);
    bool updateRune(const core::AutoAimInput& input,
                    const core::DetectionFrame& detections);
    core::TargetState output(const core::AutoAimInput& input,
                             bool accepted) const;
    Options options_;
    predictor::OutpostFilter outpost_;
    predictor::RuneMotion motion_;
    bool initialized_{false};
    std::uint64_t id_{0}, accepted_frames_{0};
    std::optional<core::Timestamp> last_stamp_, last_observation_;
    core::DataHeader image_source_, observer_source_;
    core::Vec3d center_{core::Vec3d::Zero()}, normal_{core::Vec3d::UnitX()};
    double confidence_{0};
  };
}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/runtime/parallel_predictors.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/runtime/parallel_predictors.hpp)

```cpp
#pragma once

#include <array>
#include <memory>
#include <string>

#include "factory/autoaim_factory.hpp"

namespace pure::autoaim {
  /** @brief 同一输入快照的整车、前哨站、小符、大符四路结果。 */
  struct ParallelTargets {
    std::array<core::TargetState, 4>
        targets;  ///< 下标对应 AutoAimMode；非零轨迹号高两位编码模式。
    core::DetectionFrame
        rune_detections;  ///< 独立符模型输出，可用于日志和调试。
    /** @brief 返回显式模式对应结果；非法模式抛 invalid_argument。 */
    const core::TargetState& selected(core::AutoAimMode mode) const;
  };
  /**
   * @brief 四路专用预测器运行器；装甲板检测复用，符检测为独立实例。
   * @note process 不可重入。每个产品由一个任务独占，异步任务全部 join
   * 后返回；输入快照只读且不跨帧积压。init 才访问符模型/推理设备。
   */
  class ParallelPredictors {
  public:
    /** @brief 构造并校验工厂，算法名称错误抛 invalid_argument。 */
    ParallelPredictors(const std::string& vehicle_algorithm,
                       const std::string& rune_detector_algorithm);
    /** @brief 注入独立产品，供设备适配与无 SDK 合同测试；类型不符抛异常。 */
    ParallelPredictors(
        std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers,
        std::unique_ptr<core::IAutoAimProduct> rune_detector);
    /** @brief 初始化四路预测器和专用符检测；失败显式抛异常。 */
    void init();
    /** @brief 同帧更新所有目标，无论当前输出模式为何。 */
    ParallelTargets process(const core::AutoAimInput& input,
                            const core::DetectionFrame& armor_detections);
    /** @brief 对选定模式只读生成预测序列，保留与 process 一致的模式轨迹号。 */
    core::TargetPrediction predict(
        core::AutoAimMode mode,
        const core::TargetPredictionRequest& request) const;

  private:
    std::array<std::unique_ptr<core::IAutoAimProduct>, 4> trackers_;
    std::unique_ptr<core::IAutoAimProduct> rune_detector_;
    bool initialized_{false};
  };
}  // namespace pure::autoaim
```

### src/auto_aim/autoaim_common/tracker/vehicle_product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/tracker/vehicle_product.hpp)

```cpp
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "factory/autoaim_factory.hpp"
#include "predictor/vehicle_ekf.hpp"

namespace pure::autoaim::detail {

  /** @brief 四角点 PnP、输入时序校验与整车 EKF 的 core 接入产品。 */
  class VehicleEkfTracker final : public core::ITracker {
  public:
    /** @brief 工厂校验后持有的配置快照，所有尺寸均为实物角点间距。 */
    struct Options {
      predictor::VehicleEkfOptions filter;  ///< 内核配置。
      double frequency_hz{100};  ///< 建议事件处理频率，不创建后台线程。
      std::array<double, 2> small_armor_size_m{0.135, 0.055};  ///< 小板宽高 m。
      std::array<double, 2> large_armor_size_m{0.23, 0.055};   ///< 大板宽高 m。
      std::vector<int> large_class_ids{1};  ///< 大板模型类别，不猜测物理尺寸。
      double max_reprojection_error_px{3};  ///< PnP RMS 门限，px。
      double min_confidence{0.3};           ///< 检测置信度下限。
      double max_prediction_s{0.3};  ///< 距最后有效量测的最长预测时间，s。
      std::uint64_t min_tracking_frames{3};  ///< 获取到跟踪的最少有效帧数。
    };

    /** @brief 保存配置并校验；不访问相机、设备或模型文件。 */
    explicit VehicleEkfTracker(Options options);
    /** @brief 清空跟踪器，下一观测开始新会话内轨迹。 */
    void init() override;
    /** @brief 返回建议处理频率，Hz。 */
    double getFreq() const noexcept override;
    /**
     * @brief 用同帧四角点更新整车状态，并输出四面估计和几何不确定度。
     * @note 图像与检测的时间/序号/session 必须完全相同，观察者和云台须
     * 插值到图像时刻。参考系须为连续的、重力对齐的 kMap/kOdom；坏快照
     * 返回 kLost 且不污染滤波。源 session/参考系变化或超期后重新建轨。
     * 缺角点不以外接框补造朝向；检测失败只在期限内预测。首次只接受颜色
     * 0/1 的四板类别 0..5，白板仅可延续同类别已知轨迹。
     * TargetState.pose/velocity 是选定面的状态，整车中心见 vehicle。
     */
    core::TargetState track(const core::AutoAimInput& input,
                            const core::DetectionFrame& detections) override;

    /** @brief 按本预测器运动模型生成当前及未来状态，不推进估计历史。 */
    core::TargetPrediction predict(
        const core::TargetPredictionRequest& request) const override;

  private:
    core::TargetState update(const core::AutoAimInput& input,
                             const core::DetectionFrame& detections);
    core::TargetState latest_;
    std::vector<predictor::ArmorObservation> observations(
        const core::AutoAimInput& input,
        const core::DetectionFrame& detections) const;
    core::TargetState output(const core::DataHeader& header,
                             core::TrackingState tracking,
                             double confidence) const;
    Options options_;
    predictor::VehicleEkf filter_;
    bool initialized_{false};
    std::uint64_t track_id_{0}, accepted_frames_{0};
    std::optional<core::Timestamp> last_stamp_, last_observation_;
    core::DataHeader image_source_, observer_source_;
  };

}  // namespace pure::autoaim::detail
```

### src/auto_aim/autoaim_common/solver/product.hpp

[查看源文件](../../../src/auto_aim/autoaim_common/solver/product.hpp)

```cpp
#pragma once

#include <array>

#include "factory/autoaim_factory.hpp"
#include "gimbal/ballistics.hpp"

namespace pure::autoaim::detail {

  /** @brief 几何云台解算产品，包装 gimbal 目录的角度解算内核。 */
  class GimbalSolver final : public core::IAimSolver {
  public:
    /** @brief 工厂已校验的产品参数快照。 */
    struct Options {
      std::array<double, 3> gimbal_offset_m{0, 0, 0};  ///< 云台在 base 位置。
      double frequency_hz{100};                        ///< 建议调度频率。
      double validity_s{0.1};                          ///< 解算结果有效时长。
      bool ballistic{false};                           ///< 是否启用弹道拦截。
      gimbal::BallisticOptions projectile;             ///< 弹丸模型。
      std::array<double, 3> muzzle_offset_m{0, 0, 0};
      ///< 枪口相对云台转轴的 base 系附加偏移，m。
      double fire_tolerance_rad{0};  ///< 发射对准容差，rad。
      double max_target_age_s{0};    ///< 目标观测最大年龄，s。
      double max_feedback_age_s{0};  ///< 云台反馈最大年龄，s。
    };

    /** @brief 使用已校验的参数构造产品。 */
    explicit GimbalSolver(Options options);

    /** @brief 初始化解算产品；本产品无跨帧状态。 */
    void init() override;

    /** @brief 返回建议调度频率，单位 Hz。 */
    double getFreq() const noexcept override;

    /** @brief 弹道模式请求覆盖发射延迟与最大飞行时间的预测网格。 */
    core::TargetPredictionRequest predictionRequest(
        core::Timestamp now_ns) const override;

    /**
     * @brief 解算 base 系云台角度和可选的弹道拦截与发射许可。
     * @param[in] target 预测序列，首点必须为 now_ns。
     * @param[in] observer 当前观察者与云台反馈。
     * @param[in] now_ns 当前单调时钟，ns。
     * @return 无效输入返回无效解；弹道样本不足时回退到几何角度并撤销发射许可。
     */
    core::AimSolution solve(const core::TargetPrediction& target,
                            const core::ObserverState& observer,
                            core::Timestamp now_ns) override;

  private:
    Options options_;
  };

}  // namespace pure::autoaim::detail
```

### src/core/factory/driver_factory.hpp

[查看源文件](../../../src/core/factory/driver_factory.hpp)

```cpp
#pragma once

#include <cstdint>
#include <string>

#include "factory/abstract.hpp"

namespace pure::core {

  /// @brief 硬件驱动产品类别。
  enum class DriverModule : std::uint8_t { kLivox, kSerial, kHik };

  /// @brief 驱动生命周期；init 准备资源，start 启动采集线程。
  class IDriver : public IProduct {
  public:
    /// @brief 返回硬件类别。
    virtual DriverModule module() const noexcept = 0;
    /// @brief 启动已初始化的驱动，失败抛异常；重复启动保持运行。
    virtual void start() = 0;
    /// @brief 停止采集并等待线程退出；可重复调用。
    virtual void stop() = 0;
    /// @brief 查询采集线程是否运行。
    virtual bool running() const noexcept = 0;
    /// @brief 返回共享内存接收通道名称；仅 init 成功后保证可连接。
    virtual const std::string& sharedMemoryName() const noexcept = 0;
    /// @brief 返回实际输出频率，Hz；不足两个样本或停止时为 0。
    double getFreq() const noexcept override = 0;
  };

  /// @brief 仅创建硬件驱动产品的抽象工厂。
  class IDriverFactory : public ITypedFactory<IDriver> {};

  /// @brief 用配置回调或默认构造创建独立驱动。
  /// @tparam Product 实现 IDriver 的具体驱动。
  template <typename Product>
  using DriverFactory = ConcreteFactory<Product, IDriverFactory>;

}  // namespace pure::core
```

### src/driver/include/driver_frequency.hpp

[查看源文件](../../../src/driver/include/driver_frequency.hpp)

```cpp
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

namespace pure::driver {
  /// @brief 使用单调时钟统计启动以来的平均输出频率；一个线程记录，多线程查询。
  class DriverFrequency {
  public:
    /// @brief 新会话开始时清除历史；采集线程停止后调用。
    void reset() noexcept {
      first_ = 0;
      last_ = 0;
      count_ = 0;
    }
    /// @brief 记录一条输出，由唯一采集线程调用。
    void tick() noexcept {
      const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::steady_clock::now().time_since_epoch())
                           .count();
      if (count_.load() == 0) {
        first_.store(now);
      }
      last_.store(now);
      count_.fetch_add(1);
    }
    /// @brief 返回平均 Hz；少于两条输出时返回 0。
    double get() const noexcept {
      const auto count = count_.load();
      const auto elapsed = last_.load() - first_.load();
      return count > 1 && elapsed > 0 ? (count - 1) * 1e9 / elapsed : 0;
    }

  private:
    std::atomic<std::int64_t> first_{0}, last_{0};
    std::atomic<std::uint64_t> count_{0};
  };
}  // namespace pure::driver
```

### src/driver/livox_driver/include/livox_driver/livox_types.hpp

[查看源文件](../../../src/driver/livox_driver/include/livox_driver/livox_types.hpp)

```cpp
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace pure {
  namespace driver {

    // ----------------------------------------------------------------------------
    // 常量
    // ----------------------------------------------------------------------------

    // 单包最大有效载荷。Livox 单包 < 1500B（以太网 MTU），2048
    // 足够覆盖全部机型。
    constexpr std::size_t kLivoxMaxUdpPayload = 2048;

    constexpr float kLivoxGravity = 9.80665f;
    constexpr double kLivoxPi = 3.14159265358979323846;

    // 数据包类型。数值刻意与 SDK 的 LivoxLidarPointDataType 保持一致，
    // 这样 .cpp 里做映射时一眼能对上（见 livox_types.cpp 的 static_assert）。
    enum LidarDataType : uint8_t {
      kDataTypeImu = 0x00,
      kDataTypeCartesianHigh = 0x01,
      kDataTypeCartesianLow = 0x02,
      kDataTypeSpherical = 0x03,
      kDataTypeDoubleEcho = 0x11,
    };

    // 雷达型号（只用于日志与配置校验，不参与取流逻辑）
    enum class LidarModel {
      kUnknown = 0,
      kMid40,
      kTele,
      kHorizon,
      kMid70,
      kAvia,
      kMid360,
      kIndustrialHap,
      kHap,
      kAvia2,
      kMid360s,
      kMid360l,
    };

    // 期望 SDK 下发的点云格式。Mid360 默认用 kCartesianHigh（mm
    // 整数，14B/点）。
    enum class PointDataType {
      kCartesianHigh,
      kCartesianLow,
      kSpherical,
      kDoubleEcho,
    };

    // ----------------------------------------------------------------------------
    // 点 / 帧 / IMU
    // ----------------------------------------------------------------------------

    // 单点。x/y/z 单位 m，intensity 0~255，tag 为雷达原始标签位（原样透传）。
    struct PointXYZI {
      float x;
      float y;
      float z;
      float intensity;
      uint8_t tag;

      PointXYZI() : x(0.0f), y(0.0f), z(0.0f), intensity(0.0f), tag(0) {
      }
      PointXYZI(float px, float py, float pz, float pi, uint8_t pt)
          : x(px), y(py), z(pz), intensity(pi), tag(pt) {
      }
    };

    // 一帧点云。FrameAssembler 使用 frame_cnt，并以 100ms 设备时间窗兜底。
    struct PointCloudFrame {
      uint32_t handle;       // 雷达句柄（SDK 里等于雷达 IP 的整型表示）
      uint32_t frame_index;  // SDK frame_cnt（0~255 循环）
      uint64_t
          timestamp_ns;  // 帧首包时间戳，ns（时基由 time_type/授时方式决定）
      uint32_t received_packets;  // 本帧实际收到的包数
      uint32_t expected_packets;  // 依据包内 udp_cnt 推断的应有包数（0 = 未知）
      bool complete;              // received >= expected 时为 true（无丢包）
      uint8_t dev_type;           // SDK 设备类型
      uint8_t data_type;          // SDK 数据类型
      std::vector<PointXYZI> points;

      PointCloudFrame() {
        clear();
      }

      void clear() {
        handle = 0;
        frame_index = 0;
        timestamp_ns = 0;
        received_packets = 0;
        expected_packets = 0;
        complete = true;
        dev_type = 0;
        data_type = 0;
        points.clear();
      }

      bool empty() const {
        return points.empty();
      }
      std::size_t size() const {
        return points.size();
      }
    };

    // 单个 IMU 采样。
    //   * acc  —— m/s^2（由 SDK 原始 g 值乘以 kLivoxGravity 得到）
    //   * gyro —— rad/s
    //   * raw_*—— SDK 直接给出的原始浮点数（Mid360 为 g 与
    //   rad/s），保留用于排查
    struct ImuSample {
      uint64_t timestamp_ns;

      float acc_x;
      float acc_y;
      float acc_z;
      float gyro_x;
      float gyro_y;
      float gyro_z;

      float raw_acc_x;
      float raw_acc_y;
      float raw_acc_z;
      float raw_gyro_x;
      float raw_gyro_y;
      float raw_gyro_z;

      ImuSample()
          : timestamp_ns(0),
            acc_x(0.0f),
            acc_y(0.0f),
            acc_z(0.0f),
            gyro_x(0.0f),
            gyro_y(0.0f),
            gyro_z(0.0f),
            raw_acc_x(0.0f),
            raw_acc_y(0.0f),
            raw_acc_z(0.0f),
            raw_gyro_x(0.0f),
            raw_gyro_y(0.0f),
            raw_gyro_z(0.0f) {
      }
    };

    // ----------------------------------------------------------------------------
    // 原始 UDP 包（SDK 回调 → 工作线程之间的传递单元）
    //
    // SDK 回调里的 LivoxLidarEthernetPacket* 只在回调期间有效，必须拷贝。
    // 这里用固定大小数组而不是 std::vector，是为了让 BlockingQueue 可以预分配
    // 环形缓冲，回调路径上不再发生堆分配。
    // ----------------------------------------------------------------------------
    struct RawPacket {
      uint32_t handle;
      uint64_t timestamp_ns;
      uint16_t time_interval;  // SDK 单位 0.1us
      uint16_t dot_num;        // 本包点数（IMU 包为采样数）
      uint16_t udp_cnt;        // 帧内包序号
      uint16_t data_len;       // payload 有效字节数
      uint8_t dev_type;
      uint8_t data_type;
      uint8_t frame_cnt;
      uint8_t time_type;
      uint8_t payload[kLivoxMaxUdpPayload]{};

      RawPacket()
          : handle(0),
            timestamp_ns(0),
            time_interval(0),
            dot_num(0),
            udp_cnt(0),
            data_len(0),
            dev_type(0),
            data_type(0),
            frame_cnt(0),
            time_type(0) {
      }
    };

    // ----------------------------------------------------------------------------
    // 无状态工具函数
    // ----------------------------------------------------------------------------

    // 单点字节数；未知类型返回 0
    std::size_t livoxPointSize(uint8_t data_type);

    // 日志用的类型名
    const char* livoxDataTypeName(uint8_t data_type);

    // 从 SDK 包头里的 8 字节字段读取时间戳（小端）
    uint64_t livoxReadTimestamp(const uint8_t timestamp[8]);

    // 把一包原始点云解码并**追加**到 frame.points，返回本包追加的点数。
    // use_second_echo 仅在 kDoubleEcho 时生效。
    std::size_t decodePointPacket(const RawPacket& packet,
                                  PointCloudFrame& frame,
                                  bool use_second_echo = false);

    // 把一包原始 IMU 数据解码到调用方提供的缓冲（**不分配内存**，供 SDK
    // 回调线程使用）。
    //   acc_is_g        —— SDK 原始加速度是否为 g（是则乘以 kLivoxGravity）
    //   gyro_is_rad_s   —— SDK 原始角速度是否为 rad/s（否则按 0.01deg/s 处理）
    // 返回写入的采样数，最多 max_samples 个。
    std::size_t decodeImuPacket(const RawPacket& packet, bool acc_is_g,
                                bool gyro_is_rad_s, ImuSample* out,
                                std::size_t max_samples);

    // 同上，但追加到 vector（便于测试/离线回放）
    std::size_t decodeImuPacket(const RawPacket& packet, bool acc_is_g,
                                bool gyro_is_rad_s,
                                std::vector<ImuSample>& out);

    // ----------------------------------------------------------------------------
    // FrameAssembler —— 把连续 UDP 包组装成帧（纯逻辑，无锁、无线程）
    //
    // 组装规则：
    //   * 以 SDK 的 frame_cnt 变化作为帧边界：收到属于新 frame_cnt 的包时，
    //     把上一帧交出（push 返回 true 并填充 out），再以当前包开启新帧；
    //   * frame_cnt 无变化时按 100ms 时间窗兜底，最大 200000 点；
    //   * expected_packets 由帧内相对首包 udp_cnt 的最大差值 + 1 推断，
    //     received >= expected 视为无丢包；
    //   * 流中断（雷达停转/拔网线）时由调用方用 flush() 冲刷未完成帧。
    // ----------------------------------------------------------------------------
    class FrameAssembler {
    public:
      FrameAssembler();

      void reset();

      void setUseSecondEcho(bool enabled) {
        use_second_echo_ = enabled;
      }
      bool useSecondEcho() const {
        return use_second_echo_;
      }

      bool assembling() const {
        return has_frame_;
      }
      uint32_t currentFrameIndex() const {
        return current_.frame_index;
      }
      std::size_t currentPointNum() const {
        return current_.points.size();
      }

      // 喂入一包。若该包导致上一帧结束，返回 true 并把整帧写入 out。
      bool push(const RawPacket& packet, PointCloudFrame& out);

      // 冲刷当前未完成帧；没有在组装的帧时返回 false。
      bool flush(PointCloudFrame& out);

    private:
      void startFrame(const RawPacket& packet);
      void finalize(PointCloudFrame& out);

      PointCloudFrame current_;
      bool has_frame_;
      bool use_second_echo_;
      uint32_t max_udp_cnt_;
      uint16_t first_udp_cnt_{0};
    };

    // ----------------------------------------------------------------------------
    // 配置 / 统计
    // ----------------------------------------------------------------------------

    /// @brief 跨进程雷达消息类别。
    enum class LivoxMessageKind : uint32_t { kPointPacket = 1, kImuSample = 2 };

    /// @brief 固定布局共享内存消息；点云保留原包供各消费者独立解码组帧。
    struct LivoxMessage {
      LivoxMessageKind kind{
          LivoxMessageKind::kPointPacket};  ///< 有效载荷类别。
      RawPacket packet{};  ///< 原始点云包，使用 FrameAssembler 重建点云。
      ImuSample imu{};     ///< 已换算为国际单位制的惯性样本。
    };

    struct LivoxConfig {
      std::string shm_name = "/pure_nav_livox";  ///< 共享内存环名称。
      std::size_t shm_capacity = 1024;           ///< 环容量，单位为消息槽。

      // --- 必填 ---
      std::string config_path;  // Livox SDK 的 json 配置文件路径（见
                                // config/driver/livox_mid360.json）

      // --- 目标雷达选择：都为空/0 时绑定第一个发现的雷达 ---
      std::string sn;       // 目标 SN，例如 "47MDL3C0020913"
      uint32_t handle = 0;  // 目标 handle（雷达 IP 的整型值）
      LidarModel model = LidarModel::kUnknown;  // 仅日志/校验

      // --- 数据格式 ---
      PointDataType point_data_type = PointDataType::kCartesianHigh;
      bool use_second_echo = false;  // kDoubleEcho 时取第二回波

      // --- 流开关 ---
      bool enable_point_cloud = true;
      bool enable_imu = true;

      // --- 发现雷达后是否自动下发工作模式/数据格式/IMU 使能 ---
      bool configure_on_connect = true;

      // --- IMU 原始单位（决定如何换算到 SI）---
      bool imu_acc_is_g = true;       // Mid360/HAP 为 true
      bool imu_gyro_is_rad_s = true;  // Mid360/HAP 为 true

      // --- 取流缓冲 ---
      std::size_t point_queue_capacity = 512;  // 约 0.5s（1000 包/s 量级）
      std::size_t imu_queue_capacity = 1024;   // 约 5s（200Hz）

      // --- 点云线程在多久没有新包时冲刷半帧（ms）---
      int frame_timeout_ms = 200;

      // --- 是否打印 info 级日志 ---
      bool verbose = false;

      // 检查配置自洽性；不合法时返回 false 并写入 error
      bool valid(std::string* error = nullptr) const;
    };

    std::filesystem::path defaultLivoxConfigPath();
    LivoxConfig loadLivoxConfig(
        const std::filesystem::path& path = defaultLivoxConfigPath());

    struct LivoxStats {
      uint64_t packets_received;       // SDK 回调收到的点云包
      uint64_t packets_dropped;        // 因队列满被丢弃的点云包
      uint64_t frames_published;       // 发布出去的帧
      uint64_t frames_incomplete;      // 其中有丢包的帧
      uint64_t points_published;       // 累计发布点数
      uint64_t imu_packets_received;   // SDK 回调收到的 IMU 包
      uint64_t imu_samples_published;  // 发布出去的 IMU 采样
      uint64_t imu_dropped;            // 因队列满被丢弃的 IMU 采样

      LivoxStats()
          : packets_received(0),
            packets_dropped(0),
            frames_published(0),
            frames_incomplete(0),
            points_published(0),
            imu_packets_received(0),
            imu_samples_published(0),
            imu_dropped(0) {
      }
    };

    // 设备类型（SDK 数值）→ 型号
    LidarModel lidarModelFromSdkType(uint8_t dev_type);

    // 型号 → 便于阅读的名字
    const char* lidarModelName(LidarModel model);

  }  // namespace driver
}  // namespace pure
```

### src/driver/livox_driver/include/livox_driver/livox_driver.hpp

[查看源文件](../../../src/driver/livox_driver/include/livox_driver/livox_driver.hpp)

```cpp
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "factory/driver_factory.hpp"
#include "driver_frequency.hpp"
#include "livox_driver/blocking_queue.hpp"
#include "livox_driver/livox_types.hpp"
#include "shared_ring_buffer.hpp"

namespace pure {
  namespace driver {

    class LivoxSdkRuntime;  // 定义在 livox_driver.cpp：SDK 生命周期 +
                            // 全局回调路由

    using PointCloudCallback = std::function<void(const PointCloudFrame&)>;
    using ImuCallback = std::function<void(const ImuSample&)>;

    /// @brief Livox 雷达产品；生命周期串行调用，SDK
    /// 回调与两个工作线程分工采集。
    class LivoxDriver final : public core::IDriver {
    public:
      /// @brief 创建未配置的驱动，兼容 start(config) 入口。
      LivoxDriver();
      /// @brief 保存配置，构造时不打开硬件。
      /// @param config 设备与共享内存配置。
      explicit LivoxDriver(LivoxConfig config);
      /// @brief 停止工作线程并释放 SDK 与共享内存。
      ~LivoxDriver() override;
      LivoxDriver(const LivoxDriver&) = delete;
      LivoxDriver& operator=(const LivoxDriver&) = delete;

      /// @brief 校验配置并创建共享内存环；运行中禁止重置。
      void init() override;
      /// @brief 使用构造配置启动已初始化的产品，失败抛异常。
      void start() override;
      /// @brief 兼容入口：创建共享内存并启动 SDK 与采集线程。
      /// @param config 本次启动配置；已有环的名称和容量必须一致。
      /// @return 启动成功返回 true；不代表雷达已连接，重复启动返回 false。
      bool start(const LivoxConfig& config);
      /// @brief 注销路由、唤醒并等待工作线程，然后释放 SDK 引用；可重复调用。
      void stop() override;
      /// @brief 查询采集线程是否运行，与设备连接状态分开。
      bool running() const noexcept override {
        return running_.load();
      }
      /// @brief 返回雷达驱动类别。
      core::DriverModule module() const noexcept override;
      /// @brief 返回点云帧平均 Hz；仅惯性模式统计惯性样本 Hz，停止时为 0。
      double getFreq() const noexcept override;
      /// @brief 返回跨进程消息环名称。
      const std::string& sharedMemoryName() const noexcept override;

      /// @brief 等待目标雷达被发现并绑定。
      /// @param timeout_ms 超时毫秒数；0 只查询当前状态，负值无限等待。
      /// @return 已绑定返回 true，超时返回 false。
      bool waitForLidar(int timeout_ms);
      /// @brief 查询是否已经绑定目标雷达。
      bool connected() const {
        return connected_.load();
      }
      /// @brief 返回 SDK 中的设备句柄。
      uint32_t handle() const {
        return handle_.load();
      }
      /// @brief 返回绑定设备的序列号副本。
      std::string serialNumber() const;
      /// @brief 返回绑定设备的地址副本。
      std::string lidarIp() const;
      /// @brief 返回绑定设备型号，尚未绑定时为未知。
      LidarModel model() const {
        return model_.load();
      }
      /// @brief 返回本次会话配置；调用方不得跨 init/start 留存引用。
      const LivoxConfig& config() const {
        return config_;
      }

      /// @brief 设置点云工作线程的同步消费回调。
      /// @param callback 可为空；回调中禁止 stop
      /// 或长时间阻塞，数据仅在调用期间有效。
      void setPointCloudCallback(PointCloudCallback callback);
      /// @brief 设置惯性工作线程的同步消费回调。
      /// @param callback 可为空；回调中禁止 stop 或长时间阻塞。
      void setImuCallback(ImuCallback callback);
      /// @brief 获取最近点云帧的深拷贝。
      /// @param frame 接收点云副本。
      /// @return 尚无点云返回 false。
      bool latestFrame(PointCloudFrame& frame) const;
      /// @brief 获取最近惯性样本的副本。
      /// @param sample 接收样本副本。
      /// @return 尚无样本返回 false。
      bool latestImu(ImuSample& sample) const;
      /// @brief 返回累计包数、帧数与队列丢弃统计快照。
      LivoxStats stats() const;
      /// @brief 清除累计数据统计，不影响当前会话的频率统计。
      void resetStats();

    private:
      friend class LivoxSdkRuntime;

      // ---- 以下方法在 SDK 回调线程里执行，必须保持非阻塞 ----
      bool accepts(uint32_t handle, const char* sn) const;
      void bindLidar(uint32_t handle, uint8_t dev_type, const char* sn,
                     const char* ip);
      void onRawPointPacket(const RawPacket& packet);
      void onRawImuPacket(const RawPacket& packet);
      void onSdkPushMessage(uint8_t dev_type, const std::string& info);

      // ---- 工作线程 ----
      void pointThreadMain();
      void imuThreadMain();
      void publishFrame(PointCloudFrame& frame);
      void publishImu(const ImuSample& sample);

      void configureLidar(uint32_t handle);

      // ---- 配置（start() 里写一次，之后只读）----
      LivoxConfig config_;
      std::unique_ptr<common::SharedRingBuffer<LivoxMessage>> shm_;
      DriverFrequency frequency_;

      std::mutex lifecycle_mutex_;  // 串行化 start()/stop()

      std::atomic<bool> running_;
      std::atomic<bool> connected_;
      std::atomic<uint32_t> handle_;
      std::atomic<LidarModel> model_;

      bool point_enabled_;
      bool imu_enabled_;
      bool imu_acc_is_g_;
      bool imu_gyro_is_rad_s_;
      int frame_timeout_ms_;

      mutable std::mutex lidar_mutex_;
      std::condition_variable lidar_cv_;
      std::string sn_;
      std::string ip_;

      BlockingQueue<RawPacket> point_queue_;
      BlockingQueue<ImuSample> imu_queue_;
      FrameAssembler assembler_;

      std::thread point_thread_;
      std::thread imu_thread_;

      mutable std::mutex callback_mutex_;
      PointCloudCallback point_callback_;
      ImuCallback imu_callback_;

      mutable std::mutex latest_mutex_;
      PointCloudFrame latest_frame_;
      ImuSample latest_imu_;
      bool has_frame_;
      bool has_imu_;

      std::atomic<uint64_t> st_packets_received_;
      std::atomic<uint64_t> st_packets_dropped_;
      std::atomic<uint64_t> st_frames_published_;
      std::atomic<uint64_t> st_frames_incomplete_;
      std::atomic<uint64_t> st_points_published_;
      std::atomic<uint64_t> st_imu_packets_received_;
      std::atomic<uint64_t> st_imu_samples_published_;
      std::atomic<uint64_t> st_imu_dropped_;
    };

    /// @brief Livox 具体工厂，支持配置注入。
    using LivoxDriverFactory = core::DriverFactory<LivoxDriver>;

  }  // namespace driver
}  // namespace pure
```

### src/driver/livox_driver/include/livox_driver/blocking_queue.hpp

[查看源文件](../../../src/driver/livox_driver/include/livox_driver/blocking_queue.hpp)

```cpp
// ============================================================================
// blocking_queue.hpp —— 单生产者/单消费者有界阻塞队列
//
// 为什么不用 std::queue + mutex 现成写法：
//   1. 底层是**预分配环形缓冲**（std::vector<T> 在 reset() 时一次性 resize），
//      运行期 push/pop 不发生堆分配。这对"在 SDK 回调线程里入队"很关键：
//      回调路径必须是常数时间，不能因为 malloc 抖动而拖慢 SDK 的收包线程。
//   2. push() **永不等待空位**，队列满时按策略丢包并计数，绝不阻塞 SDK 线程；
//      pop() 支持超时，便于工作线程在流中断时冲刷半帧或退出。
//   3. close() 会唤醒所有等待者，让 join 一定能返回。
//
// 命名与 filters.hpp 保持一致：容量非法时抛 std::invalid_argument。
// ============================================================================

#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace pure {
namespace driver {

// 队列满时的丢弃策略
enum class OverflowPolicy {
    kDropOldest, // 丢最旧的样本（传感器流常用：保证拿到最新数据）
    kDropNewest, // 丢刚到的样本（保证已有数据完整）
};

template <typename T>
class BlockingQueue {
public:
    // 默认容量 0：此时 push 恒返回 false 并计入丢弃，pop 只能超时/被 close 唤醒
    BlockingQueue()
        : head_(0), tail_(0), size_(0), capacity_(0), dropped_(0), closed_(false),
          policy_(OverflowPolicy::kDropOldest) {}

    explicit BlockingQueue(std::size_t capacity, OverflowPolicy policy = OverflowPolicy::kDropOldest)
        : head_(0), tail_(0), size_(0), capacity_(0), dropped_(0), closed_(false), policy_(policy) {
        reset(capacity, policy);
    }

    ~BlockingQueue() { close(); }

    BlockingQueue(const BlockingQueue&) = delete;
    BlockingQueue& operator=(const BlockingQueue&) = delete;

    // 重新分配并清空。**只能在确认没有其它线程访问时调用**（例如 start() 之前）。
    void reset(std::size_t capacity, OverflowPolicy policy = OverflowPolicy::kDropOldest) {
        if (capacity == 0) {
            throw std::invalid_argument("BlockingQueue: capacity 必须大于 0");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        buffer_.clear();
        buffer_.resize(capacity);
        head_ = 0;
        tail_ = 0;
        size_ = 0;
        capacity_ = capacity;
        dropped_ = 0;
        closed_ = false;
        policy_ = policy;
    }

    // 入队。永不等待空位；返回 true 表示 item 已入队（可能顺带挤掉了最旧样本）。
    bool push(const T& item) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (closed_ || capacity_ == 0) {
            ++dropped_;
            return false;
        }

        if (size_ == capacity_) {
            ++dropped_;
            if (policy_ == OverflowPolicy::kDropNewest) {
                return false;
            }
            // 丢最旧：覆盖写 tail_ 位置，然后整体前移
            buffer_[tail_] = item;
            tail_ = (tail_ + 1) % capacity_;
            head_ = (head_ + 1) % capacity_;
            lock.unlock();
            not_empty_.notify_one();
            return true;
        }

        buffer_[tail_] = item;
        tail_ = (tail_ + 1) % capacity_;
        ++size_;
        lock.unlock();
        not_empty_.notify_one();
        return true;
    }

    // 出队。timeout_ms < 0 表示无限等待；返回 false 表示超时或队列已关闭且为空。
    bool pop(T& out, int timeout_ms) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (timeout_ms < 0) {
            not_empty_.wait(lock, [this] { return size_ > 0 || closed_; });
        } else if (!not_empty_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                        [this] { return size_ > 0 || closed_; })) {
            return false;
        }

        if (size_ == 0) {
            return false; // 已关闭且排空
        }
        out = buffer_[head_];
        head_ = (head_ + 1) % capacity_;
        --size_;
        return true;
    }

    // 非阻塞出队
    bool tryPop(T& out) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (size_ == 0) {
            return false;
        }
        out = buffer_[head_];
        head_ = (head_ + 1) % capacity_;
        --size_;
        return true;
    }

    void close() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
        }
        not_empty_.notify_all();
    }

    bool closed() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return closed_;
    }

    bool empty() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return size_ == 0;
    }

    std::size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return size_;
    }

    std::size_t capacity() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return capacity_;
    }

    uint64_t dropped() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return dropped_;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable not_empty_;
    std::vector<T> buffer_; // 预分配环形缓冲，size == capacity_
    std::size_t head_;      // 最旧元素下标
    std::size_t tail_;      // 下一个写入位置
    std::size_t size_;
    std::size_t capacity_;
    uint64_t dropped_;
    bool closed_;
    OverflowPolicy policy_;
};

} // namespace driver
} // namespace pure
```

### src/driver/hik_driver/include/hik_driver/hik_driver.hpp

[查看源文件](../../../src/driver/hik_driver/include/hik_driver/hik_driver.hpp)

```cpp
#pragma once

#include <atomic>
#include <filesystem>
#include <memory>
#include <mutex>
#include <thread>

#include "driver_frequency.hpp"
#include "factory/driver_factory.hpp"
#include "hik_driver/hik_shared_memory.hpp"

namespace pure::driver {
  /** @brief MVS 相机配置；空 pixel_format 保留设备格式，输出始终为 RGB8。 */
  struct HikConfig {
    std::string transport{"usb"};    ///< usb 或 gige。
    std::string serial_number;       ///< 非空时优先按序列号选择设备。
    std::string camera_ip;           ///< GigE 可按当前 IP 选择，不修改设备 IP。
    uint32_t device_index{0};        ///< 在筛选后的设备列表中选择的索引。
    std::string pixel_format;        ///< MVS 像素格式名称，可留空。
    double frame_rate{30};           ///< 目标采集 Hz，实际输出受曝光等限制。
    double exposure_us{5000};        ///< 手动曝光时间 us。
    double gain{0};                  ///< 手动增益 dB。
    int white_balance{-1};           ///< -1 保留；0 关闭、1 连续、2 单次。
    bool trigger_mode{false};        ///< false 连续采集，true 等待外部触发。
    uint32_t trigger_source{2};      ///< MVS TriggerSource 枚举值。
    uint32_t trigger_activation{0};  ///< MVS TriggerActivation 枚举值。
    uint32_t timeout_ms{200};        ///< 单次取帧最长等待 ms，限制停止延迟。
    std::string shm_name{"/pure_nav_hik"};  ///< 最新 RGB8 图像共享内存名称。
    std::size_t max_frame_bytes{24 * 1024 * 1024};  ///< 像素区最大字节数。
    /** @brief 校验配置；非法值抛出 invalid_argument。 */
    void validate() const;
  };
  /** @brief 返回仓库 config/driver/hik.yaml 的绝对路径。 */
  std::filesystem::path defaultHikConfigPath();
  /** @brief 从 YAML 加载并校验相机配置，不访问硬件。 */
  HikConfig loadHikConfig(
      const std::filesystem::path& path = defaultHikConfigPath());

  /** @brief MVS 相机驱动产品；独立采集线程转换 RGB8 后发布共享内存。 */
  class HikDriver final : public core::IDriver {
  public:
    /** @brief 保存配置，构造时不打开设备。 */
    explicit HikDriver(HikConfig config = {});
    /** @brief 停止线程、关闭设备并释放本实例创建的共享内存。 */
    ~HikDriver() override;
    /** @brief 枚举并打开设备、配置参数、创建共享内存；运行中禁止调用。 */
    void init() override;
    /** @brief 启动采集；需要 init 成功，重复启动无操作。 */
    void start() override;
    /** @brief 停止并等待取帧线程；可重复调用，正常停止后可再 start。 */
    void stop() override;
    /** @brief 返回 kHik。 */
    core::DriverModule module() const noexcept override;
    /** @brief 采集线程是否存活；超时可等待，其他 SDK 错误使线程停止。 */
    bool running() const noexcept override;
    /** @brief 返回本次 start 以来成功发布帧的平均 Hz，停止时为 0。 */
    double getFreq() const noexcept override;
    /** @brief 返回图像共享内存名称。 */
    const std::string& sharedMemoryName() const noexcept override;

  private:
    struct Device;
    void run() noexcept;
    void release() noexcept;
    HikConfig config_;
    std::unique_ptr<Device> device_;
    std::unique_ptr<HikSharedMemory> image_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    std::mutex lifecycle_;
    DriverFrequency frequency_;
  };
  /** @brief 通过配置构造回调创建 HikDriver 的具体工厂。 */
  using HikDriverFactory = core::DriverFactory<HikDriver>;
}  // namespace pure::driver
```

### src/driver/hik_driver/include/hik_driver/hik_shared_memory.hpp

[查看源文件](../../../src/driver/hik_driver/include/hik_driver/hik_shared_memory.hpp)

```cpp
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace pure::driver {
  /** @brief RGB8 图像元数据；紧密排列，原点在左上，设备 ticks 不视为 ns。 */
  struct HikFrameInfo {
    uint64_t timestamp_ns{0};  ///< 主机取到图像时的单调时钟 ns。
    uint64_t device_ticks{0};  ///< SDK 设备时间戳，未做时钟同步或频率换算。
    uint64_t frame_number{0};  ///< SDK 帧号，允许设备回绕。
    uint32_t width{0};         ///< 图像列数。
    uint32_t height{0};        ///< 图像行数。
    uint32_t stride{0};        ///< 每行字节数，必须等于 width * 3。
    uint32_t data_size{0};     ///< 有效 RGB8 字节数，必须等于 stride * height。
  };
  /** @brief 进程内图像副本；vector 不存入共享内存。 */
  struct HikFrame {
    HikFrameInfo info;            ///< 帧尺寸和时间戳。
    std::vector<uint8_t> pixels;  ///< 按 RGB 顺序排列的像素。
    uint64_t sequence{0};         ///< 当前共享内存会话内的发布序号。
  };
  /**
   * @brief 带锁的最新完整图像共享缓冲；每个消费者具有独立游标。
   * @note 固定分配 max_bytes 字节像素区，只保存最新帧。flock 覆盖整帧复制，
   *       防止撕裂；创建者析构解除名称，消费者析构不影响生产者。
   *       生产者重启后须重新连接。所有进程须使用相同 ABI。
   */
  class HikSharedMemory {
  public:
    /** @brief 排他创建或连接；尺寸不符、空间不足、同名创建时抛异常。 */
    HikSharedMemory(std::string name, std::size_t max_bytes, bool create);
    ~HikSharedMemory();
    HikSharedMemory(const HikSharedMemory&) = delete;
    HikSharedMemory& operator=(const HikSharedMemory&) = delete;
    /** @brief 验证尺寸后发布 RGB8 数据；仅创建者可写，失败抛异常。 */
    void write(const HikFrameInfo& info, const uint8_t* pixels);
    /** @brief 读取最新帧；无新帧返回 false；missed 返回本连接跳过的发布数。 */
    bool read(HikFrame& frame, uint64_t* missed = nullptr);

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::driver
```

### src/driver/serial_driver/include/serial_driver.hpp

[查看源文件](../../../src/driver/serial_driver/include/serial_driver.hpp)

```cpp
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "driver_frequency.hpp"
#include "factory/driver_factory.hpp"
#include "shared_ring_buffer.hpp"

namespace pure::driver {
  /// @brief 允许配置的串口标准波特率白名单。
  inline constexpr std::array<unsigned, 8> kSupportedSerialBaudRates = {
      9600u, 19200u, 38400u, 57600u, 115200u, 230400u, 460800u, 921600u};

  /**
   * @brief 检查波特率是否在统一的串口白名单中。
   * @param[in] baud 待检查的波特率。
   * @return 属于支持列表时返回 true。
   * @note CLI `--baud` 与 serial.yaml 解析共用该函数，避免两处支持范围不一致。
   */
  bool isValidSerialBaud(unsigned baud) noexcept;

  /// @brief 串口字节块；一次读取不保证是完整协议帧，时间为主机单调时钟 ns。
  struct SerialMessage {
    std::uint64_t timestampNs{0};            ///< 接收或发送提交时间。
    std::uint32_t size{0};                   ///< 有效字节数，最大 1024。
    std::array<std::uint8_t, 1024> bytes{};  ///< 原始字节。
  };
  /// @brief Linux 原始串口与共享内存通道配置。
  struct SerialConfig {
    std::string device{"/dev/ttyUSB0"};  ///< 串口设备。
    unsigned baud{
        115200};  ///< 支持
                  ///< 9600、19200、38400、57600、115200、230400、460800、921600。
    std::string shmName{"/pure_nav_serial"};  ///< 接收环名称；发送环追加 _tx。
    std::size_t capacity{256};                ///< 每个环的消息槽数。
  };
  std::filesystem::path defaultSerialConfigPath();
  SerialConfig loadSerialConfig(
      const std::filesystem::path& path = defaultSerialConfigPath());

  /// @brief 原始 8N1 串口产品，工作线程负责接收和共享内存发送请求。
  class SerialDriver final : public core::IDriver {
  public:
    /// @brief 保存配置，构造时不打开硬件。
    /// @param config 设备、波特率及共享内存配置。
    explicit SerialDriver(SerialConfig config = {});
    /// @brief 停止线程并释放硬件与共享内存。
    ~SerialDriver() override;
    /// @brief 打开串口并排他创建接收及发送环；运行时禁止重置。
    void init() override;
    /// @brief 启动已初始化的收发线程。
    void start() override;
    /// @brief 请求停止并等待收发线程退出。
    void stop() override;
    /// @brief 返回串口产品类别。
    core::DriverModule module() const noexcept override;
    /// @brief 查询工作线程状态；设备错误后为 false。
    bool running() const noexcept override;
    /// @brief 返回接收字节块的平均频率，Hz。
    double getFreq() const noexcept override;
    /// @brief 返回接收环名称，发送环名称追加 _tx。
    const std::string& sharedMemoryName() const noexcept override;

  private:
    void run() noexcept;
    void release() noexcept;
    SerialConfig config_;
    int fd_{-1};
    std::unique_ptr<common::SharedRingBuffer<SerialMessage>> rx_, tx_;
    std::atomic<bool> running_{false};
    std::thread worker_;
    std::mutex lifecycle_;
    DriverFrequency frequency_;
  };
  /// @brief 串口具体工厂；通过构造回调注入 SerialConfig。
  using SerialDriverFactory = core::DriverFactory<SerialDriver>;
}  // namespace pure::driver
```

### src/simulation/backends/gazebo_sim/robot_control.hpp

[查看源文件](../../../src/simulation/backends/gazebo_sim/robot_control.hpp)

```cpp
#pragma once
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/System.hh>
#include <string>
#include <vector>

#include "gazebo_sim.hpp"
#include "lidar_projection.hpp"

namespace pure::simulation {
  /**
   * @brief 原生 C++ 底盘速度环与独立云台伺服，无 ROS 或异步命令转发。
   * @note 全部调用在仿真线程；底盘力环参考原 MecanumDrive2 的控制分工。
   */
  class RobotControl final : public gz::sim::System,
                             public gz::sim::ISystemPreUpdate,
                             public gz::sim::ISystemPostUpdate {
  public:
    /// @brief 保存配置，实体名称在第一步解析。
    /// @param[in] config 仿真配置。
    /// @param[in] lidar_imu_from_link 雷达刚体 IMU 相对 lidar link 的固定位姿。
    explicit RobotControl(SimulationConfig config,
                          const core::Pose3D& lidar_imu_from_link = {});
    ~RobotControl() override;
    /// @brief 设置底盘坐标系平面速度，单位 m/s、rad/s。
    void velocity(const core::Vec3d& linear, const core::Vec3d& angular);
    /// @brief 设置相对底盘的云台角度，单位 rad（退出世界航向保持模式）。
    void gimbal(double yaw_rad, double pitch_rad);
    /// @brief 设置四轴夹具四个关节目标角，rad；不存在的轴忽略。
    void gimbalFourAxis(double big_yaw_rad, double roll_rad,
                        double small_yaw_rad, double pitch_rad);
    /**
     * @brief 开启云台世界系航向保持（小陀螺时以 1 kHz 前馈反旋稳像）。
     * @param[in] world_yaw_rad 期望云台在世界系中的绝对 yaw，rad。
     * @param[in] pitch_rad 期望云台 pitch 关节角，rad。
     * @param[in] max_joint_rate_rps 云台 yaw 关节角速度上限，rad/s。
     */
    void gimbalWorldYawHold(double world_yaw_rad, double pitch_rad,
                            double max_joint_rate_rps = 12.0);
    /// @brief 物理底盘真值，原点在 chassis link。
    core::SimulationState truth() const;
    /// @brief 独立云台与施力反馈。
    RobotControlState feedback() const;
    /// @brief 读取最近约 2 s 的仿真 IMU 样本；未知 sensor_key 返回空。
    std::vector<core::ImuSample> imuSamples(
        const std::string& sensor_key) const;
    /// @brief 扫描挂载的世界位姿。
    core::Pose3D sensorPose() const;
    /// @brief 按仿真时间（s）查询雷达世界位姿，不外推异步扫描。
    std::optional<core::Pose3D> sensorPoseAt(double time_s) const;
    /// @brief 模型、底盘和云台实体是否已绑定。
    bool ready() const;
    /// @brief 物理步之前更新底盘力和云台速度伺服。
    void PreUpdate(const gz::sim::UpdateInfo& info,
                   gz::sim::EntityComponentManager& ecm) override;
    /// @brief 物理步之后读取底盘和云台反馈。
    void PostUpdate(const gz::sim::UpdateInfo& info,
                    const gz::sim::EntityComponentManager& ecm) override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::simulation
#endif
```

### src/simulation/backends/gazebo_sim/lidar_projection.hpp

[查看源文件](../../../src/simulation/backends/gazebo_sim/lidar_projection.hpp)

```cpp
#pragma once
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/msgs/laserscan.pb.h>

#include <deque>
#include <optional>

#include "data/nav_ds.hpp"
#include "simulation/common/mid360_scan_pattern.hpp"

namespace pure::simulation {
  /**
   * @brief 保存物理雷达的 Map 位姿，供异步 GPU 扫描按采样时间配准。
   * @note 仅仿真线程使用；保留最近 2 s、最多 8192 步，时间回退清空历史。
   */
  class LidarPoseHistory {
  public:
    /// @brief 记录仿真时间（s）与雷达世界位姿；同一时刻覆盖。
    void record(double time_s, const core::Pose3D& pose);
    /// @brief 平移线性插值、姿态 slerp；不外推，缺少时间覆盖时返回空。
    std::optional<core::Pose3D> at(double time_s) const;

  private:
    struct Sample {
      double time_s;
      core::Pose3D pose;
    };
    std::deque<Sample> samples_;
  };

  /**
   * @brief 将 LaserScan 的雷达局部球坐标转换成 Map 点云。
   * @param[in] scan 原生扫描；不采用消息的 world_pose 作为完整 TF。
   * @param[in] map_from_lidar 扫描时刻从物理雷达坐标系到 Map 的完整位姿。
   * @param[in] header 应用层采样身份，必须为 Map。
   * @return 无效扫描返回 incomplete；有效回波执行 p_map = t + R * p_lidar。
   */
  core::PointCloudMap projectLidarScan(const gz::msgs::LaserScan& scan,
                                       const core::Pose3D& map_from_lidar,
                                       const core::DataHeader& header);

  /**
   * @brief 在 GPU 球面深度图上按 Livox Mid-360 非重复花瓣轨迹采样并投影到 Map。
   * @param[in] scan Gazebo GPU 球面深度扫描。
   * @param[in] map_from_lidar 扫描时刻雷达在 Map 系下的位姿。
   * @param[in] header 应用层采样身份，必须为 Map。
   * @param[in] source_time_s 仿真采样时刻（s），用于跨帧推进非重复棱镜相位。
   * @param[in] config Mid-360 非重复扫描参数。
   * @return 完整非重复扫描点云；连续表面采用保边 1/r 双线性插值，深度跳变处
   *         退回最近有效栅格，不产生前景-背景飞点。
   */
  core::PointCloudMap projectLidarScanNonRepetitive(
      const gz::msgs::LaserScan& scan, const core::Pose3D& map_from_lidar,
      const core::DataHeader& header, double source_time_s,
      const Mid360ScanConfig& config = {});

  /**
   * @brief 在 GPU 球面深度图上按 Livox Mid-360
   * 非重复花瓣轨迹提取局部系原始扫描。
   * @param[in] scan Gazebo GPU 球面深度扫描。
   * @param[in] header 应用层采样身份；输出 frame 固定为 kLidar。
   * @param[in] source_time_s 仿真采样时刻（s），用于跨帧推进非重复棱镜相位。
   * @param[in] config Mid-360 非重复扫描参数。
   * @return 雷达局部坐标系非重复扫描；非法扫描返回 incomplete。
   */
  core::PointCloudMap extractRawLidarScanNonRepetitive(
      const gz::msgs::LaserScan& scan, const core::DataHeader& header,
      double source_time_s, const Mid360ScanConfig& config = {});
}  // namespace pure::simulation
#endif
```

### src/simulation/backends/gazebo_sim/scene_ray.hpp

[查看源文件](../../../src/simulation/backends/gazebo_sim/scene_ray.hpp)

```cpp
#pragma once

#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/math/Pose3.hh>
#include <sdf/World.hh>
#include <string>
#include <vector>

namespace pure::simulation {
  /**
   * @brief 静态碰撞场景的 CPU 三角形射线查询，包含嵌套模型和语义位姿。
   * @note 构造时加载网格并构建 BVH；查询排除所有动态模型，供仿真真值使用。
   */
  class SceneRay {
  public:
    /// @brief 从已解析的世界加载盒体、平面和三角网格；不支持的几何抛异常。
    explicit SceneRay(const sdf::World& world);
    /// @brief 设置世界系有限线段，单位 m。
    void SetPoints(gz::math::Vector3d from, gz::math::Vector3d to);
    /** @brief 返回最近交点距起点的距离；无交点时 entity 为空。
     * @param[out] distance 沿射线的距离，m。
     * @param[out] entity 命中静态碰撞时为非空标识。
     * @param[out] normal 可选命中面的单位法向，统一朝上；无命中时不修改。
     */
    void GetIntersection(double& distance, std::string& entity,
                         gz::math::Vector3d* normal = nullptr) const;
    /// @brief 静态场景的世界系包围盒最小点。
    gz::math::Vector3d minimum() const;
    /// @brief 静态场景的世界系包围盒最大点。
    gz::math::Vector3d maximum() const;

  private:
    struct Triangle {
      gz::math::Vector3d a, b, c;
    };
    struct Node {
      gz::math::Vector3d min, max;
      std::size_t begin, end;
      int left = -1, right = -1;
    };
    void addModel(const sdf::Model& model, const gz::math::Pose3d& parent,
                  bool parent_static);
    int build(std::size_t begin, std::size_t end);
    void intersect(int node, const gz::math::Vector3d& direction,
                   double& distance, bool& hit,
                   gz::math::Vector3d* normal) const;
    std::vector<Triangle> triangles_;
    std::vector<Node> nodes_;
    gz::math::Vector3d from_, to_;
  };
}  // namespace pure::simulation
#endif
```

### src/ui/visual/viewer.hpp

[查看源文件](../../../src/ui/visual/viewer.hpp)

```cpp
#pragma once

#include <filesystem>
#include <functional>

namespace pure::ui {
  /**
   * @brief 在主线程运行 Pangolin 三维点云、定位及规划调试窗口。
   * @param snapshot 版本 1 JSON 文件，与 Web 端共用；每 200 ms 读取。
   * @param stop_requested 外部服务退出检测，主线程每帧调用；空回调忽略。
   * @return 正常关闭返回 0；窗口创建失败等异常交给进程入口处理。
   * @note 鼠标拖动旋转/平移，滚轮缩放；面板支持图层、跟随与暂停。
   */
  int runViewer(const std::filesystem::path& snapshot,
                const std::function<bool()>& stop_requested = {});
  bool viewerInterrupted() noexcept;
}  // namespace pure::ui
```

### src/test/test_driver/ui/driver_monitor.hpp

[查看源文件](../../../src/test/test_driver/ui/driver_monitor.hpp)

```cpp
#pragma once

#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "livox_driver/livox_types.hpp"
#include "shared_ring_buffer.hpp"

namespace pure::driver::test_ui {
  using Clock = std::chrono::steady_clock;

  /** @brief 共享内存消费快照；点云单位 m，IMU 单位 m/s² 和 rad/s。 */
  struct MonitorSnapshot {
    bool attached{false};      ///< 仅表示映射成功，不表示生产者仍在写入。
    std::string error;         ///< 最近一次连接失败原因。
    uint64_t messages{0};      ///< 成功读取的消息总数，包含启动时环内已有消息。
    uint64_t packets{0};       ///< 合法点云包数。
    uint64_t samples{0};       ///< 合法 IMU 样本数。
    uint64_t frames{0};        ///< 观察到完整帧边界的次数，不保证网络无丢包。
    uint64_t missed{0};        ///< 本消费者因环覆盖跳过的消息数。
    uint64_t invalid{0};       ///< 非法类别、尺寸、数值或超限点云包数。
    uint64_t time_rewinds{0};  ///< 同一数据通道内设备时间戳倒退次数。
    Clock::time_point last_point{};  ///< 最后读取合法点云包的主机单调时间。
    Clock::time_point last_imu{};    ///< 最后读取合法 IMU 的主机单调时间。
    uint64_t point_stamp_ns{0};      ///< 最近点云包的设备时间戳。
    uint8_t time_type{0};            ///< 最近点云包的 SDK 时间类型。
    uint32_t handle{0};              ///< 当前显示的雷达句柄。
    PointCloudFrame cloud;           ///< 最新完成帧或等待首个帧边界时的预览。
    ImuSample imu;                   ///< 最新 IMU 样本。
    std::deque<ImuSample> history;   ///< 最近至多 1000 个合法 IMU 样本。
  };

  /**
   * @brief Livox 共享内存诊断消费者；不初始化 SDK、不创建或删除生产者环。
   * @note poll() 与 snapshot() 可并发调用；仅支持显示一台雷达。
   *       驱动重启后须重启消费者以连接新的共享内存会话。
   */
  class DriverMonitor {
  public:
    /** @brief 使用与驱动一致的共享内存名称及容量；不在构造时等待连接。 */
    explicit DriverMonitor(const LivoxConfig& config);
    /** @brief 有界读取最多 512 条消息；连接未就绪时每 500ms 重试。 */
    void poll();
    /** @brief 返回线程安全的有界副本，不改变读取游标。 */
    MonitorSnapshot snapshot() const;

  private:
    void consume(const LivoxMessage& message, Clock::time_point now);
    void consumePoint(const RawPacket& packet, Clock::time_point now);

    LivoxConfig config_;
    std::unique_ptr<common::SharedRingBuffer<LivoxMessage>> ring_;
    mutable std::mutex mutex_;
    MonitorSnapshot state_;
    FrameAssembler assembler_;
    Clock::time_point retry_{};
  };
}  // namespace pure::driver::test_ui
```

### src/test/test_driver/ui/camera_monitor.hpp

[查看源文件](../../../src/test/test_driver/ui/camera_monitor.hpp)

```cpp
#pragma once

#include "driver_monitor.hpp"
#include "hik_driver/hik_driver.hpp"

namespace pure::driver::test_ui {
  /** @brief 从相机共享内存实际读取的诊断状态；不会打开 MVS SDK。 */
  struct CameraSnapshot {
    bool attached{false};          ///< 是否连接共享内存。
    uint64_t frames{0};            ///< 本消费者成功读取的完整帧数。
    uint64_t missed{0};            ///< 跳过的共享内存发布数，不等同于网络丢帧。
    uint64_t invalid{0};           ///< 非法图像或读取异常数。
    double fps{0};                 ///< 本消费者平均接收 Hz。
    Clock::time_point received{};  ///< 最近取到新帧的主机单调时间。
    std::string error;             ///< 最近连接或读取错误。
    std::shared_ptr<const HikFrame> image;  ///< 最新 RGB8 完整图像副本。
  };
  /** @brief 可并发 poll/snapshot 的相机共享内存消费者。 */
  class CameraMonitor {
  public:
    /** @brief 保存相机共享内存名称与大小；无需安装 SDK 或连接硬件。 */
    explicit CameraMonitor(HikConfig config);
    /** @brief 读取最新帧，连接尚未就绪时每 500ms 重试。 */
    void poll();
    /** @brief 返回线程安全快照，图像通过只读智能指针共享。 */
    CameraSnapshot snapshot() const;

  private:
    HikConfig config_;
    std::unique_ptr<HikSharedMemory> memory_;
    mutable std::mutex mutex_;
    CameraSnapshot state_;
    DriverFrequency frequency_;
    Clock::time_point retry_{};
  };
}  // namespace pure::driver::test_ui
```

### src/common/config/yaml.hpp

[查看源文件](../../../src/common/config/yaml.hpp)

```cpp
#pragma once
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <filesystem>
#include <initializer_list>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace pure::common::config {
inline void uniqueKeys(const YAML::Node& node, const std::string& context) {
  if (node.IsMap()) {
    std::set<std::string> names;
    for (const auto& item : node) {
      const auto key = item.first.as<std::string>();
      if (!names.insert(key).second) throw std::invalid_argument(context + ": duplicate key " + key);
      uniqueKeys(item.second, context + "." + key);
    }
  } else if (node.IsSequence()) {
    for (std::size_t i = 0; i < node.size(); ++i) uniqueKeys(node[i], context + "[" + std::to_string(i) + "]");
  }
}

namespace detail {
inline YAML::Node merge(YAML::Node base, const YAML::Node& overlay) {
  if (!base.IsMap() || !overlay.IsMap()) return overlay;
  const YAML::Node& const_base = base;
  for (const auto& item : overlay) {
    const auto key = item.first.as<std::string>();
    const YAML::Node existing = const_base[key];
    if (existing.IsMap() && item.second.IsMap()) {
      base[key] = merge(existing, item.second);
    } else {
      base[key] = item.second;
    }
  }
  return base;
}

inline YAML::Node loadFile(const std::filesystem::path& path,
                           std::set<std::filesystem::path>& active) {
  const auto absolute = std::filesystem::absolute(path).lexically_normal();
  if (!active.insert(absolute).second) {
    throw std::invalid_argument("config extends cycle: " + path.string());
  }
  try {
    YAML::Node root;
    try {
      root = YAML::LoadFile(absolute.string());
    } catch (const YAML::Exception& e) {
      throw std::invalid_argument(path.string() + ": " + e.what());
    }
    if (!root.IsMap()) throw std::invalid_argument("root must be a mapping");
    uniqueKeys(root, path.string());
    if (root["extends"]) {
      if (!root["extends"].IsScalar()) {
        throw std::invalid_argument(path.string() + ": extends must name a file");
      }
      const auto name = root["extends"].as<std::string>();
      if (name.empty()) {
        throw std::invalid_argument(path.string() + ": extends must name a file");
      }
      const auto base = (absolute.parent_path() / name).lexically_normal();
      if (base.parent_path() != absolute.parent_path()) {
        throw std::invalid_argument(
            path.string() + ": extends must reference a file in the same directory");
      }
      root.remove("extends");
      root = merge(loadFile(base, active), root);
      uniqueKeys(root, path.string());
    }
    active.erase(absolute);
    return root;
  } catch (...) {
    active.erase(absolute);
    throw;
  }
}
}  // namespace detail

inline YAML::Node load(const std::filesystem::path& path) {
  std::set<std::filesystem::path> active;
  return detail::loadFile(path, active);
}
inline void keys(const YAML::Node& node, std::initializer_list<const char*> allowed,
                 const std::string& context) {
  if (!node.IsMap()) throw std::invalid_argument(context + " must be a mapping");
  std::set<std::string> names, valid;
  for (const char* name : allowed) valid.insert(name);
  for (const auto& item : node) {
    const auto name = item.first.as<std::string>();
    if (!names.insert(name).second) throw std::invalid_argument(context + ": duplicate key " + name);
    if (!valid.count(name)) throw std::invalid_argument(context + ": unknown key " + name);
  }
}
template<class T> T value(const YAML::Node& node, const char* name) {
  if (!node[name] || !node[name].IsScalar()) throw std::invalid_argument(std::string("missing scalar: ") + name);
  return node[name].as<T>();
}
inline double number(const YAML::Node& node, const char* name, bool allow_zero = false) {
  const double v = value<double>(node, name);
  if (!std::isfinite(v) || v < 0 || (!allow_zero && v == 0))
    throw std::invalid_argument(std::string(name) + " must be finite and " + (allow_zero ? "nonnegative" : "positive"));
  return v;
}
inline std::size_t count(const YAML::Node& node, const char* name) {
  const auto v = value<long long>(node, name);
  if (v < 1 || static_cast<unsigned long long>(v) > std::numeric_limits<std::size_t>::max())
    throw std::invalid_argument(std::string(name) + " must be a positive integer");
  return static_cast<std::size_t>(v);
}
// Schema version is optional for the editable process files; an explicit version
// must still be supported. Algorithm loaders can require it with value<int>().
inline void version(const YAML::Node& root) {
  if (root["version"] && value<int>(root, "version") != 1)
    throw std::invalid_argument("unsupported config version");
}
inline std::filesystem::path resolve(const std::filesystem::path& file, const std::string& name) {
  if (name.empty()) return {};
  return (std::filesystem::absolute(file).parent_path() / name).lexically_normal();
}
inline std::filesystem::path moduleFile(const std::filesystem::path& directory,
                                       const std::string& filename = "config.yaml") {
  const auto path = (directory / filename).lexically_normal();
  if (!path.is_absolute() || !std::filesystem::is_regular_file(path))
    throw std::invalid_argument("module config unavailable: " + path.string());
  return path;
}
} // namespace pure::common::config
```

### src/common/log/log.hpp

[查看源文件](../../../src/common/log/log.hpp)

```cpp
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace pure::common::log {
  /** @brief 日志等级，按详细程度到严重程度递增。 */
  enum class Level { kTrace, kDebug, kInfo, kWarn, kError, kOff };
  /** @brief 终端颜色策略；自动模式仅在 stderr 连接终端时启用颜色。 */
  enum class ColorMode { kAuto, kAlways, kNever };

  /** @brief 已通过输出过滤的原始日志，时间为 Unix 纪元起的毫秒数。 */
  struct Record {
    std::int64_t timestamp_ms{0};
    Level level{Level::kInfo};
    std::string component;
    std::string message;
  };

  /**
   * @brief 线程安全地复制进程最近 256 条日志中符合条件的记录。
   * @param[in] max_count 最多返回的条数，零返回空列表。
   * @param[in] min_level 包含该等级及更高等级。
   * @return 先筛选再取最新记录，按写入顺序排列，文本未经转义。
   */
  std::vector<Record> recentRecords(std::size_t max_count = 64,
                                    Level min_level = Level::kInfo);

  /** @brief 日志输出配置；默认仅向终端输出 INFO 及以上日志。 */
  struct Options {
    Level level{Level::kInfo};  ///< 两路输出的默认等级，独立等级未设置时继承。
    bool console{true};
    std::filesystem::path file;  ///< 记录文件路径；为空时关闭文件记录。
    std::size_t max_file_bytes{10 * 1024 * 1024};
    std::size_t backup_count{3};
    std::optional<Level> console_level;  ///< 终端独立等级；off 关闭终端。
    std::optional<Level> file_level;     ///< 文件独立等级；off 关闭文件记录。
    ColorMode color{ColorMode::kAuto};   ///< 只影响终端，文件始终不含颜色码。
    bool console_component{false};  ///< 应用开启模块标签，直接配置保持旧格式。
  };
  /**
   * @brief 解析小写日志等级名称。
   * @param[in] value trace、debug、info、warn、error 或 off。
   * @return 对应的日志等级。
   * @throws std::invalid_argument 等级名称无效。
   */
  Level parseLevel(const std::string& value);
  /**
   * @brief 校验并打开目标文件后原子替换配置，失败时保留原配置。
   * @param[in] options 输出配置；文件大小必须大于零，备份数不超过 100。
   * @throws std::invalid_argument 配置无效。
   * @throws std::runtime_error 文件打开失败。
   * @throws std::filesystem::filesystem_error 目录创建或文件状态查询失败。
   */
  void configure(const Options& options);
  /**
   * @brief 从 PURE_NAV_LOG_* 环境变量读取公共等级、独立等级、目录和颜色。
   * @param[in] process 同 configureForApp()，显式指定目录时兼容旧终端和 PID
   * 路径。
   * @throws std::invalid_argument 环境变量或进程名称无效。
   * @note 文件系统异常同 configure()，失败时保留原配置。
   */
  void configureFromEnvironment(const std::string& process);
  /**
   * @brief 配置带模块标签的 INFO 终端和带源码位置的 DEBUG 文件。
   * @param[in] process 进程名，仅允许英文字母、数字、下划线和连字符。
   * @param[in] default_log_dir 未指定 PURE_NAV_LOG_DIR 时使用，空则用
   * run/logs。
   * @return 本次日志绝对路径，目录环境变量为 off/none 或文件等级为 off 时为空。
   * @throws std::invalid_argument 等级、颜色或进程名称无效。
   * @note 文件系统异常同 configure()。尽力更新 <process>-latest.log 链接。
   */
  std::filesystem::path configureForApp(
      const std::string& process,
      const std::filesystem::path& default_log_dir = {});
  /**
   * @brief 查询指定等级是否需要输出，供宏跳过无效参数求值。
   * @param[in] level 待查询等级。
   * @return 是否至少有一路启用的输出接受该等级。
   */
  bool enabled(Level level) noexcept;
  /**
   * @brief 同步输出一条日志，异常不会传播到调用者。
   * @param[in] level 日志等级。
   * @param[in] component 模块名称，终端可选择显示。
   * @param[in] message 事件描述，控制字符会转义。
   * @param[in] source 源文件路径；空指针表示未提供位置。
   * @param[in] line 源代码行号，与 source 配合使用。
   * @param[in] function 函数名称；空指针表示未提供。
   * @note 线程安全；文件包含完整位置，终端省略源码位置。
   */
  void write(Level level, const std::string& component,
             const std::string& message, const char* source = nullptr,
             int line = 0, const char* function = nullptr) noexcept;
  /** @brief 刷新文件与 stderr 的用户态缓冲区，不执行 fsync。 */
  void flush() noexcept;

  /**
   * @brief 将消息参数按流式输出拼接后记录；格式化失败时尝试报告错误。
   * @param[in] level 日志等级。
   * @param[in] component 模块名称。
   * @param[in] source 源文件路径。
   * @param[in] line 源代码行号。
   * @param[in] function 函数名称，可为空指针。
   * @param[in] args 可使用输出流格式化的消息参数。
   */
  template <class... Args>
  void recordWithLocation(Level level, const char* component,
                          const char* source, int line, const char* function,
                          Args&&... args) noexcept {
    if (!enabled(level)) {
      return;
    }
    try {
      std::ostringstream message;
      (message << ... << std::forward<Args>(args));
      write(level, component, message.str(), source, line, function);
    } catch (...) {
      write(Level::kError, "log", "failed to format log record");
    }
  }
  /**
   * @brief 兼容不提供函数名的流式记录接口；新调用建议使用 PN_LOG_* 宏。
   * @param[in] level 日志等级。
   * @param[in] component 模块名称。
   * @param[in] source 源文件路径。
   * @param[in] line 源代码行号。
   * @param[in] args 可使用输出流格式化的消息参数。
   */
  template <class... Args>
  void record(Level level, const char* component, const char* source, int line,
              Args&&... args) noexcept {
    recordWithLocation(level, component, source, line, nullptr,
                       std::forward<Args>(args)...);
  }
}  // namespace pure::common::log

// Filtering also skips evaluation of message arguments.
#define PURE_NAV_LOG(level, component, ...)                             \
  do {                                                                  \
    if (::pure::common::log::enabled(level)) {                          \
      ::pure::common::log::recordWithLocation(                          \
          level, component, __FILE__, __LINE__, __func__, __VA_ARGS__); \
    }                                                                   \
  } while (false)
#define PN_LOG_TRACE(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kTrace, component, __VA_ARGS__)
#define PN_LOG_DEBUG(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kDebug, component, __VA_ARGS__)
#define PN_LOG_INFO(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kInfo, component, __VA_ARGS__)
#define PN_LOG_WARN(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kWarn, component, __VA_ARGS__)
#define PN_LOG_ERROR(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kError, component, __VA_ARGS__)

// Legacy terminal styles retained for existing consumers.
inline const std::string RED = "\033[1;31m", GREEN = "\033[1;32m",
                         YELLOW = "\033[1;33m";
inline const std::string BLUE = "\033[1;34m", PINK = "\033[1;35m",
                         CYAN = "\033[1;36m", WHITE = "\033[1;37m";
inline const std::string RED_LIGHT = "\033[1;91m", GREEN_LIGHT = "\033[1;92m",
                         YELLOW_LIGHT = "\033[1;93m";
inline const std::string BLUE_LIGHT = "\033[1;94m", PINK_LIGHT = "\033[1;95m",
                         CYAN_LIGHT = "\033[1;96m", WHITE_LIGHT = "\033[1;97m";
inline const std::string RESET = "\033[0m", BOLD = "\033[1m",
                         UNDERLINE = "\033[4m";
```

### src/common/recording/auto_recorder.hpp

[查看源文件](../../../src/common/recording/auto_recorder.hpp)

```cpp
#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace pure::common::recording {
  /// @brief 一个可录制主题的数据格式与 Schema 定义。
  struct ChannelDefinition {
    std::string topic;        ///< MCAP 主题名。
    std::string schema_name;  ///< Schema 名称，例如 pure_nav.NavigationState。
    std::string schema_encoding{"jsonschema"};  ///< Schema 编码。
    std::string message_encoding{"json"};       ///< 消息编码。
    std::string schema_data;                    ///< 编码后的 Schema 文本。
    bool pre_roll{true};  ///< 空闲时是否保留在开始录制前的内存缓冲中。
  };

  /// @brief 自动录包配置；所有时间阈值使用消息时间，支持确定性仿真回放。
  struct Options {
    std::filesystem::path directory;    ///< 输出目录；为空表示禁用录制。
    std::string prefix{"pure_nav"};     ///< 输出文件名前缀。
    double motion_speed_mps{0.05};      ///< 判定车辆运动的水平速度门限，m/s。
    double motion_yaw_rate_rps{0.1};    ///< 原地旋转的偏航角速度门限，rad/s。
    double start_motion_s{0.3};         ///< 超过速度门限持续多久后开始录制。
    double stationary_stop_s{10.0};     ///< 持续静止多久后自动停止录制。
    double event_hold_s{5.0};           ///< 重要事件后至少保持录制的时间。
    double pre_roll_s{2.0};             ///< 开始录制前保留的内存历史长度。
    double max_file_duration_s{600.0};  ///< 单个文件的最长时间。
    std::size_t max_file_bytes{256U * 1024U * 1024U};  ///< 单文件大小上限。
    std::size_t queue_capacity{4096};  ///< 异步写入队列容量，满时丢弃新包。
  };

  /**
   * @brief 校验录制配置的数值范围和前缀。
   * @param[in] options 待检查配置。
   * @throws std::invalid_argument
   * 前缀为空、门限非有限、停止时长非正或队列为零。
   */
  void validateOptions(const Options& options);

  /// @brief 录制器状态快照，用于界面、日志和测试检查。
  struct Status {
    bool enabled{false};
    bool recording{false};
    bool moving{false};
    std::uint64_t files{0};      ///< 已完成的 MCAP 文件数。
    std::uint64_t packets{0};    ///< 已写入的消息数。
    std::uint64_t dropped{0};    ///< 队列满或禁用时丢弃的消息数。
    std::uint64_t bytes{0};      ///< 当前文件和已完成文件累计写入量。
    std::uint64_t starts{0};     ///< 自动/手动开始次数。
    std::uint64_t stops{0};      ///< 自动/手动停止次数。
    std::uint64_t rotations{0};  ///< 达到大小或时长上限后的轮转次数。
    double last_speed_mps{0};
    double last_yaw_rate_rps{0};
    std::int64_t last_stamp_ns{0};
    std::string current_file;
    std::string last_reason;
    std::string error;
  };

  /**
   * @brief 自动触发并异步写入 MCAP 的调试录包器。
   * @note
   * - 运动超过门限并保持 start_motion_s 后开始，静止超过 stationary_stop_s
   *   且没有新事件后停止；重要事件可单独触发或延长录制；
   * - 写盘由独立工作线程完成，接口不会等待磁盘；队列满时丢弃新包并计数；
   * - 消息时间来自调用方的单调时钟纳秒，录制文件中的 log_time 会统一加上
   *   构造时的墙钟偏移，以便 Foxglove 按时间轴显示；
   * - 开始录制时先补写 pre_roll_s 内标记为 pre_roll 的主题，再写当前消息。
   */
  class AutoRecorder {
  public:
    /**
     * @brief 校验配置并启动后台写入线程。
     * @param[in] options 目录、触发门限和队列容量。
     * @throws std::invalid_argument 数值参数或前缀无效。
     */
    explicit AutoRecorder(Options options);
    /// @brief 结束录制并回收后台线程，等价于 close()。
    ~AutoRecorder();
    AutoRecorder(const AutoRecorder&) = delete;
    AutoRecorder& operator=(const AutoRecorder&) = delete;

    /**
     * @brief 注册一个主题，返回后续 submit 使用的通道标识。
     * @param[in] channel 主题、Schema 和预录属性。
     * @return 从 0 开始的通道标识。
     * @throws std::logic_error 已开始提交数据或录制。
     * @throws std::invalid_argument 主题或 Schema 缺失。
     */
    std::uint16_t addChannel(ChannelDefinition channel);
    /**
     * @brief 提交一条已编码的数据包。
     * @param[in] channel 已注册通道标识。
     * @param[in] stamp_ns 消息单调时间，ns，用于触发判断、排序和日志时间。
     * @param[in] payload 已编码的消息字节。
     * @note 未启用、已关闭、通道无效、非预录通道在空闲期或队列满时丢弃。
     */
    void submit(std::uint16_t channel, std::int64_t stamp_ns,
                std::string payload);
    /**
     * @brief 报告车辆水平速度并驱动开始/停止判断。
     * @param[in] stamp_ns 当前消息时间，ns。
     * @param[in] speed_mps 水平速度大小，m/s；非有限值按 0 处理。
     * @param[in] yaw_rate_rps 偏航角速度，rad/s；绝对值超过门限视为运动。
     */
    void reportMotion(std::int64_t stamp_ns, double speed_mps,
                      double yaw_rate_rps = 0);
    /**
     * @brief 标记一个重要事件，触发开始录制或延长事件保持时间。
     * @param[in] stamp_ns 事件时间，ns。
     */
    void markEvent(std::int64_t stamp_ns);
    /// @brief 手动开始录制；空闲时写入一个从指定时间开始的 MCAP 文件。
    void requestStart(std::int64_t stamp_ns, std::string reason);
    /// @brief 手动停止录制并完成当前文件；未录制时忽略。
    void requestStop(std::int64_t stamp_ns, std::string reason);
    /// @brief 等待此前提交的命令全部处理完成。
    void flush();
    /// @brief 停止接收新数据、处理剩余队列并完成当前文件；可重复调用。
    void close();
    /// @brief 当前是否启用输出目录。
    bool enabled() const noexcept;
    /// @brief 当前是否处于录制状态。
    bool recording() const;
    /// @brief 返回当前状态快照。
    Status status() const;
    /// @brief 返回已完成的 MCAP 文件路径。
    std::vector<std::filesystem::path> files() const;
    /// @brief 返回只读配置。
    const Options& options() const noexcept {
      return options_;
    }

  private:
    struct Impl;
    Options options_;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::common::recording
```

### src/common/recording/mcap_writer.hpp

[查看源文件](../../../src/common/recording/mcap_writer.hpp)

```cpp
#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

namespace pure::common::recording {
  /**
   * @brief 最小 MCAP 写入器，只写由 Schema、Channel 和 Message 构成的数据段。
   * @note 不写 Summary 与索引，读取方顺序扫描数据段即可得到全部消息；文件
   *       以标准 MCAP magic、Header、DataEnd、Footer 收尾，可由 Foxglove 打开。
   *       当前实现用于低依赖调试录包，不支持 Chunk 压缩、附件和元数据记录。
   */
  class McapWriter {
  public:
    /**
     * @brief 创建并初始化目标 MCAP 文件。
     * @param[in] path 输出文件路径，父目录不存在时自动创建。
     * @param[in] profile Header 中的 profile 标识，可为空。
     * @param[in] library Header 中的写入器名称。
     * @throws std::exception 目录、文件或初始字节写入失败。
     */
    McapWriter(std::filesystem::path path, std::string profile = {},
               std::string library = "pure-nav");
    /// @brief 尽力完成文件收尾；已显式 close 或收尾失败时不抛异常。
    ~McapWriter();
    McapWriter(const McapWriter&) = delete;
    McapWriter& operator=(const McapWriter&) = delete;

    /**
     * @brief 写入一个 Schema 记录，返回本文件内唯一标识。
     * @param[in] name Schema 名称，例如 foxglove.PointCloud。
     * @param[in] encoding Schema 编码，例如 jsonschema。
     * @param[in] data 编码后的 Schema 内容。
     * @return 非零 Schema 标识，供 Channel 引用。
     * @throws std::exception 文件写入失败或标识耗尽。
     */
    std::uint16_t addSchema(const std::string& name,
                            const std::string& encoding,
                            const std::string& data);
    /**
     * @brief 写入一个引用既有 Schema 的 Channel 记录。
     * @param[in] schema_id 先前 addSchema 返回的非零标识。
     * @param[in] topic 逻辑主题名称。
     * @param[in] message_encoding Message 数据编码，例如 json。
     * @param[in] metadata 可选的键值对元数据。
     * @return 非零 Channel 标识，供 writeMessage 引用。
     * @throws std::exception 参数无效或文件写入失败。
     */
    std::uint16_t addChannel(
        std::uint16_t schema_id, const std::string& topic,
        const std::string& message_encoding,
        const std::vector<std::pair<std::string, std::string>>& metadata = {});
    /**
     * @brief 追加一条消息，日志时间与发布时间取同一值。
     * @param[in] channel_id 先前 addChannel 返回的标识。
     * @param[in] sequence 该通路的会话内序号，由调用方维护。
     * @param[in] log_time_ns 消息时间，纳秒。
     * @param[in] data 已编码的消息字节。
     * @throws std::exception 通道无效、文件已关闭或写入失败。
     */
    void writeMessage(std::uint16_t channel_id, std::uint32_t sequence,
                      std::uint64_t log_time_ns, const std::string& data);
    /**
     * @brief 写入 DataEnd 与 Footer 并关闭文件，可重复调用。
     * @throws std::exception 收尾写入或关闭失败；失败状态会保留供查询。
     */
    void close();
    /// @brief 文件是否仍可写入；close 后为 false。
    bool isOpen() const noexcept {
      return open_;
    }
    /// @brief 已成功写入文件的字节数，用于轮转判断。
    std::uint64_t bytesWritten() const noexcept {
      return bytes_;
    }
    /// @brief 输出文件路径。
    const std::filesystem::path& path() const noexcept {
      return path_;
    }

  private:
    void writeRaw(const void* data, std::size_t size, bool update_crc);
    void writeRecord(std::uint8_t opcode, const std::string& body,
                     bool update_crc = true);
    std::filesystem::path path_;
    std::ofstream out_;
    std::uint32_t crc_{0xFFFFFFFFU};
    std::uint64_t bytes_{0};
    std::uint16_t next_schema_{1};
    std::uint16_t next_channel_{1};
    bool open_{false};
  };
}  // namespace pure::common::recording
```

### src/common/geometry/frame_transforms.hpp

[查看源文件](../../../src/common/geometry/frame_transforms.hpp)

```cpp
#pragma once
#include <Eigen/Geometry>
#include <map>
#include <shared_mutex>
#include <string>

namespace pure::common {
// Thread-safe tree of rigid transforms. Each child has one parent; a stored
// parent_from_child maps coordinates from the child frame into the parent.
// Frame names and this utility are independent of navigation/core message types.
class FrameTransforms {
public:
  using Transform = Eigen::Isometry3d;
  void setTransform(const std::string& parent, const std::string& child,
                    const Transform& parent_from_child);
  Transform lookup(const std::string& target, const std::string& source) const;
  bool canTransform(const std::string& target, const std::string& source) const;
  Eigen::Vector3d transformPoint(const std::string& target, const std::string& source,
                                 const Eigen::Vector3d& point) const;
  Eigen::Vector3d transformVector(const std::string& target, const std::string& source,
                                  const Eigen::Vector3d& vector) const;
  Transform transformPose(const std::string& target, const std::string& source,
                          const Transform& source_from_object) const;
private:
  struct Edge { std::string parent; Transform parent_from_child; };
  static void validateFrame(const std::string& frame);
  static void validateTransform(const Transform& transform);
  mutable std::shared_mutex mutex_;
  std::map<std::string, Edge> parents_;
};
} // namespace pure::common
```

### src/common/ring_buffer/ring_buffer.hpp

[查看源文件](../../../src/common/ring_buffer/ring_buffer.hpp)

```cpp
#pragma once

#include <cstddef>
#include <type_traits>
#include <vector>

namespace pure::common {
namespace detail {

// 按元素计数的字节存储；不在共享内存中放置此对象。
class RingBufferStorage {
public:
    RingBufferStorage(std::size_t capacity, std::size_t element_size);
    RingBufferStorage(const RingBufferStorage&) = default;
    RingBufferStorage& operator=(const RingBufferStorage&) = default;
    RingBufferStorage(RingBufferStorage&& other) noexcept;
    RingBufferStorage& operator=(RingBufferStorage&& other) noexcept;
    ~RingBufferStorage() = default;

    std::size_t write(const void* data, std::size_t count);
    std::size_t read(void* destination, std::size_t count);
    std::size_t capacity() const noexcept;
    std::size_t occupied() const noexcept;
    std::size_t free() const noexcept;
    void clear() noexcept;

private:
    std::vector<unsigned char> buffer_;
    std::size_t capacity_;
    std::size_t element_size_;
    std::size_t read_pos_ = 0;
    std::size_t write_pos_ = 0;
    std::size_t occupied_ = 0;
};

} // namespace detail

// 固定容量 FIFO，构造后读写不分配内存。容量、返回值均以 T 的元素个数计。
// 满时只写入剩余空间，不覆盖旧数据；空时返回 0。
// 非线程安全：跨线程访问（包括查询）需要调用方统一加锁。
// 非 IPC 对象：自身存储位于进程堆上，不能直接放入 mmap 使用。
template <typename T>
class RingBuffer {
    static_assert(std::is_trivially_copyable<T>::value,
                  "RingBuffer<T> requires trivially copyable elements");
    static_assert(!std::is_const<T>::value && !std::is_volatile<T>::value,
                  "RingBuffer<T> requires an unqualified element type");

public:
    // capacity 必须大于 0；无效容量或空指针参数会抛出标准异常。
    explicit RingBuffer(std::size_t capacity) : storage_(capacity, sizeof(T)) {}

    // 值语义：拷贝后独立持有数据；移动后源对象容量为 0，可查询、清空、赋值。
    std::size_t write(const T* data, std::size_t count) {
        return storage_.write(data, count);
    }
    std::size_t read(T* destination, std::size_t count) {
        return storage_.read(destination, count);
    }
    std::size_t capacity() const noexcept { return storage_.capacity(); }
    std::size_t getOccupied() const noexcept { return storage_.occupied(); }
    std::size_t getFree() const noexcept { return storage_.free(); }
    void clear() noexcept { storage_.clear(); }

private:
    detail::RingBufferStorage storage_;
};

} // namespace pure::common

// 兼容原有 ringbuffer<T> 名称。
template <typename T>
using ringbuffer = pure::common::RingBuffer<T>;
```

### src/common/ring_buffer/shared_ring_buffer.hpp

[查看源文件](../../../src/common/ring_buffer/shared_ring_buffer.hpp)

```cpp
#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>

namespace pure::common {

  /// @brief 跨进程自旋暂停；无对应指令的平台退化为线程让出。
  inline void sharedRingSpinPause() noexcept {
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    __asm__ __volatile__("yield");
#else
    std::this_thread::yield();
#endif
  }

  /// @brief POSIX 共享内存广播环（v2，逐槽 seqlock）；每个连接维护独立读取
  /// 游标，满时覆盖最旧样本。消息提交在进程间无需系统调用（v1 的 flock
  /// 每条消息需要两次系统调用），写入与读取之间用逐槽序号保证读者永远
  /// 看不到半条消息，也永远不会把"尚未发布的新槽位"误读成旧内容。
  ///
  /// 布局（v2）：
  ///   [0..31]   magic / version(2) / elementSize / capacity
  ///   [32..39]  write_index：单调递增的写入认领序号（原子）
  ///   [40..]    seq[capacity]：逐槽序号（原子）
  ///             奇数 = 写入中；偶数 2*(claim+1) = 认领序号 claim 的消息已发布
  ///   [对齐后]  capacity 个消息槽
  ///
  /// 多写者可并发发布，读者按认领顺序消费、每连接独立游标、慢消费者
  /// 跳过被覆盖的消息并报告 missed、排他创建拒绝同名对象、连接校验布局。
  ///
  /// 崩溃语义：写者在"认领槽位后、发布前"崩溃会留下一个空洞（奇数序号或
  /// 旧序号槽），读者轮询超时后跳过该槽，其他槽不受影响——与 v1 的
  /// "异常中断的消息写入不保证可恢复，应废弃该会话"一致，但不再阻塞整环。
  ///
  /// 原子性前提：std::atomic<uint64_t> 在共享内存映射上无锁可用（x86-64 /
  /// aarch64 均满足，锁自由类型无构造副作用）；mmap 基址页对齐保证原子对齐。
  template <typename T>
  class SharedRingBuffer {
    static_assert(std::is_trivially_copyable_v<T>
                  && std::is_standard_layout_v<T>);
    static_assert(sizeof(std::uint64_t) == 8, "uint64_t must be 8 bytes");
    // 共享内存里按 std::atomic 使用：锁自由类型的原子没有构造副作用，
    // mmap 基址页对齐保证原子对齐；x86-64 / aarch64 均满足。
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
                  "lock-free 64-bit atomics required");

    static constexpr std::uint64_t kMagic = 0x5055524552494e47ULL;
    static constexpr std::uint64_t kVersion = 2;
    static constexpr std::size_t kWriteIndexOffset = 32;
    static constexpr std::size_t kSeqOffset = 40;
    // 读者跨轮询累计等待时间，写者在槽位冲突时有界重试。
    static constexpr std::chrono::milliseconds kReaderWaitBudget{2000};
    static constexpr std::chrono::milliseconds kWriterWaitBudget{1000};

  public:
    /// @brief 创建专属环或连接已有环；所有者析构时解除名称，不影响已连接映射。
    /// @param name 以 / 开头且不含其他 / 的名称。
    /// @param capacity 固定消息槽数，创建与连接双方必须一致。
    /// @param create true 使用排他创建；同名存量环不会被重置。
    /// @throws std::exception 名称、容量、消息布局不合法或系统调用失败。
    SharedRingBuffer(std::string name, std::size_t capacity, bool create)
        : name_(std::move(name)), owner_(create) {
      if (name_.size() < 2 || name_[0] != '/'
          || name_.find('/', 1) != std::string::npos || name_.size() > 240
          || capacity == 0
          || capacity > (std::numeric_limits<std::size_t>::max() - kSeqOffset
                         - (alignof(T) - 1))
                            / (sizeof(T) + sizeof(std::uint64_t))) {
        throw std::invalid_argument("invalid shared ring name or capacity");
      }
      const std::size_t slots_begin = slotsBegin(capacity);
      slot_offset_ = (slots_begin + alignof(T) - 1) & ~(alignof(T) - 1);
      bytes_ = slot_offset_ + capacity * sizeof(T);
      if (bytes_
          > static_cast<std::uintmax_t>(std::numeric_limits<off_t>::max())) {
        throw std::invalid_argument("shared ring size overflows off_t");
      }
      fd_ = ::shm_open(name_.c_str(),
                       O_RDWR | O_CLOEXEC | (create ? O_CREAT | O_EXCL : 0),
                       0600);
      if (fd_ < 0) {
        throw std::system_error(errno, std::generic_category(),
                                "shm_open " + name_);
      }
      try {
        if (create && ::ftruncate(fd_, static_cast<off_t>(bytes_)) != 0) {
          throw std::system_error(errno, std::generic_category(), "ftruncate");
        }
        struct stat status{};
        if (::fstat(fd_, &status) != 0
            || status.st_size != static_cast<off_t>(bytes_)) {
          throw std::runtime_error("shared ring size mismatch or not ready");
        }
        mapping_ = ::mmap(nullptr, bytes_, PROT_READ | PROT_WRITE, MAP_SHARED,
                          fd_, 0);
        if (mapping_ == MAP_FAILED) {
          throw std::system_error(errno, std::generic_category(), "mmap");
        }
        if (create) {
          // 排他创建的映射由内核清零（ftruncate 新页），显式写入固定头。
          writeFixed(kMagic, kVersion, sizeof(T), capacity);
        } else {
          std::uint64_t magic = 0, version = 0, element = 0, cap = 0;
          readFixed(magic, version, element, cap);
          if (magic != kMagic || version != kVersion || element != sizeof(T)
              || cap != capacity) {
            throw std::runtime_error(
                "shared ring ABI mismatch: wrong version, element size or "
                "capacity");
          }
        }
        capacity_ = capacity;
        const auto written = loadWriteIndex();
        cursor_ = written > capacity ? written - capacity : 0;
        next_expected_ = cursor_;
      } catch (...) {
        close();
        throw;
      }
    }
    /// @brief 释放映射；所有者解除名称，异常退出残留需由运维清理。
    ~SharedRingBuffer() {
      close();
    }
    SharedRingBuffer(const SharedRingBuffer&) = delete;
    SharedRingBuffer& operator=(const SharedRingBuffer&) = delete;

    /// @brief 发布固定大小样本，覆盖最旧槽；同一连接串行化。
    /// @throws std::runtime_error 槽持续占用超时，需检查写者并重建会话。
    /// @param value 不包含进程私有指针的消息。
    void write(const T& value) {
      std::lock_guard<std::mutex> local(mutex_);
      // 认领写入序号：不同槽的写者可独立完成。
      const std::uint64_t claim = writeIndexPtr()->fetch_add(
          1, std::memory_order_relaxed);
      writeAt(claim, &value);
    }
    /// @brief 轮询下一条已发布样本，不等待其他连接完成写入。
    /// @param value 仅成功时更新的进程内对象。
    /// @param missed 成功时返回自上次成功读取后跳过的数量，失败时置零。
    /// @return 空环、尚未发布或复制期间被覆盖时返回 false，可再次轮询。
    bool read(T& value, std::uint64_t* missed = nullptr) {
      std::lock_guard<std::mutex> local(mutex_);
      if (missed) {
        *missed = 0;
      }
      const auto written = loadWriteIndex();
      const auto oldest = written > capacity_ ? written - capacity_ : 0;
      if (cursor_ < oldest) {
        cursor_ = oldest;
        waiting_ = false;
      }
      if (cursor_ >= written) {
        return false;
      }
      const auto index = cursor_ % capacity_;
      auto* seq = sequencePtr() + index;
      const auto expected = 2 * (cursor_ + 1);
      const auto before = seq->load(std::memory_order_acquire);
      if (before != expected) {
        // 未发布不阻塞串口或 UI。只有同一槽持续无进展才跳过空洞。
        const auto now = std::chrono::steady_clock::now();
        if (!waiting_ || before != last_seen_) {
          waiting_ = true;
          last_seen_ = before;
          deadline_ = now + kReaderWaitBudget;
        } else if (now >= deadline_) {
          ++cursor_;
          waiting_ = false;
        }
        return false;
      }
      waiting_ = false;
      // 串口复用上次发送的对象，校验失败时不能让半条消息改变发送长度。
      std::array<unsigned char, sizeof(T)> snapshot;
      copyPayload<false>(index, snapshot.data());
      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq->load(std::memory_order_relaxed) != expected) {
        return false;
      }
      std::memcpy(&value, snapshot.data(), sizeof(T));
      if (missed) {
        *missed = cursor_ - next_expected_;
      }
      next_expected_ = ++cursor_;
      return true;
    }
    /// @brief 返回命名共享内存名称。
    const std::string& name() const noexcept {
      return name_;
    }

  private:
    static std::size_t slotsBegin(std::size_t capacity) {
      return kSeqOffset + capacity * sizeof(std::uint64_t);
    }
    std::atomic<std::uint64_t>* writeIndexPtr() const noexcept {
      return reinterpret_cast<std::atomic<std::uint64_t>*>(
          static_cast<unsigned char*>(mapping_) + kWriteIndexOffset);
    }
    std::atomic<std::uint64_t>* sequencePtr() const noexcept {
      return reinterpret_cast<std::atomic<std::uint64_t>*>(
          static_cast<unsigned char*>(mapping_) + kSeqOffset);
    }
    void* slotPtr(std::size_t index) const noexcept {
      return static_cast<unsigned char*>(mapping_) + slot_offset_
           + index * sizeof(T);
    }
    std::uint64_t loadWriteIndex() const noexcept {
      return writeIndexPtr()->load(std::memory_order_acquire);
    }
    void writeFixed(std::uint64_t magic, std::uint64_t version,
                    std::uint64_t element, std::uint64_t capacity) const {
      auto* header = static_cast<std::uint64_t*>(mapping_);
      header[1] = version;
      header[2] = element;
      header[3] = capacity;
      // 最后发布魔数，避免连接方在初始化窗口读到部分头部。
      __atomic_store_n(header, magic, __ATOMIC_RELEASE);
    }
    void readFixed(std::uint64_t& magic, std::uint64_t& version,
                   std::uint64_t& element, std::uint64_t& capacity) const {
      auto* header = static_cast<std::uint64_t*>(mapping_);
      magic = __atomic_load_n(header, __ATOMIC_ACQUIRE);
      if (!magic) {
        throw std::runtime_error("shared ring size mismatch or not ready");
      }
      version = header[1];
      element = header[2];
      capacity = header[3];
    }
    // 读写可能重叠，普通 memcpy 即使事后校验序号也会产生数据竞争。
    // 共享端按自然对齐的字访问；非整字长度的消息用字节保持原布局。
    template <bool Write, typename Byte>
    void copyPayload(std::size_t index, Byte* local) {
      using Word =
          std::conditional_t<sizeof(T) % 8 == 0, std::uint64_t, unsigned char>;
      auto* shared = static_cast<Word*>(slotPtr(index));
      for (std::size_t i = 0; i < sizeof(T) / sizeof(Word); ++i) {
        Word word;
        if constexpr (Write) {
          std::memcpy(&word, local + i * sizeof(Word), sizeof(Word));
          __atomic_store_n(shared + i, word, __ATOMIC_RELAXED);
        } else {
          word = __atomic_load_n(shared + i, __ATOMIC_RELAXED);
          std::memcpy(local + i * sizeof(Word), &word, sizeof(Word));
        }
      }
    }
    void writeAt(std::uint64_t claim, const T* value) {
      const auto index = claim % capacity_;
      auto* seq = sequencePtr() + index;
      int spins = 0;
      const auto deadline = std::chrono::steady_clock::now()
                          + kWriterWaitBudget;
      for (;;) {
        auto before = seq->load(std::memory_order_acquire);
        // 认领后被抢占的写者可能已落后整圈，不能覆盖更新的发布。
        if (before >= 2 * (claim + 1)) {
          return;
        }
        if ((before & 1) != 0) {
          // 不能抢占仍可能恢复的写者，也不能在所有槽损坏时无限认领。
          if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("shared ring writer timeout");
          }
          ++spins;
          if ((spins & 0x3FF) == 0) {
            std::this_thread::yield();
          } else {
            sharedRingSpinPause();
          }
          continue;
        }
        // 用 CAS 原子抢占写权限：回绕到同一槽的多个写者只有一个能成功。
        if (seq->compare_exchange_weak(before, 2 * claim + 1,
                                       std::memory_order_acq_rel,
                                       std::memory_order_acquire)) {
          break;
        }
      }
      // 与读侧 acquire 栅栏配对，读到新数据时也必须能看到写入中标记。
      std::atomic_thread_fence(std::memory_order_release);
      copyPayload<true>(index, reinterpret_cast<const unsigned char*>(value));
      seq->store(2 * (claim + 1), std::memory_order_release);
    }
    void close() noexcept {
      if (mapping_ != MAP_FAILED) {
        ::munmap(mapping_, bytes_);
      }
      if (fd_ >= 0) {
        ::close(fd_);
      }
      if (owner_) {
        ::shm_unlink(name_.c_str());
      }
      mapping_ = MAP_FAILED;
      fd_ = -1;
    }
    std::string name_;
    bool owner_;
    int fd_{-1};
    void* mapping_{MAP_FAILED};
    std::size_t bytes_{0}, capacity_{0}, slot_offset_{0};
    std::uint64_t cursor_{0};
    // 仅成功交付才推进，确保轮询返回 false 时不丢失缺口计数。
    std::uint64_t next_expected_{0};
    bool waiting_{false};
    std::uint64_t last_seen_{0};
    std::chrono::steady_clock::time_point deadline_{};
    std::mutex mutex_;
  };
}  // namespace pure::common
```

### src/common/common_libs/include/filters.hpp

[查看源文件](../../../src/common/common_libs/include/filters.hpp)

```cpp
#pragma once

#include <cstddef>
#include <deque>
#include <vector>

// ============================================================================
// filters —— 通用数字滤波器
//
// 使用约定：
//   1. 所有滤波器都继承抽象基类 Filter<T>，对外接口统一为：
//        - update(v)   在线逐点滤波：喂入一个新样本，返回当前滤波输出
//        - apply(data) 离线批量滤波：先 reset()，再对 data 逐点 update()，
//                      返回与输入等长的滤波结果
//        - reset()     清空历史状态，回到未初始化状态
//   2. 类模板的**声明**放在本头文件，**实现**放在 src/filters.cpp，并在该文件
//      末尾对 float / double 做显式实例化（explicit instantiation）。因此本库
//      默认只支持 float 与 double；若要支持其它标量类型（如 int、long double），
//      在 filters.cpp 的显式实例化列表补一行即可。
//   3. 构造函数参数非法（窗口长度为 0、系数越界等）时抛 std::invalid_argument。
// ============================================================================

namespace pure {
namespace common {

// ----------------------------------------------------------------------------
// Filter：滤波器抽象基类
// ----------------------------------------------------------------------------
template <typename T>
class Filter {
public:
    virtual ~Filter() = default;

    // 在线滤波：喂入一个新样本 value，返回当前滤波输出
    virtual T update(T value) = 0;

    // 离线滤波：先 reset()，再逐点 update()，返回与输入等长的结果
    virtual std::vector<T> apply(const std::vector<T>& data) = 0;

    // 清空内部状态
    virtual void reset() = 0;
};

// ----------------------------------------------------------------------------
// SlidingWindowFilter：滑动窗口均值滤波（滑动平均 / moving average）
//
// 维护一个长度为 window_size 的 FIFO 窗口，输出为窗口内样本的算术平均。
// 窗口未填满时（启动阶段）对已有样本求平均，因此第一个样本会原样输出。
// ----------------------------------------------------------------------------
template <typename T>
class SlidingWindowFilter : public Filter<T> {
public:
    explicit SlidingWindowFilter(std::size_t window_size);

    T update(T value) override;
    std::vector<T> apply(const std::vector<T>& data) override;
    void reset() override;

    std::size_t window_size() const { return window_size_; }
    std::size_t size() const { return window_.size(); }
    T sum() const { return sum_; }

private:
    std::size_t window_size_; // 窗口容量
    std::deque<T> window_;    // 当前窗口内的样本，front 为最旧样本
    T sum_;                   // 当前窗口内样本之和（增量维护）
};

// 语义别名：滑动窗口均值滤波 == 滑动平均滤波
template <typename T>
using MovingAverageFilter = SlidingWindowFilter<T>;

// ----------------------------------------------------------------------------
// MedianFilter：滑动窗口中值滤波
//
// 输出为窗口内样本的中位数：样本数为奇数取中间值，为偶数取中间两个值的平均。
// 与均值滤波相比，中值滤波对脉冲噪声（野值）不敏感，代价是需要排序。
// ----------------------------------------------------------------------------
template <typename T>
class MedianFilter : public Filter<T> {
public:
    explicit MedianFilter(std::size_t window_size);

    T update(T value) override;
    std::vector<T> apply(const std::vector<T>& data) override;
    void reset() override;

    std::size_t window_size() const { return window_size_; }
    std::size_t size() const { return window_.size(); }

private:
    std::size_t window_size_; // 窗口容量
    std::deque<T> window_;    // 当前窗口内的样本，front 为最旧样本
};

// ----------------------------------------------------------------------------
// FirstOrderLowPassFilter：一阶低通滤波（指数加权移动平均 EMA）
//
//   y[k] = alpha * x[k] + (1 - alpha) * y[k-1]，alpha ∈ (0, 1]
//
// 第一个样本直接作为初值（y[0] = x[0]）。alpha 越小输出越平滑、滞后越大；
// alpha = 1 时退化为直通（不做任何滤波）。
// ----------------------------------------------------------------------------
template <typename T>
class FirstOrderLowPassFilter : public Filter<T> {
public:
    explicit FirstOrderLowPassFilter(T alpha);

    T update(T value) override;
    std::vector<T> apply(const std::vector<T>& data) override;
    void reset() override;

    T alpha() const { return alpha_; }
    T value() const { return value_; }
    bool initialized() const { return initialized_; }

private:
    T alpha_;         // 滤波系数，越大越信任新样本
    T value_;         // 上一次的滤波输出
    bool initialized_; // 是否已经吃过第一个样本
};

// ----------------------------------------------------------------------------
// KalmanFilter1D：一维卡尔曼滤波（常值状态 + 随机游走过程模型）
//
// 状态 x 为待估计标量（例如某个传感器读数），过程噪声 q、观测噪声 r：
//   预测：p = p + q
//   更新：K = p / (p + r);  x = x + K * (z - x);  p = (1 - K) * p
//
// q 越大越信任观测（跟随快、抖动大），r 越大越信任模型（平滑强、滞后大）。
// 注意：本实现不做"首样本直接初始化"，构造后的 estimate 即为初值，符合标准
// 卡尔曼滤波语义；如需快速收敛可把 initial_error 设得相对 r 大一些。
// ----------------------------------------------------------------------------
template <typename T>
class KalmanFilter1D : public Filter<T> {
public:
    KalmanFilter1D(T process_noise, T measurement_noise, T initial_estimate = T(), T initial_error = T(1));

    T update(T value) override;
    std::vector<T> apply(const std::vector<T>& data) override;
    void reset() override;

    T estimate() const { return estimate_; }
    T error_covariance() const { return error_covariance_; }
    T process_noise() const { return process_noise_; }
    T measurement_noise() const { return measurement_noise_; }

private:
    T process_noise_;        // 过程噪声方差 q
    T measurement_noise_;    // 观测噪声方差 r
    T estimate_;             // 状态估计 x
    T error_covariance_;     // 估计误差协方差 p
    T initial_estimate_;     // reset() 时恢复的初值
    T initial_error_;        // reset() 时恢复的初始协方差
};

} // namespace common
} // namespace pure
```

### src/common/bspline/include/bspline_optimizer/bspline_optimizer.hpp

[查看源文件](../../../src/common/bspline/include/bspline_optimizer/bspline_optimizer.hpp)

```cpp
#pragma once

#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <unsupported/Eigen/Splines>

namespace bspline_optimizer {

  /**
   * @brief B-spline 轨迹优化的不可变配置。
   *
   * @note  默认值已调校: fit() 生成精确插值样条,
   *        optimize() 做几何优化 (平滑 + 距离保持) + ESDF 梯度避障
   *        与控制点避障投射。
   */
  struct BSplineConfig {
    int degree{7};  // 阶数, 与 Eigen Spline 类型固定匹配

    // ── 优化权重 ──
    double smoothness_weight{0.1};  // 低: 不主导插值精度
    double distance_weight{1.0};    // 距原始航点偏差代价权重 (相对平滑项)
    double esdf_weight{100.0};  // ESDF distance field obstacle-avoidance weight

    // ── 调校参数 ──
    int max_iterations{200};             // 梯度下降最大迭代次数
    bool enable_gradient_descent{true};  // 默认开启几何优化
    bool enable_esdf{true};  // enable ESDF distance-field gradient optimization
    double esdf_safe_distance{
        0.3};  // ESDF safe distance (m, min dist from path to obstacle)
    double corridor_halfwidth{2.5};  // 可移动走廊半宽度 (格元)
    int max_control_points{200};     // 默认使用全部插值控制点
  };

  /**
   * @brief fit() 构造、optimize() 修改的内部状态。
   */
  struct BSplineState {
    /** 控制点 (2 × M): 第 i 列存储 (x_i, y_i)。 */
    Eigen::Matrix2Xd control_points{};

    /** 节点向量 (长度 = M + 阶数 + 1)。必须为 RowVectorXd 类型。 */
    Eigen::RowVectorXd knots{};

    /** 每个原始路径点的 chord-length 参数, 值域 [0, 1]。 */
    Eigen::VectorXd parameters{};

    /** 优化前的初始控制点位置 (用于梯度下降时的走廊约束)。 */
    std::vector<double> initial_params{};

    /** chord-length 参数化得到的总弧长 (单位: 格元)。 */
    double total_arc_length{};

    /** 原始路径点 (地图坐标), 用于距离代价。 */
    std::vector<Eigen::Vector2d> original_points{};

    /** 拟合时实际使用的阶数 (对短路径会自动降低)。 */
    int effective_degree{};

    /** @brief 可选的代价地图网格, 用于障碍物避让 (cost ≥ 253 = 障碍物)。
     *  指针非拥有 — 调用者必须保持其生命周期。nullptr = 不检查障碍物。 */
    const unsigned char* costmap_data{nullptr};
    int costmap_w{};
    int costmap_h{};

    /** @brief ESDF distance field (rog_map_layer::EsdfMap), for continuous
     *  obstacle-avoidance gradients. Pointer not owned. nullptr = no ESDF. */
    const float* esdf_distance{nullptr};
    const float* esdf_gradient_x{nullptr};
    const float* esdf_gradient_y{nullptr};
    int esdf_w{};
    int esdf_h{};
    double esdf_resolution{0.05};
    double esdf_origin_x{};
    double esdf_origin_y{};
    double esdf_max_distance{2.0};
  };

  /**
   * @brief optimize() 的输出, 包含平滑路径和各项指标。
   */
  struct BSplineResult {
    std::vector<std::pair<double, double>> smoothed_path{};
    std::vector<double> curvature_profile{};
    std::vector<std::pair<double, double>> control_points_xy{};
    double total_curvature_energy{};
    int iterations{};
    double cost_initial{};
    double cost_final{};
    bool converged{};
  };

  /**
   * @class BSplineOptimizer
   * @brief B-spline 拟合, 支持可选的梯度下降优化。
   *
   * ## 默认算法 (几何平滑 + ESDF 梯度避障 + 控制点投射)
   *
   * ```
   *   输入: JPS 航点 (N 个)
   *        │
   *        ▼
   *   SplineFitting::Interpolate  ──→  精确穿过所有航点的密集 B-spline
   *        │
   *        ▼ (提取 N 个控制点)
   *   BSplineState::control_points
   *        │
   *        ▼ (可选梯度下降: 平滑/距离/ESDF → 控制点螺旋投射)
   *   rebuildSpline() → sample(N_out) → BSplineResult
   * ```
   *
   * ## 代价函数 (仅在启用梯度下降时)
   *   J(P) = w_s·∫‖C''‖² du + w_d·Σ‖C(τᵢ)–qᵢ‖²
   *        + w_e·Σ [max(0, d_safe - d_esdf(pᵢ))]²
   *
   * @see docs/DESIGN.md 查看完整设计原理。
   */
  class BSplineOptimizer {
  public:
    explicit BSplineOptimizer(const BSplineConfig& config = BSplineConfig{});

    /**
     * @brief 通过 SplineFitting::Interpolate 将 7 阶 B-spline 拟合到 JPS 航点。
     *
     * 所有航点被精确插值 (控制点数 = N)。不做降采样 —
     * 调用 optimize() 进行几何优化与采样。
     *
     * @param path  地图坐标下的 JPS 航点 (≥8 个方可使用完整 B-spline)。
     * @return 拟合成功返回 true。
     */
    [[nodiscard]] bool fit(const std::vector<std::pair<double, double>>& path);

    /**
     * @brief 对样条进行几何优化, 并对内部控制点做避障投射后采样输出。
     *
     * 启用梯度下降时先用代价函数 (平滑 + 距离 + ESDF) 优化内部控制点位置,
     * 然后对落在障碍物格元内的控制点做螺旋搜索投射 (若注入代价地图),
     * 最后重建样条并采样, 返回包含曲率曲线和统计信息的 BSplineResult。
     *
     * @param num_samples  输出航点数量。
     * @return 优化结果。
     */
    [[nodiscard]] BSplineResult optimize(int num_samples = 200);

    /** @brief 在 N 个均匀参数 u ∈ [0,1] 处采样当前样条。 */
    [[nodiscard]] std::vector<std::pair<double, double>> sample(int N) const;

    /** @brief 计算参数 u ∈ [0, 1] 处的曲率 κ。 */
    [[nodiscard]] double curvatureAt(double u) const;

    /** @brief fit() 是否成功。 */
    [[nodiscard]] bool isFitted() const {
      return fitted_;
    }

    /** @brief 访问内部状态 (只读 / 可变)。 */
    [[nodiscard]] const BSplineState& state() const {
      return state_;
    }
    [[nodiscard]] BSplineState& state() {
      return state_;
    }
    [[nodiscard]] const BSplineConfig& config() const {
      return config_;
    }

    /** @brief 计算积分曲率能量 ∫₀¹ ‖C''(u)‖² du (数值求积)。 */
    [[nodiscard]] double computeCurvatureEnergy() const;

  private:
    BSplineConfig config_{};
    BSplineState state_{};
    bool fitted_{false};

    using Spline2D = Eigen::Spline<double, 2, 7>;

    void rebuildSpline();

    std::unique_ptr<Spline2D> spline_{};
  };

}  // namespace bspline_optimizer
```

### src/common/bspline/include/bspline_optimizer/basis_cache.hpp

[查看源文件](../../../src/common/bspline/include/bspline_optimizer/basis_cache.hpp)

```cpp
#pragma once

#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <unsupported/Eigen/Splines>

#include "bspline_optimizer/detail/cost_cache.hpp"
namespace bspline_optimizer::detail {

  struct BasiscacheConfig {
    int kSplineDegree{7};
  };

  class BasisCache {
  public:
    explicit BasisCache(const BasiscacheConfig& config = BasiscacheConfig{});
    void rowFromBasis(const std::vector<double>& b, int M, BandRow& row);

    CostCache buildCostCache(const Eigen::RowVectorXd& knots, int M,
                             const std::vector<Eigen::Vector2d>& orig_points,
                             const Eigen::VectorXd& orig_params);

    double bandedDot(const BandRow& row, const Eigen::MatrixXd& ctrl, int dim);

    void fillCtrl(const std::vector<double>& params, double first_x,
                  double first_y, double last_x, double last_y, int M,
                  Eigen::MatrixXd& ctrl);

  private:
    BasiscacheConfig config_{};
    int findSpan(double u, const Eigen::RowVectorXd& knots, int n, int p);
    void basisDerivsAt(double u, const Eigen::RowVectorXd& knots, int p, int M,
                       std::vector<double>& N, std::vector<double>& N1,
                       std::vector<double>& N2);
  };
  inline BasisCache::BasisCache(const BasiscacheConfig& config)
      : config_(config) {

        };
}  // namespace bspline_optimizer::detail
```

### src/app/app_common/process_supervisor.hpp

[查看源文件](../../../src/app/app_common/process_supervisor.hpp)

```cpp
#pragma once

#include <sys/types.h>

#include <filesystem>
#include <string>
#include <vector>

namespace pure::app {

  /// @brief 一个常驻子进程的启动参数与进程组标识。
  struct Process {
    std::string name;               ///< 日志和配置中的进程名称。
    std::vector<std::string> args;  ///< 可执行文件及参数，不经 shell 展开。
    pid_t pid{-1};                  ///< 进程组首进程编号，未启动时为 -1。
  };

  /// @brief 在启动前校验所有启用进程，解析可执行文件和配置的绝对路径。
  /// @param path 总进程配置文件。
  std::vector<Process> loadProcesses(const std::filesystem::path& path);

  /// @brief 启动独立进程组，记录其首进程编号。
  /// @param process 已校验的启动参数。
  void startProcess(Process& process);

  /// @brief 非阻塞检查常驻进程是否退出，发现退出或回收错误时返回 true。
  /// @param processes 当前进程组列表。
  bool processExited(const std::vector<Process>& processes);

  /// @brief 逆序请求退出，超时强制结束并回收进程组，允许重复调用。
  /// @param processes 退出后将已启动条目的 pid 重置为 -1。
  void stopProcesses(std::vector<Process>& processes);

}  // namespace pure::app
```

### src/app/app_common/driver_config.hpp

[查看源文件](../../../src/app/app_common/driver_config.hpp)

```cpp
#pragma once

#include <filesystem>
#include <set>

#include "config/yaml.hpp"
#include "hik_driver/hik_driver.hpp"
#include "livox_driver/livox_types.hpp"
#include "serial_driver.hpp"

namespace pure::app {
  /// @brief 驱动进程选择的设备模块与各自配置。
  struct DriverConfig {
    bool use_livox{false};        ///< 启用激光雷达驱动。
    bool use_serial{false};       ///< 启用串口底盘驱动。
    bool use_hik{false};          ///< 启用海康工业相机。
    driver::LivoxConfig livox;    ///< 激光雷达模块配置。
    driver::SerialConfig serial;  ///< 串口模块配置。
    driver::HikConfig hik;        ///< 相机模块配置。
  };

  /// @brief 校验模块列表并加载各模块自己的内部参数。
  /// @param path 驱动进程配置文件。
  inline DriverConfig loadDriverConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root, {"version", "modules"}, "driver process");
    cfg::version(root);
    const auto modules = root["modules"];
    if (!modules.IsSequence() || modules.size() == 0) {
      throw std::invalid_argument("driver.modules must be a nonempty sequence");
    }
    DriverConfig result;
    std::set<std::string> selected;
    for (const auto& module : modules) {
      const auto name = module.as<std::string>();
      if (!selected.insert(name).second) {
        throw std::invalid_argument("duplicate driver module: " + name);
      }
      if (name == "livox") {
        result.use_livox = true;
        result.livox = driver::loadLivoxConfig();
      } else if (name == "serial") {
        result.use_serial = true;
        result.serial = driver::loadSerialConfig();
      } else if (name == "hik") {
        result.use_hik = true;
        result.hik = driver::loadHikConfig();
      } else {
        throw std::invalid_argument("unknown driver module: " + name);
      }
    }
    return result;
  }
}  // namespace pure::app
```

### src/app/app_common/bounded_queue.hpp

[查看源文件](../../../src/app/app_common/bounded_queue.hpp)

```cpp
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace pure::app {

  /// @brief 有界先进先出队列，满时背压输入，关闭后排空已接收数据。
  /// @tparam T 能够移动赋值的数据类型。
  template <class T>
  class BoundedQueue {
  public:
    /// @brief 设置容量；容量不能为零。
    /// @param capacity 队列允许同时保存的数据个数。
    explicit BoundedQueue(std::size_t capacity) : capacity_(capacity) {
      if (capacity == 0) {
        throw std::invalid_argument("queue capacity must be positive");
      }
    }

    /// @brief 等待空位后入队；取消或关闭时返回 false。
    /// @param value 交给消费者的数据。
    /// @param stop 整组工作线程的停止标志。
    /// @param cancelled 协调线程检查外部信号的回调。
    bool push(T value, const std::atomic<bool>& stop,
              const std::function<bool()>& cancelled) {
      std::unique_lock<std::mutex> lock(mutex_);
      while (!closed_ && !stop && !cancelled() && items_.size() == capacity_) {
        condition_.wait_for(lock, kStopPollInterval);
      }

      if (closed_ || stop || cancelled()) {
        return false;
      }

      items_.push_back(std::move(value));
      condition_.notify_all();
      return true;
    }

    /// @brief 取出最早的数据；停止或关闭且已排空时返回 false。
    /// @param value 接收出队数据。
    /// @param stop 整组工作线程的停止标志。
    bool pop(T& value, const std::atomic<bool>& stop) {
      std::unique_lock<std::mutex> lock(mutex_);
      while (!closed_ && !stop && items_.empty()) {
        condition_.wait_for(lock, kStopPollInterval);
      }

      if (stop || items_.empty()) {
        return false;
      }

      value = std::move(items_.front());
      items_.pop_front();
      condition_.notify_all();
      return true;
    }

    /// @brief 禁止后续入队，并唤醒等待中的生产者和消费者。
    void close() {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
      condition_.notify_all();
    }

  private:
    // 停止标志不属于队列条件变量，用有界等待保证取消响应。
    static constexpr auto kStopPollInterval = std::chrono::milliseconds(10);

    const std::size_t capacity_;
    std::mutex mutex_;
    std::condition_variable condition_;
    std::deque<T> items_;
    bool closed_{false};
  };

}  // namespace pure::app
```

### src/app/app_common/worker_group.hpp

[查看源文件](../../../src/app/app_common/worker_group.hpp)

```cpp
#pragma once

#include <atomic>
#include <exception>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace pure::app {

  /// @brief 管理一组协作线程，任一线程异常时请求整组停止。
  /// @note 创建、回收由协调线程执行；停止标志和异常记录允许并发访问。
  class WorkerGroup {
  public:
    /// @brief 离开作用域时请求停止并回收线程，避免异常路径遗留工作线程。
    ~WorkerGroup() {
      requestStop();
      joinAll();
    }

    /// @brief 启动工作线程，将其异常记录到线程组。
    /// @param work 有界返回或定期检查停止标志的任务。
    /// @return 可用于单独等待该线程的索引。
    template <class Work>
    std::size_t launch(Work work) {
      threads_.emplace_back([this, work = std::move(work)] {
        try {
          work();
        } catch (...) {
          fail(std::current_exception());
        }
      });

      return threads_.size() - 1;
    }

    /// @brief 提供给队列和周期循环的只读停止标志。
    const std::atomic<bool>& stopFlag() const noexcept {
      return stop_;
    }

    /// @brief 请求协作停止；不会强行中断正在执行的算法。
    void requestStop() noexcept {
      stop_ = true;
    }

    /// @brief 保存首个异常并请求其他线程停止。
    /// @param error 输入、输出或工作线程捕获的异常。
    void fail(std::exception_ptr error) {
      std::lock_guard<std::mutex> lock(error_mutex_);
      if (!error_) {
        error_ = error;
      }

      requestStop();
    }

    /// @brief 等待指定工作线程结束，用于先排空输入管线。
    /// @param index launch 返回的线程索引。
    void join(std::size_t index) {
      auto& thread = threads_.at(index);
      if (thread.joinable()) {
        thread.join();
      }
    }

    /// @brief 回收所有尚未回收的工作线程。
    void joinAll() {
      for (std::size_t index = 0; index < threads_.size(); ++index) {
        join(index);
      }
    }

    /// @brief 在线程全部回收后重新抛出首个异常。
    void rethrowIfFailed() const {
      if (error_) {
        std::rethrow_exception(error_);
      }
    }

  private:
    std::atomic<bool> stop_{false};
    std::mutex error_mutex_;
    std::exception_ptr error_;
    std::vector<std::thread> threads_;
  };

}  // namespace pure::app
```

### src/app/app_common/periodic_worker.hpp

[查看源文件](../../../src/app/app_common/periodic_worker.hpp)

```cpp
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace pure::app {

  /// @brief 按独立单调时钟运行任务，超时后跳过错过的周期。
  /// @param frequency_hz 目标频率，单位 Hz，范围为 (0, 10000]。
  /// @param stop 停止标志；任务本身也必须有界返回。
  /// @param tick 接收当前单调时刻和距上次调用的秒数。
  template <class Tick>
  void runPeriodic(double frequency_hz, const std::atomic<bool>& stop,
                   Tick tick) {
    if (!std::isfinite(frequency_hz) || frequency_hz <= 0
        || frequency_hz > 10000) {
      throw std::invalid_argument("worker frequency must be in (0,10000] Hz");
    }

    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::duration<double>(1 / frequency_hz);
    auto previous = Clock::now();

    while (!stop) {
      const auto now = Clock::now();
      tick(now, std::chrono::duration<double>(now - previous).count());
      previous = now;

      // 错过的周期不突发补算，避免慢算法引起持续积压。
      const auto deadline = now + period;
      while (!stop) {
        const auto remaining = std::chrono::duration<double>(deadline
                                                             - Clock::now());
        if (remaining.count() <= 0) {
          break;
        }

        std::this_thread::sleep_for(
            std::min(remaining, std::chrono::duration<double>(.01)));
      }
    }
  }

}  // namespace pure::app
```

### src/utils/calibration/imu_calibration/include/imu_calibration/calibrator.hpp

[查看源文件](../../../src/utils/calibration/imu_calibration/include/imu_calibration/calibrator.hpp)

```cpp
#pragma once

#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace imu_calibration {
  inline constexpr std::array<const char*, 6> kFaces{
      {"+X", "-X", "+Y", "-Y", "+Z", "-Z"}
  };

  struct Settings {
    double gravity = 9.80665;
    double still_duration = 1.5;
    double sample_duration = 5.0;
    int min_samples = 200;
    double max_sample_gap = 0.2;
    double accel_std_threshold = 0.12;
    double gyro_std_threshold = 0.01;
    double gyro_norm_threshold = 0.15;
    double face_angle_deg = 20.0;
    double min_scale = 0.5;
    double max_scale = 1.5;
    double max_bias = 3.0;
    double max_gravity_residual = 0.25;
    void validate() const;
    YAML::Node to_yaml() const;
    static Settings from_yaml(const YAML::Node& node);
  };

  struct Sample {
    double stamp;
    Eigen::Vector3d accel;
    Eigen::Vector3d gyro;
  };

  enum class EventKind { started, motion, completed, invalid };
  struct Event {
    EventKind kind;
    std::string message;
  };

  // Times are sensor seconds; acceleration includes gravity (m/s^2), gyro is
  // rad/s. Single-threaded API. Completed faces survive reset_pending().
  class Calibrator {
  public:
    explicit Calibrator(Settings settings = {});
    std::optional<Event> add(double stamp, const Eigen::Vector3d& accel,
                             const Eigen::Vector3d& gyro,
                             const std::string& frame_id = "");
    void reset_pending();
    YAML::Node solve() const;
    const Settings& settings() const {
      return settings_;
    }
    std::size_t completed_count() const;
    bool has_face(std::size_t index) const {
      return !faces_.at(index).empty();
    }
    std::optional<std::size_t> active_face() const {
      return active_face_;
    }
    std::string remaining_faces() const;

  private:
    std::optional<std::size_t> face(const Eigen::Vector3d& accel) const;
    template <typename Rows>
    bool stationary(const Rows& rows) const;
    Settings settings_;
    std::deque<Sample> window_;
    std::deque<std::optional<std::size_t>> window_faces_;
    std::vector<Sample> capture_;
    std::array<std::vector<Sample>, 6> faces_;
    std::optional<std::size_t> active_face_;
    std::optional<double> last_time_;
    std::optional<std::string> frame_id_;
  };

  // Same-directory temporary file, fsync then atomic rename. Parent must exist.
  // Existing destination survives failures before rename; temporary files are
  // cleaned.
  void write_result(const std::filesystem::path& path,
                    const YAML::Node& result);
}  // namespace imu_calibration
```

## 14. Python 源码级接入符号

以下从 AST 提取签名；不执行模块。HTTP 协议以第 8 章为准，Handler 的方法
由标准库服务调度；以下签名列表不承诺所有方法均应由业务直接调用。

### src/ui/web/server.py

[查看源文件](../../../src/ui/web/server.py)

```python
def access_urls(host, port): ...
def load_recent_logs(snapshot_path, limit=60): ...
def load_snapshot(path, workspace='navigation'): ...
class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, snapshot, parameters=None, workspace='navigation', prior_map=None, **kwargs): ...
    def respond(self, status, body, content_type): ...
    def parameter_response(self, status, data): ...
    def parameter_post(self, route): ...
    def do_POST(self): ...
    def do_GET(self): ...
    def log_message(self, fmt, *args): ...
def main(): ...
```

### src/ui/web/parameters.py

[查看源文件](../../../src/ui/web/parameters.py)

```python
class ConflictError(ValueError):
    pass
def revision(raw): ...
class ParameterStore:
    def __init__(self, root=ROOT, validator=None, workspace=None): ...
    def catalog(self): ...
    def target(self, key): ...
    def read(self, key): ...
    def update(self, request, save=False): ...
```

### src/ui/web/parameter_fields.py

[查看源文件](../../../src/ui/web/parameter_fields.py)

```python
def scalar_value(node): ...
def fields_from_yaml(content, kind): ...
def public_fields(content, kind): ...
def patch_fields(content, kind, values): ...
```
