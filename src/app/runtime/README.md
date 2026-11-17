# 20261116 应用运行时

`pure_nav` 现在是进程管理入口，仿真入口改为 `pure_nav_simulation_cli`。
`pure_nav_navigation_process` 负责导航；SLAM CLI 保留用于单算法调试。

## 日常启动

修改 `config/pure_nav.yaml` 中各进程的 `enabled` 和 `config`，并填写对应进程 YAML。
之后直接运行：

```bash
bin/pure_nav
```

总入口默认读取 `config/pure_nav.yaml`，自动把各进程的配置文件传给它们。
`config` 路径相对总配置文件；导航的 `backend`、地图与扫描路径相对导航 YAML，
驱动的 `sdk_config` 相对驱动 YAML，均无需依赖当前工作目录。
导航、驱动单独启动也会自动读取各自的默认 YAML，不必逐项传参数。
`--config` 仅用于临时选择另一套配置，原有导航 `--backend` 保留作调试覆盖。

`config/driver.yaml` 配置 Livox/串口启用、SDK JSON、设备、波特率、共享内存名称与容量；
`config/navigation.yaml` 配置模式、地图、扫描和 `backend` 库路径。
驱动采用 `driver_main.cpp` 作为 YAML 入口，原有 `driver.cpp` 工作区内容保留。

## 构建与运行

```bash
# 无硬件/PCL 的应用框架与进程管理测试
cmake -S . -B build/app-only -DPURE_NAV_APP_ONLY=ON
cmake --build build/app-only -j2
ctest --test-dir build/app-only --output-on-failure

# 加上已有三种真实 SLAM 产品及导航进程
cmake -S . -B build -DPURE_NAV_SLAM_ONLY=ON
cmake --build build -j2
ctest --test-dir build --output-on-failure

bin/pure_nav_navigation_process --config config/navigation.yaml --check-config
bin/pure_nav --config config/pure_nav.yaml --check-config
bin/pure_nav --config config/pure_nav.yaml
```

APP_ONLY 不构建导航/驱动可执行文件，不能单独运行默认的整机进程配置。
SLAM_ONLY 不构建驱动；驱动沿用 `PURE_NAV_DRIVER_ONLY` 构建开关和现有文档。
历史完整构建仍引用已不存在的 perception/odometry 等目录，未在本次重组中迁移；
上述两个独立入口不依赖这些目录。上游 Super-LIO 存在 `-Wshadow` 警告，
完整 SLAM 验证采用默认的 `PURE_NAV_WARNINGS_AS_ERRORS=OFF`。

## 模式与地图

修改 `config/navigation.yaml` 后重启，模式和先验地图覆盖 `slam.yaml` 的对应字段。
SLAM 算法及标定、噪声、体素等参数仍由 `slam_config` 和其 profiles 管理。

| mode | motion | 工作内容 | prior_map | output_map |
|---|---|---|---|---|
| mapping | remote | 遥控运动，仅 SLAM 建图 | 可选 | 必填 |
| mapping | autonomous | 先验地图辅助定位、决策导航并更新地图 | 必填 | 必填且不同于先验 |
| navigation | autonomous | 只基于已建地图定位和导航，不调用 map() | 必填 | 必须为空 |

`navigation + remote` 会拒绝。路径相对导航 YAML，SLAM profile 路径相对 SLAM YAML。
地图采用现有 SLAM 支持的 XYZ/XYZI 文本格式，地图坐标系和车辆外参须一致。
输出通过同目录临时文件和 rename 替换，至少五个有效地图点才保存；
空输入、初始状态未产生有效地图或写入失败会报错。退出时保存最近一次地图快照，
异常处理不会把空图覆盖到已有文件；SIGKILL 无法触发保存。

遥控建图可通过 `scans` 配置离线扫描列表验证，格式与 SLAM CLI 一致：

```text
scan START_NS END_NS SEQUENCE SESSION
imu T_NS AX AY AZ GX GY GZ
point X Y Z INTENSITY OFFSET_NS
```

每个文件一帧，IMU 历史须覆盖扫描及前一积分边界；点和 IMU 记录可有多行。
回放遥控模式不创建控制线程，也不输出自主底盘命令。

## 产品装配与实时接入

仓库已提供原生 `ISlam` 产品，但尚无实现新接口的完整地形、规划、控制组合；
驱动输出的原始 Livox 包也不能直接当作已同步、已标定且已去畸变的扫描输入。
因此默认 `scans: []` 需要显式提供真实适配后端；当前仓库不自带实车后端。
自主运行不会用空实现或直线规划代替缺失算法。

在 `navigation.yaml` 中填写 `backend: ../lib/backend.so`，启动时自动加载
使用同一编译器/C++ ABI 构建的接入库。
接口见 `../include/pure_nav/navigation_backend.hpp`，导出：

```cpp
extern "C" pure::app::NavigationBackend* pure_nav_create_backend(const char* config);
extern "C" void pure_nav_destroy_backend(pure::app::NavigationBackend* backend);
```

后端负责 IPC 输入同步、设备时钟到单调时钟的映射、传感器标定和底盘输出。
`modules()` 返回通过各算法工厂创建的独立产品和车体能力配置；
`decide(state)` 必须返回 `NavigationGoal`，比赛规则和目标切换留在决策实现。
`register_scan(input,state)` 必须提供真正配准且去畸变的扫描及雷达位姿，
运行时检查扫描身份与坐标系，不能通过修改 frame 标志冒充坐标变换。
`next()` 在最多 50ms 内返回等待、扫描或结束状态；`publish()` 可与它并发。
后端须自行同步其资源，输出层必须落实命令有效期与看门狗。
不能同时选择实时后端和 `scans` 文件回放。

## 调度与线程

线程按实际调用链产生，不按 CPU 核心数预分配：

| 进程/模式 | 应用线程 | 工作 |
|---|---|---|
| pure_nav | 1 | 启动、监测、信号与回收 |
| 导航遥控建图 | 1 | 输入、SLAM、保存 |
| 导航自主运行 | 2 | 输入/SLAM/配准/地形/决策/规划串行；独立周期控制 |

控制频率来自 `IControl::getFreq()`，必须有限且处于 `(0,10000]` Hz。
数据管线按新扫描事件触发，算法产品不会被多线程同时调用。
控制仅读取短锁保护的快照，规划计算期间不持锁；状态、任务、地形或轨迹过期，
定位丢失、任务身份不匹配及无效控制结果都会输出无效零速。
后端或驱动 SDK 自建线程不计入上述应用线程数。
已有驱动按启用的点云/IMU/串口模块创建工作线程，不由总入口猜测 SDK 线程数。

## 进程生命周期

`config/pure_nav.yaml` 配置所有常驻进程的 executable、config 和 enabled。
驱动、自瞄、UI 默认禁用，启用前必须提供真实可执行文件与参数。
可执行文件相对 `pure_nav` 所在 bin 目录；config 相对总 YAML 的目录，
总入口在启动前校验并自动转换为绝对路径传给子进程。
`args` 仅保留给自定义进程和调试兼容，日常配置无需填写命令行参数列表。

总入口预先验证所有启用的可执行文件，再按顺序使用 posix_spawn 启动，不经过 shell。
每个子进程有独立进程组。任一常驻进程退出（包括退出码 0）会导致整组退出并返回 1。
SIGINT/SIGTERM 按逆序向进程组发送 SIGTERM，最多等待 3 秒，随后 SIGKILL 并回收。
这不是启动就绪握手；消费端应处理生产端尚未建立 IPC 的情况。
导航收到退出信号后发布无效零速并保存地图；输入后端必须遵守有界轮询合同。

## 验证边界

自动测试覆盖三种模式、先验加载、建图/定位调用差异、地图保存及失败保护、
过期停车、持续控制调用、规划阻塞时控制不阻塞、子进程信号退出/异常整组回收，
以及真实 SLAM 的遥控建图回放和应用配置覆盖。
地形/规划/控制调用链使用注入测试产品验证，不代表已经完成实车导航闭环。
实车仍需实现上述后端和算法适配，校准传感器与车体参数，再做现场验收。
