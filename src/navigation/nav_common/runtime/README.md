# 导航运行状态与设备接入

导航进程入口位于 `src/app/navigation.cpp`，线程编排直接写在入口文件中。
本目录只保存导航配置、算法状态、设备适配与测试，不再单独实现一个导航执行进程。

| 文件 | 职责 |
|---|---|
| `navigation_config.cpp` | 配置校验、地图读写、离线扫描输入 |
| `navigation_runtime.hpp/.cpp` | 算法所有权、共享快照、阶段调用与过期结果校验 |
| `navigation_backend.hpp/.cpp` | 设备回调表、动态库载入与生命周期绑定 |
| `livox_input.hpp/.cpp` | 内置 MID360 共享内存消费、逐点时间和 IMU 同步 |
| `test/` | 快照一致性、算法并发、动态库生命周期、回放测试 |

保留 `NavigationRuntime` 类，是因为算法实例、快照锁和版本号必须共同维护。
它不创建线程，不是额外的进程管理对象。`NavigationBackend` 改为包含
`modules`、`next`、`publish` 的回调结构，后端不再继承纯虚基类。
动态库句柄通过智能指针和销毁回调绑定，不再额外定义动态库管理类。
通用队列、周期等待和线程回收位于 [app_common](../../../app/app_common/README.md)。

参数目录和完整示例见 [参数体系](../../../../assets/docs/guides/CONFIGURATION.md)。
按入口、阶段调用顺序以及仿真差异阅读见
[导航流程](../../../../assets/docs/navigation/NAVIGATION_FLOW.md)。

## 导航模式

| mode | motion | 内容 | prior_map | output_map |
|---|---|---|---|---|
| mapping | remote | 遥控运动，仅 SLAM 建图 | 可选 | 必填 |
| mapping | autonomous | 先验定位、决策导航并更新地图 | 必填 | 必填且不同于先验 |
| navigation | autonomous | 仅定位导航，不调用 map() | 必填 | 必须为空 |

`navigation + remote` 会拒绝。地图为 XYZ/XYZI 文本；至少五个有效点才保存。
输出采用同目录临时文件加 rename，退出时保存最新地图；SIGKILL 无法触发保存。
进程模式和地图通过代码传入 SLAM，算法调参文件不承担进程模式选择。

`algorithms.slam/planner/controller` 只填写算法名。遥控建图不创建自主控制线程；
自主模式按名称创建本项目的规划和控制工厂，并与后端提供的地形、决策和标定适配组合。
工厂创建时从模块默认路径读取参数（Point-LIO 为根目录 config/slam/pointlio.yaml），不使用进程配置中的调参路径。

## 离线输入

`scans` 是相对导航 YAML 的扫描文件列表；每文件一帧，格式为：

```text
scan START_NS END_NS SEQUENCE SESSION
imu T_NS AX AY AZ GX GY GZ
point X Y Z INTENSITY OFFSET_NS
```

IMU/point 可多行，IMU 历史须覆盖扫描及前次积分边界。遥控回放不输出底盘命令。

## 实时后端

`backend` 配置同一 C++ ABI 编译的共享库，接口见
`navigation_backend.hpp`。导出 create/destroy 两个 C 接口。
后端在 `modules` 中提供算法实例和标定回调，在 `next`/`publish` 中提供设备输入输出。
后端负责输入同步、设备时钟转换、标定、扫描去畸变与配准、地形产品、决策、
车体能力和底盘输出。后端返回的全局/局部 planner 和 controller 会由进程选定的工厂产品替换。
仓库内置遥控 SLAM 的 Livox 输入适配，不包含自主运行所需的完整实车后端。
`input.type: livox` 从 `input.driver_config` 指向的驱动参数中读取共享内存名称和容量，
与 `backend`/`scans` 互斥，只允许 `mapping + remote`。完整配置见
[Point-LIO 实机测试](../../../../assets/docs/getting-started/POINTLIO_LIVE_TEST.md)。
此适配器解码 UDP 原包，按时间窗口形成带逐点时间的扫描，等待 IMU 覆盖扫描和
前次积分边界；去畸变由 SLAM 内部完成，不把原始点直接当作已配准点云。

`next` 回调须在 50ms 内返回，`publish` 回调可与之并发；后端自行同步资源。
不能同时指定实时后端和 scans 回放。地形、决策或车体适配缺失时自主模式会报错。
底盘输出必须处理命令期限与看门狗。

共享库仍导出 `pure_nav_create_backend(const char*)` 与
`pure_nav_destroy_backend(NavigationBackend*)`，后者不能抛异常。
创建时填充回调结构，入口将 `modules` 的算法所有权移动到运行状态。
加载器检查输入回调，自主模式另外检查输出回调和算法是否齐全。
销毁后端后才卸载动态库，确保回调捕获对象的析构代码仍然存在。

这是 C++ ABI 边界，不是稳定的 C 插件协议；结构由基类改成回调表后，现有后端必须重新编译。
如果后续直接在进程内接入共享内存，也可填充同一回调表，不需要再为设备编写子类。

## 线程与退出

| 进程/模式 | 应用线程 | 工作 |
|---|---|---|
| pure_nav | 1 | 启动、监测、信号及回收 |
| 导航遥控建图 | 1（+1 快照） | 输入、SLAM、保存；`debug_snapshot` 非空时另启动 20 Hz 快照线程 |
| 导航自主运行 | 8（+1 快照） | 1 协调 + 7 工作：输入协调、SLAM、预处理、地形、决策、全局规划、局部规划、控制 |

自主模式的模块线程并行运行；感知预处理与定位同帧并行，配准/地形等待两路汇合。
全局/局部规划使用独立实例，默认分别为 5/50 Hz；决策默认 10 Hz，可通过
`scheduling` 配置。原始输入走有界 FIFO，决策/规划/控制读取快照。
完整线程拓扑、数据依赖、频率与后端接入约束见
[导航线程与数据流](../../../../assets/docs/architecture/NAVIGATION_THREAD_TOPOLOGY.md)。

控制频率来自 IControl，必须处于 `(0,10000]` Hz。控制读取快照，规划期间不持锁；
状态、任务、地形或轨迹无效/过期，以及定位丢失等情况输出无效零速。
后端与驱动 SDK 自建线程不计入上述线程数。`debug_snapshot` 的额外线程不包含在
`NavigationRuntime::workerCount()` 返回的 8/1 核心线程数中。

总入口预先校验所有启用的可执行文件，再用 posix_spawn 启动独立进程组，不经 shell。
任一常驻进程退出（包括退出码 0）会结束整组并返回 1。SIGINT/SIGTERM 触发逆序
SIGTERM，等待最多 3 秒后 SIGKILL 并回收。消费端需处理生产端 IPC 尚未就绪的情况。
`use_sim` 选择 driver 或显式配置的 simulation 进程，不实现仿真数据适配。

## 验证

`PURE_NAV_APP_ONLY` 验证进程框架，`PURE_NAV_DRIVER_ONLY` 验证驱动，
`PURE_NAV_MOTION_ONLY` 验证规划/控制，`PURE_NAV_SLAM_ONLY` 验证真实 SLAM 和导航回放。
测试覆盖配置、地图保存、定位与预处理重叠、全局规划阻塞时局部规划和控制独立运行、
迟到数据拒绝，以及动态库空产品、缺失输入回调和正确销毁。通用线程测试在 app_common。
这不代表实车导航闭环验收。构建命令见仓库 README。

导航目录与工具划分见 [导航说明](../../README.md)。

## 日志

运行日志统一写入 stderr，可通过 `PURE_NAV_LOG_LEVEL=debug` 调整级别，
通过 `PURE_NAV_LOG_DIR=/path/to/logs` 同时启用各进程独立的轮转日志文件。
用法和保留策略见 [日志模块](../../../common/log/README.md)。

## 自动录包

`navigation.yaml` 的 `recording.directory` 非空时，进程把状态、任务、路线、地形和
底盘命令写入 MCAP，并根据水平速度或原地偏航角速度自动开始、静止后自动停止。录制复用 20 Hz 调试
快照线程；`debug_snapshot` 为空时也会为录制启动该线程。后端输入/输出回调外包一层
记录，序列化失败不影响控制指令。触发门限、兼容主题与限制见
[自动录包模块](../../../common/recording/README.md)。

## Web 任务覆盖

自主模式可以设置 `web_goals: true`，通过 `<debug_snapshot>.goal.json` 固定信箱
接收 Web GoTo/Hold。默认关闭，遥控模式不接收。`GoalMailbox` 由决策线程独占，
核对进程启动水位、时间、会话和参考系；接收后的任务在回执中显示。过期、取消、
损坏或会话变化后保持 Hold，不能恢复原后端旧任务。完整 HTTP 协议、期限及
接口列表见 [导航 API](../../../../assets/docs/reference/NAVIGATION_API.md)。

调试快照增加只读占据指针和任务回执，写 JSON 在快照锁外进行，避免序列化三维
网格阻塞定位或控制。占据可视化只抽样已占据体素，导航使用的原始地形不变。

## 雷达安装坐标链

`frames.lidar_mount` 选择 `chassis` 或 `gimbal`。显式配置下 LIO 跟踪 IMU；
自主后端须提供 `tracking_from_base`，运行时转换位姿、杆臂线速度和角速度，
然后交给地形、决策与控制。无效变换使状态失效；缺少回调拒绝自主启动。
协议、时间与外参约定见 [快速上手](../../../../assets/docs/getting-started/QUICK_START.md)。
