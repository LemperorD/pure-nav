# 应用运行时

`pure_nav` 默认读取外层 `config/pure_nav.yaml`，顺序启动所配置的进程。
日常启动仅需 `bin/pure_nav`，各进程的 config 相对总 YAML，启动前转为绝对路径。
参数目录和完整示例见 [参数体系](../../../assets/docs/CONFIGURATION.md)。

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
工厂创建时从 nav_common 对应后端目录读取参数，不使用进程配置中的调参路径。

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
`../include/pure_nav/navigation_backend.hpp`。导出 create/destroy 两个 C 接口。
后端提供输入同步、设备时钟转换、标定、扫描去畸变与配准、地形产品、决策、
车体能力和底盘输出。后端返回的全局/局部 planner 和 controller 会由进程选定的工厂产品替换。
仓库不自带完整实车后端，不能把 Livox 原始包直接当作同步、配准后的输入。

`next()` 须在 50ms 内返回，`publish()` 可与之并发；后端自行同步资源。
不能同时指定实时后端和 scans 回放。地形、决策或车体适配缺失时自主模式会报错。
底盘输出必须处理命令期限与看门狗。

## 线程与退出

| 进程/模式 | 应用线程 | 工作 |
|---|---|---|
| pure_nav | 1 | 启动、监测、信号及回收 |
| 导航遥控建图 | 1 | 输入、SLAM、保存 |
| 导航自主运行 | 8 | 输入协调、SLAM、预处理、地形、决策、全局规划、局部规划、控制 |

自主模式的模块线程并行运行；感知预处理与定位同帧并行，配准/地形等待两路汇合。
全局/局部规划使用独立实例，默认分别为 5/50 Hz；决策默认 10 Hz，可通过
`scheduling` 配置。原始输入走有界 FIFO，决策/规划/控制读取快照。
完整线程拓扑、数据依赖、频率与后端接入约束见
[导航线程与数据流](../../../assets/docs/NAVIGATION_THREAD_TOPOLOGY.md)。

控制频率来自 IControl，必须处于 `(0,10000]` Hz。控制读取快照，规划期间不持锁；
状态、任务、地形或轨迹无效/过期，以及定位丢失等情况输出无效零速。
后端与驱动 SDK 自建线程不计入上述线程数。

总入口预先校验所有启用的可执行文件，再用 posix_spawn 启动独立进程组，不经 shell。
任一常驻进程退出（包括退出码 0）会结束整组并返回 1。SIGINT/SIGTERM 触发逆序
SIGTERM，等待最多 3 秒后 SIGKILL 并回收。消费端需处理生产端 IPC 尚未就绪的情况。
`use_sim` 选择 driver 或显式配置的 simulation 进程，不实现仿真数据适配。

## 验证

`PURE_NAV_APP_ONLY` 验证进程框架，`PURE_NAV_DRIVER_ONLY` 验证驱动，
`PURE_NAV_MOTION_ONLY` 验证规划/控制，`PURE_NAV_SLAM_ONLY` 验证真实 SLAM 和导航回放。
测试覆盖 common YAML、模块选择、跨 cwd 查找、工厂快照、地图保存、控制独立性和进程回收。
这不代表实车导航闭环验收。构建命令见仓库 README。

导航目录与工具划分见 [导航说明](../../navigation/README.md)。
