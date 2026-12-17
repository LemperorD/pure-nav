# 导航线程与数据流

导航进程采用“数据依赖处串行、独立模块并行、不同周期读取快照”的调度。
入口 `src/app/navigation.cpp` 负责参数、工厂装配、线程编排、输入分发、信号和退出保存；
通用线程资源管理在 `src/app/app_common`；
`src/navigation/nav_common/runtime/navigation_runtime.cpp` 负责算法阶段与快照一致性。
外层 `pure_nav.cpp` 继续管理进程，不承担导航算法调度。

这里的“自主模式”沿用工程配置的命名，表示规划控制闭环线程已启用，包含人工发目标的半自主调试。两组模式定义见[导航模式](../navigation/NAVIGATION_OVERVIEW.md#navigation-modes)，变量与输入输出见[数学链路](../navigation/NAVIGATION_OVERVIEW.md#navigation-model)。
本页侧重线程、快照和有效期；按入口、阶段和调用顺序阅读见
[导航流程](../navigation/NAVIGATION_FLOW.md)。

## 线程拓扑

```mermaid
flowchart TB
  supervisor["pure_nav 主进程：启动、监测、退出"] --> driver["驱动进程"]
  supervisor --> nav["导航进程 main：装配、输入协调、回收"]
  driver -. "IPC；由实车 backend 适配" .-> nav
  nav --> slam["定位模块：SLAM 工作线程"]
  nav --> perception["感知模块（逻辑分组，不增加空转管理线程）"]
  perception --> prep["预处理线程：传感器坐标系处理"]
  perception --> terrain["融合线程：同帧汇合、配准、地形"]
  nav --> decision["决策线程：默认 10 Hz"]
  nav --> planning["规划模块（逻辑分组）"]
  planning --> global["全局规划线程：默认 5 Hz；独立实例"]
  planning --> local["局部规划线程：默认 50 Hz；独立实例"]
  nav --> control["控制线程：IControl.getFreq；当前默认 50 Hz"]
  nav -.->|debug_snapshot 非空时| debug["调试快照线程：20 Hz"]
```

“父线程/子线程”在这里表示职责和生命周期的归属。C++ 线程的创建关系不会自动提供
调度优先级、数据依赖或退出传播。应用将所有工作线程统一交给协调线程创建、停止和 join；
感知、规划各有两个真正工作的线程，没有额外增加只负责等待的模块父线程。
自主模式核心流程共 **8 个应用线程：1 个协调线程 + 7 个工作线程**。
若配置 `debug_snapshot`（默认导航配置已开启），还会额外创建一个 20 Hz 的
调试快照线程；因此该配置下自主模式共 9 个应用线程。
遥控建图保留单线程顺序输入与 SLAM；启用 `debug_snapshot` 时同样额外有一个
20 Hz 快照线程。算法、SDK 自建的线程不计入此数。

## 数据依赖拓扑

```mermaid
flowchart LR
  input["backend.next：同步扫描、IMU、统一时钟"] --> fan["共享只读原始帧；有界 FIFO 分发"]
  fan --> slam["定位 localize"]
  fan --> prep["可选 preprocess：滤波等不依赖位姿的工作"]
  slam --> pose["最新位姿快照"]
  slam --> map["建图模式 map；与 localize 串行使用同一 SLAM"]
  slam --> join["按同一 Frame 的两个 future 汇合"]
  prep --> join
  join --> reg["register_scan：去畸变、坐标变换适配"]
  reg --> terrain["ITerrain.analyze"]
  terrain --> surface["地形快照"]
  pose --> decision["定频 decide"]
  decision --> goal["任务快照"]
  pose --> global["低频 globalPlan"]
  surface --> global
  goal --> global
  global --> route["全局几何路线缓存"]
  route --> local["高频 localPlan；复核最新地形"]
  pose --> local
  surface --> local
  goal --> local
  local --> trajectory["局部轨迹快照"]
  trajectory --> control["独立周期 control"]
  pose --> control
  surface --> control
  goal --> control
  control --> publish["backend.publish：底盘输出"]
```

1. 输入协调线程创建一个只读原始帧，送入定位、预处理和汇合三个有界 FIFO。
   每个 FIFO 容量为 2，满时向输入施加背压。原始扫描不丢弃，保留 SLAM 的惯性积分连续性；
   背压也意味着慢感知可能间接限制输入吞吐。backend 的上游缓冲和丢帧策略仍需自己处理。
2. 定位与预处理消费同一个原始帧。预处理不等待 SLAM；两路结果通过该帧独有的 promise/future
   汇合，不拿“最近一帧位姿”配准另一帧点云。SLAM 计算结束立即发布最新位姿，不等规划完成。
3. 已注册点云必须与对应位姿的 frame、scan sequence、scan session 一致。
   地形依赖完整姿态和配准点云，保留这一段串行关系。SLAM 的 localize/map 也保持串行，
   避免同一个有状态估计器被并发调用。
4. 决策、全局规划、局部规划、控制按独立时钟运行。它们短暂持锁复制快照，释放锁后执行算法。
   全局重规划不会清空仍然有效的局部轨迹；即使全局线程阻塞，局部与控制线程也会继续调度。
5. 全局和局部使用工厂创建的两个独立 `IPlan` 实例，禁止依赖一个未承诺线程安全的实例并发运行。
   基础 JPS 后端的 localPlan 仍基于最新地形重算；`grid_esdf_*` 后端会沿全局路线截取
   近端子目标，但线程拆分没有把局部规划变成增量优化器，也没有把全局路线升级为
   连续可行走廊合同。算法升级可继续沿用这个调度接口。

## 周期和有效期

进程配置 `config/navigation.yaml` 可配置：

```yaml
scheduling:
  decision_hz: 10
  global_planning_hz: 5
  local_planning_hz: 50
```

三个频率均须有限且在 `(0, 10000]` Hz。控制周期来自控制算法 `getFreq()`，
不由局部规划的循环触发。以上为目标调度频率，使用普通 C++ 线程和系统调度器，
没有设置实时优先级或 CPU 亲和性，不承诺硬实时截止期。超时任务跳过错过的周期，不突发补算。
高频局部规划为控制提供更新机会；某周期没有有效轨迹时，控制仍准时尝试计算并返回无效零速。

全局路线只是限时缓存的几何参考，其有效期由规划器的 `validity_s` 和任务期限共同限制。
局部规划必须使用新位姿、新地形复核；生成的局部轨迹有效期还受这两份观测的期限限制。
默认全局周期 0.2 秒、规划器缓存期 0.5 秒；需预留计算耗时和抖动余量。
降低全局频率时应同步检查缓存期限，不能靠无限延长控制轨迹的有效期维持运动。
传感器时间戳、任务/轨迹有效期和控制 `now_ns` 必须使用同一单调时钟。

## 快照与退出约束

- 决策必须在任务类型或几何目标变化时更换 `task_id`；相同任务可以仅刷新有效期。
  任务变更清空旧路线和局部轨迹。全局、局部结果提交时检查定位/任务代际；
  局部结果额外检查地形代际，防止慢计算结果覆盖更新的上下文。
- 失定位或定位会话变化清空任务、地形、路线和局部轨迹。恢复后拒绝复位前时间戳的迟到地形结果。
  控制检查定位状态、任务、轨迹有效期、坐标系、任务 ID 和地形会话/序号；不满足时返回无效零速。
  新地形尚未匹配新局部轨迹时会暂时停止，不使用未经当前地形复核的轨迹。
- 任一工作线程、输入或输出异常会请求整组停止；队列与 future 等待每 10ms 检查停止标志。
  正常 EOF 排空已接收的扫描，再停止周期线程；信号退出直接取消待处理工作。
  所有线程 join 后发送最终无效零速，再由入口保存地图并释放 backend 动态库。
  算法调用本身无法被 C++ 强制中断，必须有界返回；backend.next 必须在 50ms 内返回。
  publish 也必须有界并实现底盘看门狗，通信故障时最终停止命令不能代替设备侧超时停车。

## 后端接入与验证范围

`AutonomousModules.preprocess` 为可选回调。未提供时只复制原始输入，**不会自动执行滤波、聚类或检测**。
提供时可剔除点、计算传感器坐标系内的前置结果，但不能改变扫描身份、起止时间、坐标系或 IMU 历史。
当前回调只返回 `LocalizationInput`；需要传递特征/聚类等额外产品时应扩展为专用感知产品类型。
预处理、register_scan、next、publish、decide 可并发调用，backend 需要隔离可变资源。
原始点云不能直接当作地图坐标系点云输入 ITerrain。

`NavigationBackend` 是回调结构，不再要求继承基类；输入输出是 `next`、`publish` 函数字段。
`AutonomousModules` 在装配时移动给运行状态，动态后端必须与应用一起重新编译，使用同一编译器/C++ ABI。
仓库仍未提供完整实车 backend。本次完成的是调度框架，实车去畸变、配准、原始预处理算法与 IPC 接入
由后端实现；算法内部点级并行仍由算法自身管理，不能直接对同一个有状态对象随意开多个线程。

跨地图仿真占用、仿真单线程与生产 8 线程拓扑的区别，以及面向少线程板卡的预算，
见[线程与占用报告](../research/THREAD_BUDGET_20261217.md)。

验证命令：

```bash
cmake -S src/navigation/nav_common/runtime -B build/app-runtime
cmake --build build/app-runtime -j4
ctest --test-dir build/app-runtime --output-on-failure
cmake -S . -B build/thread-motion -DPURE_NAV_MOTION_ONLY=ON
cmake --build build/thread-motion -j4
ctest --test-dir build/thread-motion --output-on-failure
```

运行状态测试用同步屏障验证定位/预处理重叠，并阻塞全局规划，检查局部规划和控制仍可独立调用；
通用辅助测试覆盖队列背压、取消等待、线程异常传播与作用域退出回收。运行时测试覆盖迟到地形不能恢复失定位前的数据。
规划测试覆盖全局几何缓存跨越旧观测期限、局部轨迹受最新观测期限限制。
这些是功能和并发隔离验证，不是 CPU 负载下的最坏延迟评估或实车闭环验收。
