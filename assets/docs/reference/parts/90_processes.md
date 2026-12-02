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
