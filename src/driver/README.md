# 硬件驱动与 driver 进程

本模块实现 core 的抽象驱动产品与工厂。Livox 负责雷达收包、点云组帧及惯性数据，
SerialDriver 实现 Linux 原始 8N1 串口双向通信；应用入口为 `src/app/driver_main.cpp`。
驱动依赖 C++17、POSIX、Threads；雷达真实取流额外需要预编译 Livox-SDK2。
不依赖 ROS、OpenCV、iceoryx 或外部共享内存守护进程。

| 文件 | 职责 |
|---|---|
| `../core/factory/driver_factory.hpp` | IDriver 抽象产品、IDriverFactory 抽象工厂与具体工厂模板 |
| `include/driver_frequency.hpp` | 单调时钟平均输出频率统计 |
| `livox_driver/` | LivoxDriver、LivoxDriverFactory、原始包与解码接口 |
| `serial_driver/` | SerialDriver、SerialDriverFactory、SerialConfig、SerialMessage |
| `../common/ring_buffer/shared_ring_buffer.hpp` | 固定消息共享内存广播环 |

## 构建与运行

```bash
cmake -S . -B build/driver -DPURE_NAV_DRIVER_ONLY=ON
cmake --build build/driver -j4
ctest --test-dir build/driver --output-on-failure
# 修改 config/driver.yaml，启用实际使用的设备并配置参数
./bin/pure_nav_driver_process --check-config
./bin/pure_nav_driver_process
```

默认读取 `config/driver.yaml`，仅通过 `modules: [livox, serial]` 选择要启用的模块。
设备参数由模块自行加载：Livox 位于仓库根目录的 `config/driver/livox.yaml`，
串口位于 `config/driver/serial.yaml`。Livox SDK JSON 位于 `config/driver/livox_mid360.json`，
其数据路径相对本模块 YAML。进程文件不提供调参路径。
总入口 `bin/pure_nav` 自动传入外层进程配置；旧设备参数仅保留作兼容覆盖。
至少选择一种模块；初始化或启动失败返回 1，并通过产品析构回收已启动设备。
收到 SIGINT / SIGTERM 后停止工作线程并正常退出。串口断开导致非零退出。
Livox SDK 允许雷达晚于进程上线，因此 `running()` 不表示雷达已连接，
连接状态用 LivoxDriver 的 `connected()` 或 `waitForLidar()` 查询。
SDK 缺失时仍能构建并运行串口，选择 Livox 会明确报错退出。

## 工厂与生命周期

```cpp
#include "serial_driver.hpp"

pure::driver::SerialConfig config;
config.device = "/dev/ttyUSB0";
pure::driver::SerialDriverFactory factory([config] {
  return std::make_unique<pure::driver::SerialDriver>(config);
});
const pure::core::IDriverFactory& abstractFactory = factory;
auto driver = abstractFactory.createTypedProduct();
driver->init();
driver->start();
auto hz = driver->getFreq();
driver->stop();
```

工厂只创建产品；`init()` 校验配置并准备共享内存，串口同时打开和配置设备。
`start()` 启动工作线程，`stop()` 等待退出；正常停止后可再次 start。
重新 init 会建立新共享内存会话，消费者必须重新连接，旧映射不会转到新环。
`getFreq()` 使用主机单调时钟：Livox 统计点云帧频率，仅惯性模式统计惯性采样频率；
串口统计读取字节块频率，与波特率、协议帧频率不同。
停止或不足两条样本返回 0；断流时保留当前会话平均值。

## 共享内存消息

| 默认名称 | 消息 | 创建与用途 |
|---|---|---|
| `/pure_nav_livox` | LivoxMessage，1024 槽 | 雷达驱动创建；点云工作线程发布原始包，惯性线程发布 SI 样本 |
| `/pure_nav_serial` | SerialMessage，256 槽 | 串口驱动创建，发布接收字节块 |
| `/pure_nav_serial_tx` | SerialMessage，256 槽 | 串口驱动创建并读取，业务进程写入待发送字节块 |

每个驱动实例管理自己的共享内存环。发送环只是串口产品额外的反向通道。
共享内存中不放 vector、string、指针或虚函数对象。
环通过 `flock` 串行化不同进程及 Livox 两条工作线程的访问；它是有锁复制通信，
不是无锁或零拷贝。每个连接有独立游标，定位和感知都能读取完整数据流。
满时覆盖最旧样本，`read(message, &missed)` 返回该连接本次跳过的消息数。
消费者首次连接从当前最旧样本开始读取；空环返回 false，调用方自行轮询或调度。
生产者名称发布与映射初始化之间存在短暂窗口，连接失败应有限重试。

```cpp
#include "serial_driver.hpp"

pure::common::SharedRingBuffer<pure::driver::SerialMessage>
    rx("/pure_nav_serial", 256, false);
pure::driver::SerialMessage received;
std::uint64_t missed = 0;
if (rx.read(received, &missed)) {
  // received.bytes 前 received.size 字节有效；协议解帧由消费者完成。
}
pure::common::SharedRingBuffer<pure::driver::SerialMessage>
    tx("/pure_nav_serial_tx", 256, false);
pure::driver::SerialMessage request;
request.size = 1;
request.bytes[0] = 0x42;
tx.write(request);
```

串口字节块最多 1024 字节，一次读取不保证对应一个协议帧。支持 9600、19200、
38400、57600、115200、230400 波特率。发送线程处理非阻塞串口的部分写入；
非法发送长度、发送环溢出或设备错误使线程退出，由 app 检测并退出。
这里没有业务协议、应答或重发保证，跨进程写成功只表示请求进入环。

Livox 消费者使用 `SharedRingBuffer<LivoxMessage>` 连接；`kPointPacket` 的
`packet` 交给 `FrameAssembler::push`，`kImuSample` 的 `imu` 已换算成 m/s² 与 rad/s。
点云与惯性来自不同工作线程，环内顺序不能用于推断设备时间顺序。
点云时间戳保留设备时基，串口时间戳为本机单调时钟；时间同步仍由上层负责。
发生覆盖缺口时应重置消费者的点云组帧状态，并处理不完整扫描。

## 生命周期与限制

创建环使用 `O_CREAT | O_EXCL`；同名生产者或残留环会使初始化失败，绝不清空他人的环。
正常产品析构解除共享内存名称；stop 保留环供当前会话继续读取。
强制终止可能留下 `/dev/shm/` 对象，需确认旧生产者退出后再清理或换用新名称。
正常重启后消费者须重新连接；当前没有自动重连、消息持久化或进程崩溃事务恢复。
权限为 0600，生产消费进程使用同一用户、相同消息定义、容量和兼容的架构与编译 ABI。

`driver_contracts` 覆盖跨进程广播、并发写入、覆盖计数、重复创建拒绝、布局校验、
工厂与生命周期、伪终端双向串口、设备断开，以及真实 driver 子进程的 SIGTERM 退出与清理。
`test_livox_driver` 保留离线解码、组帧与队列测试；真实硬件取流需在设备上验证。
