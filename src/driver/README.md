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
| `hik_driver/` | HikDriver、HikDriverFactory、MVS 采集和 RGB8 最新帧共享缓冲 |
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

默认读取 `config/driver.yaml`，通过 `modules: [livox, serial, hik]` 选择要启用的模块。
设备参数由模块自行加载：Livox 位于仓库根目录的 `config/driver/livox.yaml`，
串口位于 `config/driver/serial.yaml`。Livox SDK JSON 位于 `config/driver/livox_mid360.json`，
其数据路径相对本模块 YAML。进程文件不提供调参路径。
总入口 `bin/pure_nav` 自动传入外层进程配置；旧设备参数仅保留作兼容覆盖。
至少选择一种模块；初始化或启动失败返回 1，并通过产品析构回收已启动设备。
收到 SIGINT / SIGTERM 后停止工作线程并正常退出。串口断开导致非零退出。
Livox SDK 允许雷达晚于进程上线，因此 `running()` 不表示雷达已连接，
连接状态用 LivoxDriver 的 `connected()` 或 `waitForLidar()` 查询。
SDK 缺失时仍能构建并运行串口，选择 Livox 会明确报错退出。

海康相机参数位于 `config/driver/hik.yaml`，默认自动检测 `/opt/MVS`。
相机采集、配置含义和共享内存协议见 [Hik 驱动说明](hik_driver/README.md)。

## 驱动共享内存可视化验证

默认自动构建会生成 `bin/test/test_driver_ui`，无需额外传 `--tests`。
它直接连接驱动创建的共享内存，不经过 SLAM 或导航 JSON。

```bash
bash scripts/autoBuild.sh project
# 终端一（已经运行驱动时不必重复启动）
./bin/pure_nav_driver_process
# 终端二
./bin/test/test_driver_ui
```

测试 UI 默认读取 `config/driver/livox.yaml` 的 `shm_name` 和 `shm_capacity`，
使用与驱动相同的用户运行；自定义配置可用 `--config /path/to/livox.yaml`。
程序只消费共享内存，不连接雷达 SDK。UI 可先于驱动启动并等待连接；
驱动重启后须重启 UI，连接新建的共享内存会话。

UI 默认按 `config/driver.yaml` 的模块列表选择雷达和相机；可用
`--modules livox,hik` 同时查看，`--modules hik` 只看相机。
`--driver-config FILE` 指定模块列表，`--config FILE` 覆盖 Livox 配置，
`--camera-config FILE` 覆盖 Hik 配置。相机区显示从共享内存读取的 RGB8 画面、
尺寸、SDK 帧号、主机时间戳、接收帧数/FPS 和跳帧统计。超过 1 秒无新帧显示 STALE。

- 三维视图显示雷达坐标系下的最新点云，单位 m；红/绿/蓝轴分别为 X/Y/Z，
  轴长 1m。鼠标可旋转、平移、缩放，`Reset camera` 恢复相机。
- 下方曲线显示 IMU 加速度（m/s²）和角速度（rad/s），横轴为读取样本索引。
  侧栏显示三轴数值、加速度模长和设备时间戳。静止时加速度模长应接近
  9.81 m/s²、角速度接近 0；各轴分量取决于摆放方向和实际偏置。
- `Messages`、`Point packets`、`IMU samples` 持续增长，且对应通道为
  `RECEIVING`，才说明本消费者持续读到驱动共享内存的数据；`ATTACHED`
  只表示映射成功。超过 1 秒无新消息标记 `STALE`，保留最后数据供查看。
- `SHM overwritten` 是这个消费者因覆盖或写入超时跳过的消息数，不是雷达网络丢包数。
  `Invalid rewinds` 分别记录非法消息和同一通道设备时间戳倒退。
  `Frames` 按 SDK 帧号变化计数，不承诺网络包完整。显示点数最多抽样到 60000，
  不修改共享内存中的数据。单帧组装限制为 200000 点，防止异常流无限增长。
- `Pause display` 只冻结点云和曲线，消费与侧栏统计继续；关闭窗口或 Ctrl+C 退出。
  当前面向单台 Livox 雷达和单台 Hik 相机，不提供串口或多设备同类分屏显示。

无桌面时可直接检查共享内存读取，以下命令 5 秒后退出并打印统计：

```bash
./bin/test/test_driver_ui --headless --duration 5
```

图形模式可用 `--screenshot /tmp/driver.png` 保存启动半秒后的界面截图。

定时运行结束时，若配置启用的任一数据通道始终没有合法消息，返回非零退出码。
已有积压也计入总数，因此验证持续输出应观察计数增长、速率和 `STALE` 状态。
该工具证明数据已经过本项目驱动写入并被独立消费者读出；真实坐标、尺度和
IMU 轴向仍需结合场景、摆放和运动检查。它不验证 SLAM 输入同步或建图质量。

自动检查包含独立生产进程与消费者、点云米制解码、IMU 数值、空环失败、
覆盖计数、非法消息、时间倒退、多消费者和历史长度上限：

```bash
bash scripts/autoBuild.sh project --tests
ctest --test-dir build -R '^driver_monitor$' --output-on-failure
```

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
| `/pure_nav_hik` | 最新 RGB8 完整帧，默认 24 MiB 像素区 | 相机驱动创建；使用 HikSharedMemory 连接 |

每个驱动实例管理自己的共享内存通道。相机使用最新帧缓冲，详见 Hik 驱动说明；
以下环形消息说明适用于 Livox 和串口。发送环只是串口产品额外的反向通道。
共享内存中不放 vector、string、指针或虚函数对象。
环使用 v2 逐槽 seqlock 并复制消息。同一连接内的线程由互斥锁串行化。
升级时所有读写进程须一起重启，v1 与 v2 的共享内存布局不兼容。
每个连接有独立游标，定位和感知都能读取完整数据流。
满时覆盖最旧样本。`read(message, &missed)` 成功时报告自上次成功读取以来的缺口。
槽位尚未发布时立即返回 false，保持 message 不变且 missed 为零。若连续轮询 2 秒无进展，
读者跳过该槽。写者等待槽位超过 1 秒会抛出异常，此时应排查写者并重建会话。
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
