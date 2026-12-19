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
