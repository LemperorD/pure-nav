# 环形缓冲区：接口与跨进程设计

## 当前实现

`ring_buffer.hpp` 提供 `pure::common::RingBuffer<T>`，兼容原来的全局名称
`ringbuffer<T>`。模板只做类型检查与转发；非模板存储、容量检查、回绕读写、
移动操作均在 `ring_buffer.cpp`，无需为每一种消息类型显式实例化。

```cmake
target_link_libraries(your_target PRIVATE pure_nav_ring_buffer)
```

```cpp
#include "ring_buffer.hpp"

ringbuffer<int> queue(1024);
const int input[] = {1, 2, 3};
const auto written = queue.write(input, 3);
int output[3];
const auto received = queue.read(output, 3);
```

- 容量和返回值按**元素个数**计，不是字节数。容量不必是 2 的幂。
- FIFO；容量全部可用；满时只写入空闲部分，保留旧数据，空时读取 0 个。
  调用方必须处理部分读写。原子消息应以一个消息结构体作为 T，不能忽略截断。
- `getOccupied()` / `getFree()` 可用于 const 对象；`clear()` 清空逻辑状态，
  不释放内存、不擦除底层字节。构造之后普通读写无分配。
- 零容量抛出 `std::invalid_argument`，字节数乘法溢出抛出 `std::length_error`；
  内存分配仍可能抛出标准分配异常。请求数非零时空指针一律抛出
  `std::invalid_argument`；请求数为零可传空指针。
- 仅接受可平凡复制且无 const/volatile 限定的 T，不支持 `std::string`、
  `std::vector` 等拥有资源的类型。调用方提供足够长且对象生命周期有效的输入/输出数组。
  可平凡复制不等于可以跨进程使用：裸指针、含指针的结构体仍能通过此检查。
- 拷贝构造/赋值执行深拷贝并保留队列状态；移动后源对象容量为零，读写返回零
  （仍检查空指针），可查询、清空、重新赋值。
- **非线程安全**，即使一个线程写、另一个线程读也必须加同一把外部锁；查询和
  clear 也需同步。读写、复制、移动期间不能有并发访问。

原代码中的问题：拷贝构造的 `this(rb.size)` 不合法，且未复制 wrap；默认赋值
浅拷贝裸指针导致重复释放；memcpy 对任意 T 使用没有限制；hpp/cpp 类名与
成员不匹配。当前实现用 RAII 字节存储和 occupied 计数统一状态，避免裸指针所有权。

## POSIX 共享内存广播环

`shared_ring_buffer.hpp` 提供独立的 `SharedRingBuffer<T>`，驱动产品使用此实现。
链接 `pure_nav_shared_ring` 获得头文件与 POSIX 依赖；不需要 iceoryx 或 RouDi。

```cpp
#include "shared_ring_buffer.hpp"

// 生产进程：排他创建，析构时解除名称。
pure::common::SharedRingBuffer<std::uint64_t> producer("/example", 64, true);
producer.write(42);
// 消费进程：独立映射及游标，相同名称、消息定义和容量。
pure::common::SharedRingBuffer<std::uint64_t> consumer("/example", 64, false);
std::uint64_t value = 0, missed = 0;
if (consumer.read(value, &missed)) { /* 使用本地副本 value */ }
```

- 消息须为固定布局、可平凡复制且无指针的数据；编译期检查不能排除结构体内的裸指针。
- 映射中只有固定头部与消息槽，不包含进程内容器、指针或同步对象。
- Linux `flock` 锁覆盖消息复制和序号更新；实例本地互斥锁处理同一连接的多线程调用。
  不同连接分别 `shm_open`，锁作用于同一共享内存文件。
- 多写者串行写入，每个读取连接保留独立游标，不会瓜分其他连接的数据。
- 满时覆盖最旧消息；慢消费者跳过缺口并得到本次 `missed` 数量，首次连接从当前最旧消息读取。
- 排他创建拒绝同名对象，连接时校验长度、容器版本、消息大小和容量。
  相同大小的不同消息布局仍须由调用方保证兼容，修改消息定义需同步更新所有进程。
- 所有者析构解除名称，已连接映射仍可读；重启建立新环后必须重新连接。
  初始化短暂窗口中连接可能失败，调用方应有限重试。
- 强制终止遗留对象需外部清理；没有自动恢复、崩溃事务一致性、关闭通知或跨架构保证。
  `flock` 在进程退出时自动释放，但异常中断的消息写入不保证可恢复，应废弃该会话。
- 这是有锁复制实现，吞吐和延迟需在目标硬件实测；不能把实例本身复制进共享内存或跨 fork 共用连接。

`driver_contracts` 验证真实进程间收发、独立读游标、并发写入、回绕覆盖及长度不匹配拒绝。
完整驱动用法见 `../../driver/README.md`。原有 iceoryx 发布订阅封装仍由 `common/shm` 提供。
