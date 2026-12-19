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

`shared_ring_buffer.hpp` 提供独立的 `SharedRingBuffer<T>`（v2，逐槽 seqlock），
驱动产品使用此实现。链接 `pure_nav_shared_ring` 获得头文件与 POSIX 依赖；
不需要 iceoryx 或 RouDi。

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
- 映射中只有固定头部、写入序号、逐槽序号与消息槽，不包含进程内容器、指针或同步对象。
- **逐槽 seqlock**：正常收发不再调用 flock，同一连接仍用互斥锁（v1 的 flock 每条消息需要两次系统调用），
  读者永远不会看到半条消息，也永远不会把尚未发布的新槽位误读成旧内容——
  逐槽序号编码认领序号：奇数=写入中，偶数 `2*(claim+1)`=认领序号 claim 的消息已发布。
- 不同连接可并发写入，读者按认领顺序消费，每个读取连接保留独立游标，不会瓜分其他连接的数据。
- 满时覆盖最旧消息；慢消费者跳过缺口并得到本次 `missed` 数量，首次连接从当前最旧消息读取。
- 遇到尚未发布或复制时被覆盖的槽，读取返回 false，保留原输出对象并将 `missed` 置零。
  同一槽在多次轮询间连续 2 秒无进展时跳过，缺口在下次成功读取时一起报告。
  若写者等待被占用的槽位超过 1 秒，
  则抛出 std::runtime_error，应检查写者并重建会话。
- 排他创建拒绝同名对象，连接时校验版本、消息大小和容量。相同大小的不同消息布局仍须
  由调用方保证兼容，修改消息定义需同步更新所有进程。
- 所有者析构解除名称，已连接映射仍可读；重启建立新环后必须重新连接。
  初始化短暂窗口中连接可能失败，调用方应有限重试。
- 强制终止遗留对象需外部清理；没有自动恢复、崩溃事务一致性、关闭通知或跨架构保证。
  写者在认领槽位后、发布前崩溃可能留下空洞，其他槽仍可读。
- 原子性前提：`std::atomic<uint64_t>` 在共享内存映射上无锁可用（x86-64 / aarch64
  均满足），mmap 基址页对齐保证原子对齐。
- 有锁实现（v1，flock）保留在 `shared_ring_buffer_flock.hpp`，仅供基准 A/B 对比；
  基准程序 `bin/tools/bench_shared_ring` 可复现吞吐与延迟对比。

`driver_contracts` 验证真实进程间收发、独立读游标、并发写入、回绕覆盖及长度不匹配拒绝；
`shared_ring_bench_smoke` 冒烟验证端到端收发与总数校验。
`shared_ring_multi_writer` 用四个写者和八个槽验证回绕时的消息内容和缺口计数。

升级时先停止同名环的所有生产者与消费者，再用同一版本启动。v1 与 v2 布局不兼容。

完整驱动用法见 `../../driver/README.md`。未被驱动使用的旧 iceoryx 封装已移除。
