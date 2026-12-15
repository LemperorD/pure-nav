#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>


namespace pure::common {

  /// @brief 跨进程自旋暂停；无对应指令的平台退化为线程让出。
  inline void sharedRingSpinPause() noexcept {
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    __asm__ __volatile__("yield");
#else
    std::this_thread::yield();
#endif
  }

  /// @brief POSIX 共享内存广播环（v2，无锁 seqlock）；每个连接维护独立读取
  /// 游标，满时覆盖最旧样本。消息提交在进程间无需系统调用（v1 的 flock
  /// 每条消息需要两次系统调用），写入与读取之间用逐槽序号保证读者永远
  /// 看不到半条消息，也永远不会把"尚未发布的新槽位"误读成旧内容。
  ///
  /// 布局（v2）：
  ///   [0..31]   magic / version(2) / elementSize / capacity
  ///   [32..39]  write_index：单调递增的写入认领序号（原子）
  ///   [40..]    seq[capacity]：逐槽序号（原子）
  ///             奇数 = 写入中；偶数 2*(claim+1) = 认领序号 claim 的消息已发布
  ///   [对齐后]  capacity 个消息槽
  ///
  /// 语义与 v1 一致：多写者串行（按认领顺序发布）、每连接独立游标、慢消费者
  /// 跳过被覆盖的消息并报告 missed、排他创建拒绝同名对象、连接校验布局。
  ///
  /// 崩溃语义：写者在"认领槽位后、发布前"崩溃会留下一个空洞（奇数序号或
  /// 旧序号槽），读者在有限自旋后跳过该槽，其他槽不受影响——与 v1 的
  /// "异常中断的消息写入不保证可恢复，应废弃该会话"一致，但不再阻塞整环。
  ///
  /// 原子性前提：std::atomic<uint64_t> 在共享内存映射上无锁可用（x86-64 /
  /// aarch64 均满足，锁自由类型无构造副作用）；mmap 基址页对齐保证原子对齐。
  template <typename T>
  class SharedRingBuffer {
    static_assert(
        std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T>);
    static_assert(sizeof(std::uint64_t) == 8, "uint64_t must be 8 bytes");
    // 共享内存里按 std::atomic 使用：锁自由类型的原子没有构造副作用，
    // mmap 基址页对齐保证原子对齐；x86-64 / aarch64 均满足。
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
                  "lock-free 64-bit atomics required");

    static constexpr std::uint64_t kMagic = 0x5055524552494e47ULL;
    static constexpr std::uint64_t kVersion = 2;
    static constexpr std::size_t kWriteIndexOffset = 32;
    static constexpr std::size_t kSeqOffset = 40;
    // 等待预算（墙钟）：写者被调度器抢占时槽位在毫秒~秒级恢复，预算内只
    // 自旋/让出；预算耗尽且槽位序号毫无变化才判定为"写者崩溃遗留"。
    // 跳过时计入 missed，保证慢消费者的总数校验仍然成立。
    static constexpr std::chrono::milliseconds kReaderWaitBudget{2000};
    static constexpr std::chrono::milliseconds kWriterWaitBudget{1000};

  public:
    /// @brief 创建专属环或连接已有环；所有者析构时解除名称，不影响已连接映射。
    /// @param name 以 / 开头且不含其他 / 的名称。
    /// @param capacity 固定消息槽数，创建与连接双方必须一致。
    /// @param create true 使用排他创建；同名存量环不会被重置。
    /// @throws std::exception 名称、容量、消息布局不合法或系统调用失败。
    SharedRingBuffer(std::string name, std::size_t capacity, bool create)
        : name_(std::move(name)), owner_(create) {
      if (name_.size() < 2 || name_[0] != '/'
          || name_.find('/', 1) != std::string::npos || name_.size() > 240
          || capacity == 0
          || capacity
                 > (std::numeric_limits<std::size_t>::max() - kSeqOffset)
                       / (sizeof(T) + sizeof(std::uint64_t))) {
        throw std::invalid_argument("invalid shared ring name or capacity");
      }
      const std::size_t slots_begin = slotsBegin(capacity);
      slot_offset_ = (slots_begin + alignof(T) - 1) & ~(alignof(T) - 1);
      bytes_ = slot_offset_ + capacity * sizeof(T);
      if (bytes_
          > static_cast<std::uintmax_t>(std::numeric_limits<off_t>::max())) {
        throw std::invalid_argument("shared ring size overflows off_t");
      }
      fd_ = ::shm_open(name_.c_str(),
                       O_RDWR | O_CLOEXEC | (create ? O_CREAT | O_EXCL : 0),
                       0600);
      if (fd_ < 0) {
        throw std::system_error(errno, std::generic_category(),
                                "shm_open " + name_);
      }
      try {
        if (create && ::ftruncate(fd_, static_cast<off_t>(bytes_)) != 0) {
          throw std::system_error(errno, std::generic_category(), "ftruncate");
        }
        struct stat status {};
        if (::fstat(fd_, &status) != 0
            || status.st_size != static_cast<off_t>(bytes_)) {
          throw std::runtime_error("shared ring size mismatch or not ready");
        }
        mapping_ = ::mmap(nullptr, bytes_, PROT_READ | PROT_WRITE, MAP_SHARED,
                          fd_, 0);
        if (mapping_ == MAP_FAILED) {
          throw std::system_error(errno, std::generic_category(), "mmap");
        }
        if (create) {
          // 排他创建的映射由内核清零（ftruncate 新页），显式写入固定头。
          writeFixed(kMagic, kVersion, sizeof(T), capacity);
        } else {
          std::uint64_t magic = 0, version = 0, element = 0, cap = 0;
          readFixed(magic, version, element, cap);
          if (magic != kMagic || version != kVersion
              || element != sizeof(T) || cap != capacity) {
            throw std::runtime_error(
                "shared ring ABI mismatch: wrong version, element size or "
                "capacity");
          }
        }
        capacity_ = capacity;
        const auto written = loadWriteIndex();
        cursor_ = written > capacity ? written - capacity : 0;
      } catch (...) {
        close();
        throw;
      }
    }
    /// @brief 释放映射；所有者解除名称，异常退出残留需由运维清理。
    ~SharedRingBuffer() {
      close();
    }
    SharedRingBuffer(const SharedRingBuffer&) = delete;
    SharedRingBuffer& operator=(const SharedRingBuffer&) = delete;

    /// @brief 发布固定大小样本，覆盖最旧槽；线程和进程之间串行化。
    /// @param value 不包含进程私有指针的消息。
    void write(const T& value) {
      std::lock_guard<std::mutex> local(mutex_);
      // 认领写入序号：多写者之间也按认领顺序发布。
      const std::uint64_t claim =
          writeIndexPtr()->fetch_add(1, std::memory_order_relaxed);
      writeAt(claim, &value);
    }
    /// @brief 读取本连接的下一条样本；慢消费者跳过被覆盖的数据。
    /// @param value 接收消息的进程内对象。
    /// @param missed 可选输出本次跳过的样本数。
    /// @return 当前有消息返回 true，空环返回 false。
    bool read(T& value, std::uint64_t* missed = nullptr) {
      std::lock_guard<std::mutex> local(mutex_);
      std::uint64_t missed_out = 0;
      for (;;) {
        const std::uint64_t written =
            writeIndexPtr()->load(std::memory_order_acquire);
        const std::uint64_t oldest = written > capacity_
                                       ? written - capacity_
                                       : 0;
        if (cursor_ < oldest) {
          missed_out += oldest - cursor_;
          cursor_ = oldest;
        }
        if (cursor_ >= written) {
          if (missed) {
            *missed = missed_out;
          }
          return false;
        }
        const std::uint64_t index = cursor_ % capacity_;
        std::atomic<std::uint64_t>* seq = sequencePtr() + index;
        // 槽内容与认领序号一一对应：cursor 对应的消息发布后，槽序号必为
        // 2*(cursor+1)。写者已认领但尚未标记/发布（或认领后崩溃）时，槽里
        // 仍是旧序号或奇数序号，与期望不符 → 自旋等待；超限按空洞跳过。
        const std::uint64_t expected = 2 * (cursor_ + 1);
        bool published = false;
        bool jumped = false;
        int spins = 0;
        std::uint64_t last_seen = ~expected;
        auto deadline = std::chrono::steady_clock::now() + kReaderWaitBudget;
        for (;;) {
          const std::uint64_t before =
              seq->load(std::memory_order_acquire);
          if (before != expected) {
            // 槽位序号有变化（写者开始写/被覆盖）：写者存活，重置预算。
            if (before != last_seen) {
              last_seen = before;
              deadline = std::chrono::steady_clock::now()
                       + kReaderWaitBudget;
            }
            // 定期复核写入进度：本消息若已被覆盖，直接整段跳过而不是
            // 逐槽爬行（生产者在读期间跑完一圈以上时的常见情形）。
            if ((spins & 0xFF) == 0) {
              const std::uint64_t now_written =
                  writeIndexPtr()->load(std::memory_order_acquire);
              if (now_written > cursor_ + capacity_) {
                missed_out += now_written - capacity_ - cursor_;
                cursor_ = now_written - capacity_;
                jumped = true;
                break;
              }
            }
            // 预算耗尽且槽位毫无进展：写者崩溃遗留的空洞，跳过并计入
            // missed（与覆盖语义同源，慢消费者因此仍能对齐总数）。
            if (std::chrono::steady_clock::now() >= deadline) {
              ++missed_out;
              break;
            }
            ++spins;
            if ((spins & 0x3FF) == 0) {
              std::this_thread::yield();
            } else {
              sharedRingSpinPause();
            }
            continue;
          }
          std::memcpy(&value, slotPtr(index), sizeof(T));
          // 保证数据拷贝完成后才重读序号（弱序平台上的 seqlock 读侧栅栏）。
          std::atomic_thread_fence(std::memory_order_acquire);
          if (seq->load(std::memory_order_relaxed) == before) {
            published = true;
            break;
          }
          // 读期间被覆盖：该消息已不可得，计入 missed，交由外层按 oldest
          // 重新对齐剩余缺口。
          ++missed_out;
          break;
        }
        if (published) {
          ++cursor_;
          if (missed) {
            *missed = missed_out;
          }
          return true;
        }
        if (jumped) {
          continue;
        }
        ++cursor_;
        // 预算耗尽跳过的空洞已在 missed_out 中计数。
      }
    }
    /// @brief 返回命名共享内存名称。
    const std::string& name() const noexcept {
      return name_;
    }

  private:
    static std::size_t slotsBegin(std::size_t capacity) {
      return kSeqOffset + capacity * sizeof(std::uint64_t);
    }
    std::atomic<std::uint64_t>* writeIndexPtr() const noexcept {
      return reinterpret_cast<std::atomic<std::uint64_t>*>(
          static_cast<unsigned char*>(mapping_) + kWriteIndexOffset);
    }
    std::atomic<std::uint64_t>* sequencePtr() const noexcept {
      return reinterpret_cast<std::atomic<std::uint64_t>*>(
          static_cast<unsigned char*>(mapping_) + kSeqOffset);
    }
    void* slotPtr(std::size_t index) const noexcept {
      return static_cast<unsigned char*>(mapping_) + slot_offset_
           + index * sizeof(T);
    }
    std::uint64_t loadWriteIndex() const noexcept {
      return writeIndexPtr()->load(std::memory_order_acquire);
    }
    void writeFixed(std::uint64_t magic, std::uint64_t version,
                    std::uint64_t element, std::uint64_t capacity) const {
      std::uint64_t header[4] = {magic, version, element, capacity};
      std::memcpy(mapping_, header, sizeof(header));
    }
    void readFixed(std::uint64_t& magic, std::uint64_t& version,
                   std::uint64_t& element, std::uint64_t& capacity) const {
      std::uint64_t header[4] = {};
      std::memcpy(header, mapping_, sizeof(header));
      magic = header[0];
      version = header[1];
      element = header[2];
      capacity = header[3];
    }
    // 认领到 claim 后把 value 发布到对应槽；槽被占用（回绕撞上慢写者/崩溃
    // 遗留）时有限自旋，超限后放弃该槽并重新认领，保证写者永不阻塞整环。
    void writeAt(std::uint64_t claim, const T* value) {
      std::uint64_t index = claim % capacity_;
      std::atomic<std::uint64_t>* seq = sequencePtr() + index;
      int spins = 0;
      std::uint64_t before = 0;
      auto deadline = std::chrono::steady_clock::now() + kWriterWaitBudget;
      for (;;) {
        before = seq->load(std::memory_order_acquire);
        if ((before & 1) != 0) {
          // 槽正在被写（回绕撞上慢写者）或崩溃遗留奇数：预算内等待，
          // 耗尽仍为奇数才放弃本槽、认领下一个序号，保证写者永不阻塞整环。
          if (std::chrono::steady_clock::now() >= deadline) {
            claim = writeIndexPtr()->fetch_add(1, std::memory_order_relaxed);
            index = claim % capacity_;
            seq = sequencePtr() + index;
            spins = 0;
            // 重新认领后重置预算，避免连续槽位都立即触发放弃。
            deadline = std::chrono::steady_clock::now() + kWriterWaitBudget;
            continue;
          }
          ++spins;
          if ((spins & 0x3FF) == 0) {
            std::this_thread::yield();
          } else {
            sharedRingSpinPause();
          }
          continue;
        }
        // 用 CAS 原子抢占写权限：回绕到同一槽的多个写者只有一个能成功。
        if (seq->compare_exchange_weak(before, before + 1,
                                      std::memory_order_release,
                                      std::memory_order_acquire)) {
          break;
        }
      }
      std::memcpy(slotPtr(index), value, sizeof(T));
      // 数据必须先于序号对读者可见；最终偶数序号编码认领序号（2*(claim+1)），
      // 读者据此区分"本消息已发布"与"槽里还是旧内容"。
      std::atomic_thread_fence(std::memory_order_release);
      seq->store(2 * (claim + 1), std::memory_order_release);
    }
    void close() noexcept {
      if (mapping_ != MAP_FAILED) {
        ::munmap(mapping_, bytes_);
      }
      if (fd_ >= 0) {
        ::close(fd_);
      }
      if (owner_) {
        ::shm_unlink(name_.c_str());
      }
      mapping_ = MAP_FAILED;
      fd_ = -1;
    }
    std::string name_;
    bool owner_;
    int fd_{-1};
    void* mapping_{MAP_FAILED};
    std::size_t bytes_{0}, capacity_{0}, slot_offset_{0};
    std::uint64_t cursor_{0};
    std::mutex mutex_;
  };
}  // namespace pure::common
