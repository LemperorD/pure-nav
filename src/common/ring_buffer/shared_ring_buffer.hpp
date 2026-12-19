#pragma once

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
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

  /// @brief POSIX 共享内存广播环（v2，逐槽 seqlock）；每个连接维护独立读取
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
  /// 多写者可并发发布，读者按认领顺序消费、每连接独立游标、慢消费者
  /// 跳过被覆盖的消息并报告 missed、排他创建拒绝同名对象、连接校验布局。
  ///
  /// 崩溃语义：写者在"认领槽位后、发布前"崩溃会留下一个空洞（奇数序号或
  /// 旧序号槽），读者轮询超时后跳过该槽，其他槽不受影响——与 v1 的
  /// "异常中断的消息写入不保证可恢复，应废弃该会话"一致，但不再阻塞整环。
  ///
  /// 原子性前提：std::atomic<uint64_t> 在共享内存映射上无锁可用（x86-64 /
  /// aarch64 均满足，锁自由类型无构造副作用）；mmap 基址页对齐保证原子对齐。
  template <typename T>
  class SharedRingBuffer {
    static_assert(std::is_trivially_copyable_v<T>
                  && std::is_standard_layout_v<T>);
    static_assert(sizeof(std::uint64_t) == 8, "uint64_t must be 8 bytes");
    // 共享内存里按 std::atomic 使用：锁自由类型的原子没有构造副作用，
    // mmap 基址页对齐保证原子对齐；x86-64 / aarch64 均满足。
    static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
                  "lock-free 64-bit atomics required");

    static constexpr std::uint64_t kMagic = 0x5055524552494e47ULL;
    static constexpr std::uint64_t kVersion = 2;
    static constexpr std::size_t kWriteIndexOffset = 32;
    static constexpr std::size_t kSeqOffset = 40;
    // 读者跨轮询累计等待时间，写者在槽位冲突时有界重试。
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
          || capacity > (std::numeric_limits<std::size_t>::max() - kSeqOffset
                         - (alignof(T) - 1))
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
        struct stat status{};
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
          if (magic != kMagic || version != kVersion || element != sizeof(T)
              || cap != capacity) {
            throw std::runtime_error(
                "shared ring ABI mismatch: wrong version, element size or "
                "capacity");
          }
        }
        capacity_ = capacity;
        const auto written = loadWriteIndex();
        cursor_ = written > capacity ? written - capacity : 0;
        next_expected_ = cursor_;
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

    /// @brief 发布固定大小样本，覆盖最旧槽；同一连接串行化。
    /// @throws std::runtime_error 槽持续占用超时，需检查写者并重建会话。
    /// @param value 不包含进程私有指针的消息。
    void write(const T& value) {
      std::lock_guard<std::mutex> local(mutex_);
      // 认领写入序号：不同槽的写者可独立完成。
      const std::uint64_t claim = writeIndexPtr()->fetch_add(
          1, std::memory_order_relaxed);
      writeAt(claim, &value);
    }
    /// @brief 轮询下一条已发布样本，不等待其他连接完成写入。
    /// @param value 仅成功时更新的进程内对象。
    /// @param missed 成功时返回自上次成功读取后跳过的数量，失败时置零。
    /// @return 空环、尚未发布或复制期间被覆盖时返回 false，可再次轮询。
    bool read(T& value, std::uint64_t* missed = nullptr) {
      std::lock_guard<std::mutex> local(mutex_);
      if (missed) {
        *missed = 0;
      }
      const auto written = loadWriteIndex();
      const auto oldest = written > capacity_ ? written - capacity_ : 0;
      if (cursor_ < oldest) {
        cursor_ = oldest;
        waiting_ = false;
      }
      if (cursor_ >= written) {
        return false;
      }
      const auto index = cursor_ % capacity_;
      auto* seq = sequencePtr() + index;
      const auto expected = 2 * (cursor_ + 1);
      const auto before = seq->load(std::memory_order_acquire);
      if (before != expected) {
        // 未发布不阻塞串口或 UI。只有同一槽持续无进展才跳过空洞。
        const auto now = std::chrono::steady_clock::now();
        if (!waiting_ || before != last_seen_) {
          waiting_ = true;
          last_seen_ = before;
          deadline_ = now + kReaderWaitBudget;
        } else if (now >= deadline_) {
          ++cursor_;
          waiting_ = false;
        }
        return false;
      }
      waiting_ = false;
      // 串口复用上次发送的对象，校验失败时不能让半条消息改变发送长度。
      std::array<unsigned char, sizeof(T)> snapshot;
      copyPayload<false>(index, snapshot.data());
      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq->load(std::memory_order_relaxed) != expected) {
        return false;
      }
      std::memcpy(&value, snapshot.data(), sizeof(T));
      if (missed) {
        *missed = cursor_ - next_expected_;
      }
      next_expected_ = ++cursor_;
      return true;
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
      auto* header = static_cast<std::uint64_t*>(mapping_);
      header[1] = version;
      header[2] = element;
      header[3] = capacity;
      // 最后发布魔数，避免连接方在初始化窗口读到部分头部。
      __atomic_store_n(header, magic, __ATOMIC_RELEASE);
    }
    void readFixed(std::uint64_t& magic, std::uint64_t& version,
                   std::uint64_t& element, std::uint64_t& capacity) const {
      auto* header = static_cast<std::uint64_t*>(mapping_);
      magic = __atomic_load_n(header, __ATOMIC_ACQUIRE);
      if (!magic) {
        throw std::runtime_error("shared ring size mismatch or not ready");
      }
      version = header[1];
      element = header[2];
      capacity = header[3];
    }
    // 读写可能重叠，普通 memcpy 即使事后校验序号也会产生数据竞争。
    // 共享端按自然对齐的字访问；非整字长度的消息用字节保持原布局。
    template <bool Write, typename Byte>
    void copyPayload(std::size_t index, Byte* local) {
      using Word =
          std::conditional_t<sizeof(T) % 8 == 0, std::uint64_t, unsigned char>;
      auto* shared = static_cast<Word*>(slotPtr(index));
      for (std::size_t i = 0; i < sizeof(T) / sizeof(Word); ++i) {
        Word word;
        if constexpr (Write) {
          std::memcpy(&word, local + i * sizeof(Word), sizeof(Word));
          __atomic_store_n(shared + i, word, __ATOMIC_RELAXED);
        } else {
          word = __atomic_load_n(shared + i, __ATOMIC_RELAXED);
          std::memcpy(local + i * sizeof(Word), &word, sizeof(Word));
        }
      }
    }
    void writeAt(std::uint64_t claim, const T* value) {
      const auto index = claim % capacity_;
      auto* seq = sequencePtr() + index;
      int spins = 0;
      const auto deadline = std::chrono::steady_clock::now()
                          + kWriterWaitBudget;
      for (;;) {
        auto before = seq->load(std::memory_order_acquire);
        // 认领后被抢占的写者可能已落后整圈，不能覆盖更新的发布。
        if (before >= 2 * (claim + 1)) {
          return;
        }
        if ((before & 1) != 0) {
          // 不能抢占仍可能恢复的写者，也不能在所有槽损坏时无限认领。
          if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("shared ring writer timeout");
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
        if (seq->compare_exchange_weak(before, 2 * claim + 1,
                                       std::memory_order_acq_rel,
                                       std::memory_order_acquire)) {
          break;
        }
      }
      // 与读侧 acquire 栅栏配对，读到新数据时也必须能看到写入中标记。
      std::atomic_thread_fence(std::memory_order_release);
      copyPayload<true>(index, reinterpret_cast<const unsigned char*>(value));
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
    // 仅成功交付才推进，确保轮询返回 false 时不丢失缺口计数。
    std::uint64_t next_expected_{0};
    bool waiting_{false};
    std::uint64_t last_seen_{0};
    std::chrono::steady_clock::time_point deadline_{};
    std::mutex mutex_;
  };
}  // namespace pure::common
