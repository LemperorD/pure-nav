#pragma once

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <type_traits>
#include <utility>

namespace pure::common {

  /// @brief POSIX 共享内存广播环（v1，flock 有锁实现，仅保留用于基准 A/B
  /// 对比）。
  /// @details 生产代码请使用 shared_ring_buffer.hpp 中的无锁 seqlock 实现。
  /// @tparam T 无指针、固定布局且可平凡复制的消息；所有进程须使用同一消息版本。
  template <typename T>
  class SharedRingBufferFlock {
    static_assert(std::is_trivially_copyable_v<T>
                  && std::is_standard_layout_v<T>);
    struct Header {
      std::uint64_t magic, version, elementSize, capacity, sequence;
    };
    static constexpr std::uint64_t kMagic = 0x5055524552494e47ULL;

    class Lock {
    public:
      explicit Lock(int fd) : fd_(fd) {
        while (::flock(fd_, LOCK_EX) != 0) {
          if (errno != EINTR) {
            throw std::system_error(errno, std::generic_category(),
                                    "ring lock");
          }
        }
      }
      ~Lock() {
        ::flock(fd_, LOCK_UN);
      }

    private:
      int fd_;
    };

  public:
    /// @brief 创建专属环或连接已有环；所有者析构时解除名称，不影响已连接映射。
    /// @param name 以 / 开头且不含其他 / 的名称。
    /// @param capacity 固定消息槽数，创建与连接双方必须一致。
    /// @param create true 使用排他创建；同名存量环不会被重置。
    /// @throws std::exception 名称、容量、消息布局不合法或系统调用失败。
    SharedRingBufferFlock(std::string name, std::size_t capacity, bool create)
        : name_(std::move(name)), owner_(create) {
      if (name_.size() < 2 || name_[0] != '/'
          || name_.find('/', 1) != std::string::npos || name_.size() > 240
          || capacity == 0
          || capacity
                 > (std::numeric_limits<std::size_t>::max() - sizeof(Header))
                       / sizeof(T)) {
        throw std::invalid_argument("invalid shared ring name or capacity");
      }
      bytes_ = sizeof(Header) + capacity * sizeof(T);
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
        Lock lock(fd_);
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
        Header header{};
        if (create) {
          header = {kMagic, 1, sizeof(T), capacity, 0};
          std::memcpy(mapping_, &header, sizeof(header));
        } else {
          std::memcpy(&header, mapping_, sizeof(header));
          if (header.magic != kMagic || header.version != 1
              || header.elementSize != sizeof(T)
              || header.capacity != capacity) {
            throw std::runtime_error("shared ring ABI mismatch");
          }
        }
        capacity_ = capacity;
        cursor_ = header.sequence > capacity ? header.sequence - capacity : 0;
      } catch (...) {
        close();
        throw;
      }
    }
    /// @brief 释放映射；所有者解除名称，异常退出残留需由运维清理。
    ~SharedRingBufferFlock() {
      close();
    }
    SharedRingBufferFlock(const SharedRingBufferFlock&) = delete;
    SharedRingBufferFlock& operator=(const SharedRingBufferFlock&) = delete;

    /// @brief 发布固定大小样本，覆盖最旧槽；线程和进程之间串行化。
    /// @param value 不包含进程私有指针的消息。
    void write(const T& value) {
      std::lock_guard<std::mutex> local(mutex_);
      Lock lock(fd_);
      auto header = readHeader();
      auto* slot = static_cast<unsigned char*>(mapping_) + sizeof(Header)
                 + (header.sequence % capacity_) * sizeof(T);
      std::memcpy(slot, &value, sizeof(T));
      ++header.sequence;
      // 序号在数据拷贝后提交，读取者不会观察到半条消息。
      std::memcpy(mapping_, &header, sizeof(header));
    }
    /// @brief 读取本连接的下一条样本；慢消费者跳过被覆盖的数据。
    /// @param value 接收消息的进程内对象。
    /// @param missed 可选输出本次跳过的样本数。
    /// @return 当前有消息返回 true，空环返回 false。
    bool read(T& value, std::uint64_t* missed = nullptr) {
      std::lock_guard<std::mutex> local(mutex_);
      Lock lock(fd_);
      const auto header = readHeader();
      const auto oldest = header.sequence > capacity_
                            ? header.sequence - capacity_
                            : 0;
      if (missed) {
        *missed = cursor_ < oldest ? oldest - cursor_ : 0;
      }
      if (cursor_ < oldest) {
        cursor_ = oldest;
      }
      if (cursor_ >= header.sequence) {
        return false;
      }
      const auto* slot = static_cast<const unsigned char*>(mapping_)
                       + sizeof(Header) + (cursor_ % capacity_) * sizeof(T);
      std::memcpy(&value, slot, sizeof(T));
      ++cursor_;
      return true;
    }
    /// @brief 返回命名共享内存名称。
    const std::string& name() const noexcept {
      return name_;
    }

  private:
    Header readHeader() const {
      Header header{};
      std::memcpy(&header, mapping_, sizeof(header));
      return header;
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
    std::size_t bytes_{0}, capacity_{0};
    std::uint64_t cursor_{0};
    std::mutex mutex_;
  };
}  // namespace pure::common
