#include "hik_driver/hik_shared_memory.hpp"

#include <fcntl.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <mutex>
#include <stdexcept>
#include <system_error>

namespace pure::driver {
  namespace {
    constexpr uint64_t kMagic = 0x5055524548494b31ULL;
    struct Header {
      uint64_t magic, version, max_bytes, sequence;
      HikFrameInfo info;
    };
    class Lock {
    public:
      explicit Lock(int fd) : fd_(fd) {
        while (flock(fd_, LOCK_EX) != 0) {
          if (errno != EINTR) {
            throw std::system_error(errno, std::generic_category(),
                                    "image lock");
          }
        }
      }
      ~Lock() {
        flock(fd_, LOCK_UN);
      }

    private:
      int fd_;
    };
    void validate(const HikFrameInfo& info, std::size_t max_bytes) {
      const uint64_t stride = static_cast<uint64_t>(info.width) * 3;
      if (!info.width || !info.height || stride != info.stride
          || stride * info.height != info.data_size
          || info.data_size > max_bytes) {
        throw std::invalid_argument("invalid or oversized Hik RGB8 frame");
      }
    }
  }  // namespace

  struct HikSharedMemory::Impl {
    std::string name;
    bool owner{false};
    int fd{-1};
    void* mapping{MAP_FAILED};
    std::size_t bytes{0}, max_bytes{0};
    uint64_t cursor{0};
    std::mutex mutex;
    ~Impl() {
      if (mapping != MAP_FAILED) {
        munmap(mapping, bytes);
      }
      if (fd >= 0) {
        close(fd);
      }
      if (owner) {
        shm_unlink(name.c_str());
      }
    }
  };
  HikSharedMemory::HikSharedMemory(std::string name, std::size_t max_bytes,
                                   bool create)
      : impl_(std::make_unique<Impl>()) {
    if (name.size() < 2 || name.front() != '/'
        || name.find('/', 1) != std::string::npos || name.size() > 240
        || max_bytes == 0 || max_bytes > 128 * 1024 * 1024) {
      throw std::invalid_argument("invalid Hik shared memory name or capacity");
    }
    auto& s = *impl_;
    s.name = std::move(name);
    s.max_bytes = max_bytes;
    s.bytes = sizeof(Header) + max_bytes;
    s.fd = shm_open(s.name.c_str(),
                    O_RDWR | O_CLOEXEC | (create ? O_CREAT | O_EXCL : 0), 0600);
    if (s.fd < 0) {
      throw std::system_error(errno, std::generic_category(),
                              "shm_open " + s.name);
    }
    // 只有成功排他创建者能 unlink；失败不能删除其他进程的对象。
    s.owner = create;
    Lock lock(s.fd);
    if (create) {
      const int result = posix_fallocate(s.fd, 0, s.bytes);
      if (result != 0) {
        throw std::system_error(result, std::generic_category(),
                                "allocate Hik /dev/shm buffer");
      }
    }
    struct stat status{};
    if (fstat(s.fd, &status) != 0
        || static_cast<std::size_t>(status.st_size) != s.bytes) {
      throw std::runtime_error("Hik shared memory size mismatch or not ready");
    }
    s.mapping = mmap(nullptr, s.bytes, PROT_READ | PROT_WRITE, MAP_SHARED, s.fd,
                     0);
    if (s.mapping == MAP_FAILED) {
      throw std::system_error(errno, std::generic_category(), "mmap Hik image");
    }
    Header header{};
    if (create) {
      header = {kMagic, 1, max_bytes, 0, {}};
      std::memcpy(s.mapping, &header, sizeof(header));
    } else {
      std::memcpy(&header, s.mapping, sizeof(header));
      if (header.magic != kMagic || header.version != 1
          || header.max_bytes != max_bytes) {
        throw std::runtime_error("Hik shared memory ABI mismatch");
      }
    }
  }
  HikSharedMemory::~HikSharedMemory() = default;
  void HikSharedMemory::write(const HikFrameInfo& info, const uint8_t* pixels) {
    auto& s = *impl_;
    if (!s.owner || !pixels) {
      throw std::logic_error("Hik image write requires owner and pixels");
    }
    validate(info, s.max_bytes);
    std::lock_guard<std::mutex> local(s.mutex);
    Lock lock(s.fd);
    Header header;
    std::memcpy(&header, s.mapping, sizeof(header));
    std::memcpy(static_cast<uint8_t*>(s.mapping) + sizeof(Header), pixels,
                info.data_size);
    header.info = info;
    ++header.sequence;
    std::memcpy(s.mapping, &header, sizeof(header));
  }
  bool HikSharedMemory::read(HikFrame& frame, uint64_t* missed) {
    auto& s = *impl_;
    std::lock_guard<std::mutex> local(s.mutex);
    Lock lock(s.fd);
    Header header;
    std::memcpy(&header, s.mapping, sizeof(header));
    if (missed) {
      *missed = 0;
    }
    if (header.sequence == s.cursor) {
      return false;
    }
    validate(header.info, s.max_bytes);
    frame.pixels.resize(header.info.data_size);
    std::memcpy(frame.pixels.data(),
                static_cast<uint8_t*>(s.mapping) + sizeof(Header),
                header.info.data_size);
    frame.info = header.info;
    frame.sequence = header.sequence;
    if (missed) {
      *missed = header.sequence - s.cursor - 1;
    }
    s.cursor = header.sequence;
    return true;
  }
}  // namespace pure::driver
