#include <fcntl.h>
#include <pty.h>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>

#include "livox_driver/livox_driver.hpp"
#include "serial_driver.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::driver;
  using pure::common::SharedRingBuffer;
  std::string uniqueName(const char* suffix) {
    return "/pure_nav_test_" + std::to_string(::getpid()) + suffix;
  }
  bool until(const std::function<bool()>& predicate) {
    const auto deadline = std::chrono::steady_clock::now()
                        + std::chrono::seconds(3);
    do {
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }
  struct Pty {
    int master{-1}, slave{-1};
    char name[256]{};
    Pty() {
      if (::openpty(&master, &slave, name, nullptr, nullptr) != 0) {
        throw std::runtime_error("openpty failed");
      }
      ::fcntl(master, F_SETFL, O_NONBLOCK);
    }
    ~Pty() {
      ::close(master);
      ::close(slave);
    }
  };
  struct Child {
    pid_t pid{-1};
    ~Child() {
      if (pid > 0) {
        ::kill(pid, SIGKILL);
        ::waitpid(pid, nullptr, 0);
      }
    }
    int finish() {
      int status = 0;
      if (!until([&] { return ::waitpid(pid, &status, WNOHANG) == pid; })) {
        return -1;
      }
      pid = -1;
      return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    }
  };
  void testRing() {
    const auto name = uniqueName("_ring");
    {
      SharedRingBuffer<std::uint64_t> owner(name, 3, true);
      SharedRingBuffer<std::uint64_t> first(name, 3, false);
      SharedRingBuffer<std::uint64_t> second(name, 3, false);
      std::uint64_t value = 0, missed = 0;
      CHECK(!first.read(value));
      bool duplicateRejected = false;
      try {
        SharedRingBuffer<std::uint64_t> duplicate(name, 3, true);
      } catch (const std::exception&) {
        duplicateRejected = true;
      }
      CHECK(duplicateRejected);
      bool abiRejected = false;
      try {
        SharedRingBuffer<std::uint32_t> wrong(name, 3, false);
      } catch (const std::exception&) {
        abiRejected = true;
      }
      CHECK(abiRejected);
      Child child;
      child.pid = ::fork();
      if (child.pid == 0) {
        try {
          SharedRingBuffer<std::uint64_t> writer(name, 3, false);
          for (std::uint64_t i = 1; i <= 5; ++i) {
            writer.write(i);
          }
          ::_exit(0);
        } catch (...) {
          ::_exit(1);
        }
      }
      CHECK(child.pid > 0);
      CHECK(child.finish() == 0);
      CHECK(first.read(value, &missed));
      CHECK(value == 3 && missed == 2);
      CHECK(second.read(value, &missed));
      CHECK(value == 3 && missed == 2);
      CHECK(first.read(value) && value == 4);
      CHECK(first.read(value) && value == 5);
      CHECK(!first.read(value));
    }
    const int fd = ::shm_open(name.c_str(), O_RDWR, 0600);
    CHECK(fd == -1 && errno == ENOENT);
    if (fd >= 0) {
      ::close(fd);
    }
  }
  void testUnpublishedClaim() {
    const auto name = uniqueName("_hole");
    SharedRingBuffer<std::uint64_t> owner(name, 2, true);
    SharedRingBuffer<std::uint64_t> reader(name, 2, false);
    // 模拟写者在认领后、更新槽位前退出。v2 的写入序号紧随四个头字段。
    const int fd = ::shm_open(name.c_str(), O_RDWR, 0);
    CHECK(fd >= 0);
    const std::uint64_t claimed = 1;
    CHECK(::pwrite(fd, &claimed, sizeof(claimed), 4 * sizeof(claimed))
          == sizeof(claimed));
    ::close(fd);
    std::uint64_t value = 42, missed = 99;
    const auto start = std::chrono::steady_clock::now();
    CHECK(!reader.read(value, &missed));
    CHECK(std::chrono::steady_clock::now() - start
          < std::chrono::milliseconds(500));
    CHECK(value == 42 && missed == 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(2050));
    CHECK(!reader.read(value, &missed));
    CHECK(value == 42 && missed == 0);
    owner.write(7);
    CHECK(reader.read(value, &missed));
    CHECK(value == 7 && missed == 1);
    owner.write(8);
    CHECK(reader.read(value, &missed));
    CHECK(value == 8 && missed == 0);
  }
  void testConcurrentWriters() {
    const auto name = uniqueName("_writers");
    SharedRingBuffer<std::uint64_t> owner(name, 256, true);
    Child child;
    child.pid = ::fork();
    if (child.pid == 0) {
      try {
        SharedRingBuffer<std::uint64_t> writer(name, 256, false);
        for (std::uint64_t i = 0; i < 100; ++i) {
          writer.write(i);
        }
        ::_exit(0);
      } catch (...) {
        ::_exit(1);
      }
    }
    CHECK(child.pid > 0);
    for (std::uint64_t i = 1000; i < 1100; ++i) {
      owner.write(i);
    }
    CHECK(child.finish() == 0);
    std::array<bool, 200> seen{};
    std::uint64_t value = 0;
    unsigned count = 0;
    while (owner.read(value)) {
      const auto index = value >= 1000 ? value - 900 : value;
      CHECK(index < seen.size());
      if (index < seen.size()) {
        CHECK(!seen[index]);
        seen[index] = true;
      }
      ++count;
    }
    CHECK(count == 200);
  }
  void testFactory() {
    static_assert(std::is_base_of_v<pure::core::IProduct, pure::core::IDriver>);
    static_assert(!std::is_abstract_v<LivoxDriver>);
    static_assert(!std::is_abstract_v<SerialDriver>);
    LivoxConfig config;
    config.config_path = "config/driver/livox_mid360.json";
    config.shm_name = uniqueName("_livox");
    config.shm_capacity = 8;
    LivoxDriverFactory factory(
        [config] { return std::make_unique<LivoxDriver>(config); });
    const pure::core::IFactory& abstractFactory = factory;
    auto product = abstractFactory.createProduct();
    auto* driver = dynamic_cast<pure::core::IDriver*>(product.get());
    CHECK(driver != nullptr);
    CHECK(driver->module() == pure::core::DriverModule::kLivox);
    CHECK(!driver->running());
    CHECK(driver->getFreq() == 0);
    product->init();
    SharedRingBuffer<LivoxMessage> reader(config.shm_name, config.shm_capacity,
                                          false);
    LivoxMessage message{};
    CHECK(!reader.read(message));
#ifndef PURE_NAV_HAS_LIVOX_SDK2
    bool failed = false;
    try {
      driver->start();
    } catch (const std::exception&) {
      failed = true;
    }
    CHECK(failed && !driver->running());
#endif
    driver->stop();
    driver->stop();
  }
  void testSerial() {
    Pty pty;
    SerialConfig config;
    config.device = pty.name;
    config.shmName = uniqueName("_serial");
    config.capacity = 8;
    SerialDriverFactory factory(
        [config] { return std::make_unique<SerialDriver>(config); });
    auto driver = factory.createTypedProduct();
    bool failed = false;
    try {
      driver->start();
    } catch (const std::logic_error&) {
      failed = true;
    }
    CHECK(failed);
    driver->init();
    SharedRingBuffer<SerialMessage> rx(config.shmName, config.capacity, false);
    SharedRingBuffer<SerialMessage> tx(config.shmName + "_tx", config.capacity,
                                       false);
    driver->start();
    driver->start();
    SerialMessage message{};
    CHECK(::write(pty.master, "abc", 3) == 3);
    CHECK(until([&] { return rx.read(message); }));
    CHECK(message.size == 3
          && std::memcmp(message.bytes.data(), "abc", 3) == 0);
    CHECK(message.timestampNs > 0);
    CHECK(::write(pty.master, "def", 3) == 3);
    CHECK(until([&] { return rx.read(message); }));
    CHECK(driver->getFreq() > 0);
    message.size = 3;
    std::memcpy(message.bytes.data(), "xyz", 3);
    tx.write(message);
    char output[8]{};
    CHECK(
        until([&] { return ::read(pty.master, output, sizeof(output)) == 3; }));
    CHECK(std::memcmp(output, "xyz", 3) == 0);
    driver->stop();
    driver->stop();
    CHECK(!driver->running() && driver->getFreq() == 0);
    driver->start();
    CHECK(driver->running());
    // 伪终端主端断开等价于串口拔出，应使驱动退出且可被主进程检测。
    ::close(pty.master);
    pty.master = -1;
    CHECK(until([&] { return !driver->running(); }));
    driver->stop();
  }
  void testProcess(const std::string& executable) {
    Pty pty;
    const auto name = uniqueName("_process");
    const auto config_path = std::filesystem::temp_directory_path()
                           / ("pure-nav-driver-" + std::to_string(::getpid())
                              + ".yaml");
    std::ofstream(config_path) << "modules: [serial]\n";

    Child child;
    child.pid = ::fork();
    if (child.pid == 0) {
      ::close(pty.master);
      ::close(pty.slave);
      ::execl(executable.c_str(), executable.c_str(), "--config",
              config_path.c_str(), "--serial", pty.name, "--serial-shm",
              name.c_str(), nullptr);
      ::_exit(127);
    }
    CHECK(child.pid > 0);
    std::unique_ptr<SharedRingBuffer<SerialMessage>> rx;
    CHECK(until([&] {
      try {
        rx = std::make_unique<SharedRingBuffer<SerialMessage>>(name, 256,
                                                               false);
      } catch (const std::exception&) {
        return false;
      }
      return true;
    }));
    if (rx) {
      SerialMessage message{};
      CHECK(::write(pty.master, "app", 3) == 3);
      CHECK(until([&] { return rx->read(message); }));
      CHECK(message.size == 3
            && std::memcmp(message.bytes.data(), "app", 3) == 0);
    }
    CHECK(::kill(child.pid, SIGTERM) == 0);
    CHECK(child.finish() == 0);
    std::filesystem::remove(config_path);
    const int fd = ::shm_open(name.c_str(), O_RDWR, 0600);
    CHECK(fd == -1 && errno == ENOENT);
    if (fd >= 0) {
      ::close(fd);
    }
  }
}  // namespace
int main(int argc, char** argv) {
  pure_nav_test::run("shared_ring_cross_process_broadcast", testRing);
  pure_nav_test::run("shared_ring_unpublished_claim", testUnpublishedClaim);
  pure_nav_test::run("shared_ring_concurrent_writers", testConcurrentWriters);
  pure_nav_test::run("driver_factory_lifecycle", testFactory);
  pure_nav_test::run("serial_bidirectional_pty", testSerial);
  if (argc == 2) {
    try {
      testProcess(argv[1]);
    } catch (const std::exception& error) {
      CHECK(false);
      std::cerr << error.what() << '\n';
    }
  } else {
    CHECK(false);
  }
  return pure_nav_test::summary();
}
