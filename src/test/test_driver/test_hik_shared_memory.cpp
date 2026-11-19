#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <iostream>
#include <stdexcept>

#include "camera_monitor.hpp"

namespace {
  namespace d = pure::driver;
  void check(bool ok, const char* message) {
    if (!ok) {
      throw std::runtime_error(message);
    }
  }
  template <class F>
  void rejects(F f) {
    bool rejected = false;
    try {
      f();
    } catch (const std::exception&) {
      rejected = true;
    }
    check(rejected, "expected rejection");
  }
}  // namespace
int main() {
  try {
    auto config = d::loadHikConfig();
    config.validate();
    auto bad = config;
    bad.gain = -1;
    rejects([&] { bad.validate(); });
    bad = config;
    bad.device_index = 256;
    rejects([&] { bad.validate(); });
    bad = config;
    bad.timeout_ms = 0;
    rejects([&] { bad.validate(); });
    bad = config;
    bad.shm_name = "invalid";
    rejects([&] { bad.validate(); });
    d::HikDriverFactory factory;
    auto driver = factory.createTypedProduct();
    check(driver->module() == pure::core::DriverModule::kHik
              && !driver->running() && driver->getFreq() == 0,
          "factory contract");
    rejects([&] { driver->start(); });
    driver->stop();
    driver->stop();

    config.shm_name = "/pure_nav_hik_test_" + std::to_string(getpid());
    config.max_frame_bytes = 4096;
    rejects([&] { d::HikSharedMemory missing(config.shm_name, 4096, false); });
    {
      d::HikSharedMemory writer(config.shm_name, 4096, true);
      rejects(
          [&] { d::HikSharedMemory duplicate(config.shm_name, 4096, true); });
      rejects(
          [&] { d::HikSharedMemory mismatch(config.shm_name, 1024, false); });
      d::HikSharedMemory reader(config.shm_name, 4096, false);
      d::HikFrame out;
      check(!reader.read(out), "empty mailbox reported an image");
      d::HikFrameInfo info;
      info.width = 5;
      info.height = 3;
      info.stride = 15;
      info.data_size = 45;
      info.timestamp_ns = 123;
      info.device_ticks = 7;
      info.frame_number = 1;
      std::vector<uint8_t> pixels(45);
      for (unsigned i = 0; i < pixels.size(); ++i) {
        pixels[i] = i;
      }
      writer.write(info, pixels.data());
      uint64_t missed = 99;
      check(reader.read(out, &missed) && missed == 0 && out.pixels == pixels
                && out.info.stride == 15 && out.info.device_ticks == 7
                && out.sequence == 1,
            "RGB8 pixels or metadata changed through shared memory");
      check(!reader.read(out), "same frame replayed");
      info.stride = 16;
      rejects([&] { writer.write(info, pixels.data()); });
      info.stride = 15;
      info.data_size = 5000;
      rejects([&] { writer.write(info, pixels.data()); });
      info.data_size = 45;
      rejects([&] { reader.write(info, pixels.data()); });
      for (int i = 0; i < 3; ++i) {
        writer.write(info, pixels.data());
      }
      check(reader.read(out, &missed) && missed == 2,
            "latest-frame skip count");
      {
        d::test_ui::CameraMonitor monitor(config);
        monitor.poll();
        const auto state = monitor.snapshot();
        check(state.attached && state.frames == 1
                  && state.image->pixels == pixels && state.missed == 3,
              "camera monitor did not consume shared memory");
      }
      d::HikSharedMemory second(config.shm_name, 4096, false);
      check(second.read(out), "consumer stole frame or unlinked mailbox");
      // 子进程发布完整图像，父进程逐字节验证，游标互不影响。
      const auto child = fork();
      check(child >= 0, "fork failed");
      if (child == 0) {
        info.frame_number = 99;
        std::fill(pixels.begin(), pixels.end(), 231);
        writer.write(info, pixels.data());
        _exit(0);
      }
      int status = 0;
      check(waitpid(child, &status, 0) == child && WIFEXITED(status)
                && WEXITSTATUS(status) == 0,
            "producer child failed");
      check(reader.read(out) && out.info.frame_number == 99
                && std::all_of(out.pixels.begin(), out.pixels.end(),
                               [](auto v) { return v == 231; }),
            "cross-process frame transfer");
    }
    rejects([&] { d::HikSharedMemory released(config.shm_name, 4096, false); });
    std::cout << "Hik shared memory and factory tests passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
