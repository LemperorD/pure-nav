#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

#include "driver_monitor.hpp"

namespace {
  namespace d = pure::driver;
  namespace ui = d::test_ui;
  using Ring = pure::common::SharedRingBuffer<d::LivoxMessage>;

  void check(bool condition, const char* message) {
    if (!condition) {
      throw std::runtime_error(message);
    }
  }

  d::LivoxMessage point(uint8_t frame) {
    d::LivoxMessage message;
    auto& packet = message.packet;
    packet.data_type = d::kDataTypeCartesianHigh;
    packet.dot_num = 1;
    packet.data_len = 14;
    packet.frame_cnt = frame;
    packet.timestamp_ns = 1000000ull * (1 + frame);
    packet.handle = 1;
    const int32_t xyz[] = {1000, -2000, 3000};
    std::memcpy(packet.payload, xyz, sizeof(xyz));
    packet.payload[12] = 100;
    return message;
  }

  d::LivoxMessage imu(uint64_t stamp = 1) {
    d::LivoxMessage message;
    message.kind = d::LivoxMessageKind::kImuSample;
    message.imu.timestamp_ns = stamp;
    message.imu.acc_z = 9.81;
    message.imu.gyro_x = .1;
    return message;
  }

  void readerTests(d::LivoxConfig config) {
    config.shm_name += "_reader";
    config.shm_capacity = 8;
    {
      ui::DriverMonitor absent(config);
      absent.poll();
      check(!absent.snapshot().attached && !absent.snapshot().error.empty(),
            "missing ring must not be created by consumer");
    }
    Ring producer(config.shm_name, config.shm_capacity, true);
    {
      ui::DriverMonitor monitor(config);
      monitor.poll();
      check(monitor.snapshot().attached && monitor.snapshot().messages == 0,
            "empty ring must not imply data received");
      producer.write(point(0));
      producer.write(imu(20));
      producer.write(point(1));
      monitor.poll();
      auto state = monitor.snapshot();
      check(state.messages == 3 && state.packets == 2 && state.samples == 1
                && state.frames == 1 && state.cloud.size() == 1,
            "shared memory stream not consumed/assembled");
      const auto& p = state.cloud.points[0];
      check(std::abs(p.x - 1) < 1e-5 && std::abs(p.y + 2) < 1e-5
                && std::abs(p.z - 3) < 1e-5 && p.intensity == 100,
            "point units or axes corrupted");
      check(state.imu.acc_z == imu().imu.acc_z
                && state.imu.gyro_x == imu().imu.gyro_x,
            "IMU values corrupted");
      check(state.last_point != ui::Clock::time_point{}
                && state.last_imu != ui::Clock::time_point{},
            "no receipt timestamps");
      monitor.poll();
      check(monitor.snapshot().messages == 3,
            "empty ring replayed old samples");
      for (int i = 0; i < 24; ++i) {
        producer.write(imu(100 + i));
      }
      monitor.poll();
      check(monitor.snapshot().missed == 16, "ring overwrite was not counted");
      auto bad = point(2);
      bad.packet.data_len = sizeof(bad.packet.payload) + 1;
      producer.write(bad);
      bad = imu();
      bad.imu.acc_x = std::numeric_limits<float>::quiet_NaN();
      producer.write(bad);
      bad.kind = static_cast<d::LivoxMessageKind>(99);
      producer.write(bad);
      producer.write(imu(1));
      monitor.poll();
      state = monitor.snapshot();
      check(state.invalid == 3 && state.time_rewinds == 1,
            "malformed messages or timestamp rewind not detected");
      for (int batch = 0; batch < 150; ++batch) {
        for (int i = 0; i < 8; ++i) {
          producer.write(imu(1000 + batch * 8 + i));
        }
        monitor.poll();
      }
      check(monitor.snapshot().history.size() == 1000,
            "IMU history is unbounded");
      // 读取游标独立；新消费者不能被之前的消费者耗尽。
      ui::DriverMonitor second(config);
      second.poll();
      check(second.snapshot().samples == 8,
            "consumer stole other reader's data");
    }
    Ring still_exists(config.shm_name, config.shm_capacity, false);
  }

  void processTest(const std::string& binary, const d::LivoxConfig& config,
                   bool visual, bool publish) {
    Ring producer(config.shm_name, config.shm_capacity, true);
    const auto yaml = std::filesystem::temp_directory_path()
                    / ("pure-nav-driver-ui-" + std::to_string(getpid())
                       + ".yaml");
    auto image = yaml;
    image.replace_extension(".png");
    struct Cleanup {
      std::filesystem::path path;
      ~Cleanup() {
        std::filesystem::remove(path);
      }
    } cleanup{yaml};
    std::ofstream(yaml) << "version: 1\nsdk_config: " << config.config_path
                        << "\nshm_name: " << config.shm_name
                        << "\nshm_capacity: " << config.shm_capacity
                        << "\npoint_cloud: true\nimu: true\nverbose: false\n";
    const auto pid = fork();
    check(pid >= 0, "fork failed");
    if (pid == 0) {
      if (visual) {
        execl(binary.c_str(), binary.c_str(), "--modules", "livox", "--config",
              yaml.c_str(), "--duration", "1.5", "--screenshot", image.c_str(),
              static_cast<char*>(nullptr));
      } else {
        execl(binary.c_str(), binary.c_str(), "--modules", "livox", "--config",
              yaml.c_str(), "--headless", "--duration", "0.8",
              static_cast<char*>(nullptr));
      }
      _exit(127);
    }
    struct ChildCleanup {
      pid_t pid;
      ~ChildCleanup() {
        if (pid > 0) {
          kill(pid, SIGKILL);
          waitpid(pid, nullptr, 0);
        }
      }
    } child{pid};
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    for (int i = 0; i < 25 && publish; ++i) {
      producer.write(point(i));
      producer.write(imu(1 + i));
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto deadline = ui::Clock::now() + std::chrono::seconds(8);
    int status = 0;
    while (waitpid(pid, &status, WNOHANG) == 0) {
      check(ui::Clock::now() < deadline, "UI process did not stop");
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    child.pid = -1;
    check(WIFEXITED(status) && WEXITSTATUS(status) == (publish ? 0 : 1),
          "UI process exit status did not reflect received data");
    if (visual) {
      check(std::filesystem::is_regular_file(image)
                && std::filesystem::file_size(image) > 100,
            "visual UI did not render a screenshot");
      std::cout << "UI screenshot: " << image << '\n';
    }
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    auto config = d::loadLivoxConfig();
    config.shm_name = "/pure_nav_ui_test_" + std::to_string(getpid());
    config.shm_capacity = 8;
    readerTests(config);
    if (argc >= 2) {
      processTest(argv[1], config,
                  argc >= 3 && std::string(argv[2]) == "--visual", true);
      processTest(argv[1], config, false, false);
    }
    std::cout << "driver monitor shared-memory tests passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
