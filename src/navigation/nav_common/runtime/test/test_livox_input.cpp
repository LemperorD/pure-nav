#include "nav_common/runtime/livox_input.hpp"
#include "nav_common/runtime/navigation_runtime.hpp"
#include "livox_driver/livox_types.hpp"
#include "shared_ring_buffer.hpp"
#include <sys/wait.h>
#include <unistd.h>
#include <signal.h>
#include <cstring>
#include <fstream>
#include <iostream>
#include <thread>
#include <yaml-cpp/yaml.h>

using namespace pure;
namespace {
void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
using Ring = common::SharedRingBuffer<driver::LivoxMessage>;
constexpr uint64_t epoch = 5000000000ULL;
void feed(Ring& ring, int packets, bool gap = false) {
  for (int i = -1; i <= packets / 5 + 1; ++i) {
    driver::LivoxMessage m;
    m.kind = driver::LivoxMessageKind::kImuSample;
    m.imu.timestamp_ns = epoch + i * int64_t(5000000);
    m.imu.acc_z = driver::kLivoxGravity;
    ring.write(m);
  }
  for (int n = 0; n < packets; ++n) {
    driver::LivoxMessage m;
    auto& p = m.packet;
    p.timestamp_ns = epoch + n * 1000000ULL;
    p.time_interval = 9500; p.dot_num = 96;
    p.handle = 123; p.data_type = driver::kDataTypeCartesianHigh;
    p.data_len = 96 * 14;
    // frame_cnt 固定，udp_cnt 仍可重置；正常流不能被误判为每帧都丢包。
    p.udp_cnt = gap ? n + (n >= 50 ? 1 : 0) : n % 100;
    for (int i = 0; i < 96; ++i) {
      int32_t xyz[3] = {3000, (i % 16 - 8) * 100, (n % 16 - 8) * 100};
      if ((n + i) % 3 == 1) std::swap(xyz[0], xyz[1]);
      if ((n + i) % 3 == 2) std::swap(xyz[0], xyz[2]);
      std::memcpy(p.payload + i * 14, xyz, 12);
      p.payload[i * 14 + 12] = 42;
    }
    ring.write(m);
  }
}
core::LocalizationInput next(app::NavigationBackend& input) {
  core::LocalizationInput result;
  for (int i = 0; i < 20; ++i)
    if (input.next(result) == app::NavigationInputStatus::kScan) return result;
  throw std::runtime_error("expected synchronized scan");
}
}
int main(int argc, char** argv) {
  const auto root = std::filesystem::temp_directory_path() / ("pure-nav-livox-input-" + std::to_string(getpid()));
  std::filesystem::create_directories(root);
  try {
    const auto name = "/pure_nav_input_" + std::to_string(getpid());
    std::ofstream(root / "sdk.json") << "{}";
    std::ofstream(root / "livox.yaml") << "version: 1\nsdk_config: sdk.json\nshm_name: " << name
      << "\nshm_capacity: 4096\npoint_cloud: true\nimu: true\nverbose: false\n";
    app::LivoxInputConfig config;
    config.driver_config = root / "livox.yaml";
    config.point_stride = 1;
    auto input = app::makeLivoxInput(config);
    core::LocalizationInput waiting;
    require(input->next(waiting) == app::NavigationInputStatus::kWaiting, "must wait for driver startup");
    Ring ring(name, 4096, true);
    feed(ring, 601);
    std::this_thread::sleep_for(std::chrono::milliseconds(110));
    auto first = next(*input);
    require(first.scan.header.frame == core::Frame::kLidar && first.scan.complete, "scan frame/completeness");
    require(first.scan.points.size() == 9600, "packet assembly lost points");
    require(first.scan.points[1].offset_ns == 10000, "per-point timing must use N-1 intervals");
    require(first.scan.points[95].offset_ns == 950000, "last point must land at packet start + time_interval");
    require(first.imu.front().header.stamp_ns <= first.scan.header.stamp_ns &&
            first.imu.back().header.stamp_ns >= first.scan.end_ns, "IMU must bracket scan");
    require(std::abs(first.imu.front().acceleration.z() - 9.80665) < 1e-5, "SI acceleration must not be converted twice");
    auto second = next(*input);
    require(second.scan.header.sequence == first.scan.header.sequence + 1 &&
            second.scan.header.session == first.scan.header.session, "stable stream identity");
    require(second.imu.front().header.stamp_ns <= first.scan.end_ns, "must retain previous integration boundary");
    require(second.scan.header.stamp_ns - first.scan.header.stamp_ns == 100000000, "device time difference changed");

    // 同一生产环上的独立消费游标：坏包不能伪装成完整扫描。
    const auto bad_name = name + "_bad";
    std::ofstream(root / "bad.yaml") << "sdk_config: sdk.json\nshm_name: " << bad_name
      << "\nshm_capacity: 4096\npoint_cloud: true\nimu: true\nverbose: false\n";
    config.driver_config = root / "bad.yaml";
    Ring bad_ring(bad_name, 4096, true);
    feed(bad_ring, 301, true);
    auto bad_input = app::makeLivoxInput(config);
    const auto after_gap = next(*bad_input);
    require(std::abs(after_gap.scan.points.front().position.x() + .8f) < 1e-5,
            "packet loss must discard the affected scan");
    require(after_gap.scan.points.size() == 9600, "partial scan passed as complete");

    // 完整导航可执行程序消费同一 IPC 并实际运行 Point-LIO、输出可视化快照和地图。
    require(argc == 2, "navigation executable required");
    std::ofstream(root / "nav.yaml") << "mode: mapping\nmotion: remote\nalgorithms: {slam: pointlio}\n"
      << "output_map: map.xyz\ndebug_snapshot: debug.json\ninput:\n  type: livox\n"
      << "  driver_config: livox.yaml\n  point_stride: 3\n";
    const auto child = fork();
    require(child >= 0, "fork failed");
    if (child == 0) {
      execl(argv[1], argv[1], "--config", (root / "nav.yaml").c_str(), static_cast<char*>(nullptr));
      _exit(127);
    }
    bool processed = false;
    for (int i = 0; i < 100; ++i) {
      try {
        auto debug = YAML::LoadFile((root / "debug.json").string());
        processed = debug["state"]["sequence"].as<std::string>() == "6";
      } catch (...) {}
      if (processed) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    kill(child, SIGTERM);
    int status = 0; waitpid(child, &status, 0);
    require(WIFEXITED(status) && WEXITSTATUS(status) == 0, "navigation failed with live IPC input");
    require(processed, "live input did not process all six scans");
    auto debug = YAML::LoadFile((root / "debug.json").string());
    require(debug["map"]["points"].size() >= 5, "live Point-LIO did not publish map");
    require(debug["state"]["status"].as<int>() == 1, "live Point-LIO failed to track static scene");
    double squared_position = 0;
    for (const auto& value : debug["state"]["position"]) {
      const auto v = value.as<double>(); squared_position += v * v;
    }
    require(std::isfinite(squared_position) && squared_position < .25,
            "static scene produced unstable pose");
    require(app::readMap(root / "map.xyz").points.size() >= 5, "live map was not saved");
    std::filesystem::remove_all(root);
    std::cout << "Livox IPC synchronization and live Point-LIO passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    std::filesystem::remove_all(root);
    return 1;
  }
}
