#include <filesystem>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>

#include "config/yaml.hpp"
#include "log/log.hpp"
#include "shm_bridge.hpp"

namespace {
  pure::ui::ros2_bridge::BridgeOptions loadBridgeOptions(int argc, char** argv);
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = loadBridgeOptions(argc, argv);
    if (options.help) {
      return 0;
    }

    pure::common::log::configureForApp(
        "ros2_bridge", std::filesystem::path(PURE_NAV_RUN_DIR) / "logs");

    rclcpp::init(argc, argv);
    auto node = std::make_shared<pure::ui::ros2_bridge::Ros2DisplayBridge>(
        options);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "pure_nav_ros2_bridge: " << error.what() << '\n';
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}

namespace {
  namespace bridge = pure::ui::ros2_bridge;

  void printUsage() {
    std::cout
        << "Usage: pure_nav_ros2_bridge [options]\n"
           "  --snapshot FILE       导航/仿真快照 JSON 路径（默认自动优先 "
           "run/match/navigation.json 或 config/ui.yaml）\n"
           "  --livox-config FILE   读取 Livox 共享内存名与容量\n"
           "  --hik-config FILE     读取 Hik 相机共享内存名与最大字节数\n"
           "  --serial-config FILE  读取串口共享内存名与容量\n"
           "  --livox-shm NAME      覆盖 Livox 共享内存名（默认 "
           "/pure_nav_livox）\n"
           "  --hik-shm NAME        覆盖 Hik 共享内存名（默认 /pure_nav_hik）\n"
           "  --serial-shm NAME     覆盖串口共享内存名（默认 "
           "/pure_nav_serial）\n"
           "  --no-shm              仅转发快照，不连接驱动共享内存\n"
           "  --no-snapshot         仅转发驱动共享内存，不读取快照\n"
           "  -h, --help            打印帮助\n";
  }

  std::filesystem::path detectDefaultSnapshot() {
    const auto match_snap = std::filesystem::path(PURE_NAV_RUN_DIR) / "match"
                          / "navigation.json";
    std::filesystem::path ui_snap = std::filesystem::path(PURE_NAV_RUN_DIR)
                                  / "navigation.json";
    try {
      const auto root = pure::common::config::load(PURE_NAV_UI_CONFIG);
      ui_snap = pure::common::config::resolve(
          PURE_NAV_UI_CONFIG,
          pure::common::config::value<std::string>(root, "snapshot"));
    } catch (const std::exception&) {
    }
    std::error_code ec1, ec2;
    const bool has_match = std::filesystem::is_regular_file(match_snap, ec1);
    const bool has_ui = std::filesystem::is_regular_file(ui_snap, ec2);
    if (has_match && has_ui) {
      const auto t1 = std::filesystem::last_write_time(match_snap, ec1);
      const auto t2 = std::filesystem::last_write_time(ui_snap, ec2);
      if (!ec1 && !ec2 && t1 >= t2) {
        return match_snap;
      }
      return ui_snap;
    }
    return has_match ? match_snap : ui_snap;
  }

  void loadShmDefaults(bridge::BridgeOptions& o,
                       const std::filesystem::path& livox_cfg,
                       const std::filesystem::path& hik_cfg,
                       const std::filesystem::path& serial_cfg) {
    try {
      const auto n = pure::common::config::load(livox_cfg);
      if (n["shm_name"]) {
        o.livox_shm = n["shm_name"].as<std::string>();
      }
      if (n["shm_capacity"]) {
        o.livox_capacity = n["shm_capacity"].as<std::size_t>();
      }
    } catch (const std::exception&) {
    }
    try {
      const auto n = pure::common::config::load(hik_cfg);
      if (n["shm_name"]) {
        o.hik_shm = n["shm_name"].as<std::string>();
      }
      if (n["max_frame_bytes"]) {
        o.hik_max_bytes = n["max_frame_bytes"].as<std::size_t>();
      }
    } catch (const std::exception&) {
    }
    try {
      const auto n = pure::common::config::load(serial_cfg);
      if (n["shm_name"]) {
        o.serial_shm = n["shm_name"].as<std::string>();
      }
      if (n["capacity"]) {
        o.serial_capacity = n["capacity"].as<std::size_t>();
      }
    } catch (const std::exception&) {
    }
  }

  bridge::BridgeOptions loadBridgeOptions(int argc, char** argv) {
    bridge::BridgeOptions o;
    std::filesystem::path livox_cfg = PURE_NAV_LIVOX_CONFIG;
    std::filesystem::path hik_cfg = PURE_NAV_HIK_CONFIG;
    std::filesystem::path serial_cfg = PURE_NAV_SERIAL_CONFIG;

    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--ros-args") {
        break;
      }
      if (arg == "-h" || arg == "--help") {
        printUsage();
        o.help = true;
        return o;
      }
      if (arg == "--livox-config" && i + 1 < argc) {
        livox_cfg = argv[++i];
      } else if (arg == "--hik-config" && i + 1 < argc) {
        hik_cfg = argv[++i];
      } else if (arg == "--serial-config" && i + 1 < argc) {
        serial_cfg = argv[++i];
      }
    }

    loadShmDefaults(o, livox_cfg, hik_cfg, serial_cfg);
    o.snapshot_path = detectDefaultSnapshot();

    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--ros-args") {
        break;
      }
      if (arg == "--no-shm") {
        o.enable_shm = false;
      } else if (arg == "--no-snapshot") {
        o.enable_snapshot = false;
      } else if (arg == "--snapshot" && i + 1 < argc) {
        o.snapshot_path = argv[++i];
      } else if (arg == "--livox-config" || arg == "--hik-config"
                 || arg == "--serial-config") {
        ++i;
      } else if (arg == "--livox-shm" && i + 1 < argc) {
        o.livox_shm = argv[++i];
      } else if (arg == "--hik-shm" && i + 1 < argc) {
        o.hik_shm = argv[++i];
      } else if (arg == "--serial-shm" && i + 1 < argc) {
        o.serial_shm = argv[++i];
      } else if (arg == "--livox-capacity" && i + 1 < argc) {
        o.livox_capacity = std::stoull(argv[++i]);
      } else if (arg == "--hik-bytes" && i + 1 < argc) {
        o.hik_max_bytes = std::stoull(argv[++i]);
      } else {
        throw std::invalid_argument("unknown option: " + arg);
      }
    }
    return o;
  }
}  // namespace
