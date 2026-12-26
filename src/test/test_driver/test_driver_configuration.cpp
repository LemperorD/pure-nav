#include <unistd.h>

#include <fstream>
#include <iostream>

#include "config/yaml.hpp"
#include "livox_driver/livox_types.hpp"
#include "serial_driver.hpp"
template <class F>
void rejects(F f) {
  try {
    f();
  } catch (const std::exception&) {
    return;
  }
  throw std::runtime_error("expected error");
}
int main() {
  namespace d = pure::driver;
  namespace cfg = pure::common::config;
  const auto cwd = std::filesystem::current_path();
  const auto dir = std::filesystem::temp_directory_path()
                 / ("pure-nav-driver-yaml-" + std::to_string(getpid()));
  try {
    std::filesystem::create_directories(dir);
    std::filesystem::current_path(dir);
    const auto lidar = d::loadLivoxConfig();
    const auto serial = d::loadSerialConfig();
    if (!std::filesystem::is_regular_file(lidar.config_path)
        || serial.baud != 115200) {
      throw std::runtime_error("module discovery failed");
    }
    const auto file = dir / "serial.yaml";
    auto root = cfg::load(d::defaultSerialConfigPath());
    auto save = [&] { std::ofstream(file) << root; };
    if (!d::isValidSerialBaud(460800) || !d::isValidSerialBaud(921600)
        || d::isValidSerialBaud(12345)) {
      throw std::runtime_error("serial baud whitelist mismatch");
    }
    root["baud"] = 460800;
    save();
    if (d::loadSerialConfig(file).baud != 460800) {
      throw std::runtime_error("460800 baud rejected by config loader");
    }
    root["baud"] = 921600;
    save();
    if (d::loadSerialConfig(file).baud != 921600) {
      throw std::runtime_error("921600 baud rejected by config loader");
    }
    root["baud"] = 12345;
    save();
    rejects([&] { d::loadSerialConfig(file); });
    root["baud"] = 57600;
    root["capacity"] = -1;
    save();
    rejects([&] { d::loadSerialConfig(file); });
    root["capacity"] = 32;
    root["shm_name"] = "invalid";
    save();
    rejects([&] { d::loadSerialConfig(file); });
    root["shm_name"] = "/test";
    save();
    if (d::loadSerialConfig(file).baud != 57600) {
      throw std::runtime_error("serial tuning not loaded");
    }
    root = cfg::load(d::defaultLivoxConfigPath());
    root["sdk_config"] = lidar.config_path;
    save();
    if (d::loadLivoxConfig(file).config_path != lidar.config_path) {
      throw std::runtime_error("SDK path resolution");
    }
    root["sdk_config"] = "missing.json";
    save();
    rejects([&] { d::loadLivoxConfig(file); });
    std::filesystem::current_path(cwd);
    std::filesystem::remove_all(dir);
  } catch (const std::exception& e) {
    std::filesystem::current_path(cwd);
    std::filesystem::remove_all(dir);
    std::cerr << e.what() << '\n';
    return 1;
  }
}
