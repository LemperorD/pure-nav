#pragma once
#include <filesystem>
#include <yaml-cpp/yaml.h>
#include "livox_driver/livox_types.hpp"
#include "serial_driver.hpp"

namespace pure::app {
struct DriverConfig {
  bool use_livox{false}, use_serial{false};
  driver::LivoxConfig livox;
  driver::SerialConfig serial;
};
inline void driverKeys(const YAML::Node& node, std::initializer_list<const char*> allowed) {
  if (!node.IsMap()) throw std::invalid_argument("driver section must be a mapping");
  for (const auto& entry : node) {
    const auto key = entry.first.as<std::string>();
    bool found = false;
    for (const auto* candidate : allowed) if (key == candidate) found = true;
    if (!found) throw std::invalid_argument("unknown driver option: " + key);
  }
}
inline std::size_t driverCapacity(const YAML::Node& node, const char* key, std::size_t fallback) {
  const auto value = node[key].as<long long>(static_cast<long long>(fallback));
  if (value <= 0 || value > 1000000) throw std::invalid_argument("invalid driver capacity");
  return static_cast<std::size_t>(value);
}
inline DriverConfig loadDriverConfig(const std::filesystem::path& path) {
  const auto root = YAML::LoadFile(path.string());
  driverKeys(root, {"version", "livox", "serial"});
  if (root["version"].as<int>() != 1) throw std::invalid_argument("unsupported driver config version");
  DriverConfig c;
  if (const auto n = root["livox"]) {
    driverKeys(n, {"enabled", "sdk_config", "shm_name", "shm_capacity", "point_cloud", "imu", "verbose"});
    c.use_livox = n["enabled"].as<bool>(false);
    if (c.use_livox) {
      const auto sdk = n["sdk_config"].as<std::string>();
      if (sdk.empty()) throw std::invalid_argument("livox.sdk_config required");
      c.livox.config_path = (std::filesystem::absolute(path).parent_path() / sdk).lexically_normal().string();
      if (!std::filesystem::is_regular_file(c.livox.config_path)) throw std::invalid_argument("Livox SDK config unavailable");
      c.livox.shm_name = n["shm_name"].as<std::string>(c.livox.shm_name);
      c.livox.shm_capacity = driverCapacity(n, "shm_capacity", c.livox.shm_capacity);
      c.livox.enable_point_cloud = n["point_cloud"].as<bool>(true);
      c.livox.enable_imu = n["imu"].as<bool>(true);
      c.livox.verbose = n["verbose"].as<bool>(false);
      std::string error;
      if (!c.livox.valid(&error)) throw std::invalid_argument(error);
    }
  }
  if (const auto n = root["serial"]) {
    driverKeys(n, {"enabled", "device", "baud", "shm_name", "capacity"});
    c.use_serial = n["enabled"].as<bool>(false);
    if (c.use_serial) {
      c.serial.device = n["device"].as<std::string>(c.serial.device);
      const auto baud = n["baud"].as<int>(static_cast<int>(c.serial.baud));
      if (baud != 9600 && baud != 19200 && baud != 38400 && baud != 57600 && baud != 115200 && baud != 230400)
        throw std::invalid_argument("unsupported serial baud");
      c.serial.baud = static_cast<unsigned>(baud);
      c.serial.shmName = n["shm_name"].as<std::string>(c.serial.shmName);
      c.serial.capacity = driverCapacity(n, "capacity", c.serial.capacity);
      if (c.serial.device.empty() || c.serial.shmName.size() < 2 || c.serial.shmName[0] != '/'
          || c.serial.shmName.find('/', 1) != std::string::npos)
        throw std::invalid_argument("invalid serial device/shared memory name");
    }
  }
  if (!c.use_livox && !c.use_serial) throw std::invalid_argument("enable at least one driver in YAML");
  return c;
}
} // namespace pure::app
