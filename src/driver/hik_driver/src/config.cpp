#include <arpa/inet.h>

#include <cmath>
#include <stdexcept>

#include "config/yaml.hpp"
#include "hik_driver/hik_driver.hpp"

namespace pure::driver {
  void HikConfig::validate() const {
    in_addr address{};
    if ((transport != "usb" && transport != "gige") || device_index > 255
        || (!camera_ip.empty()
            && (transport != "gige"
                || inet_pton(AF_INET, camera_ip.c_str(), &address) != 1))
        || !std::isfinite(frame_rate) || frame_rate <= 0 || frame_rate > 10000
        || !std::isfinite(exposure_us) || exposure_us <= 0
        || !std::isfinite(gain) || gain < 0 || white_balance < -1
        || white_balance > 2 || timeout_ms < 1 || timeout_ms > 1000
        || trigger_source > 255 || trigger_activation > 3 || shm_name.size() < 2
        || shm_name[0] != '/' || shm_name.find('/', 1) != std::string::npos
        || shm_name.size() > 240 || max_frame_bytes == 0
        || max_frame_bytes > 128 * 1024 * 1024) {
      throw std::invalid_argument("invalid Hik camera configuration");
    }
  }
  std::filesystem::path defaultHikConfigPath() {
    return common::config::moduleFile(PURE_NAV_HIK_CONFIG_DIR, "hik.yaml");
  }
  HikConfig loadHikConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(
        root,
        {"version", "transport", "serial_number", "camera_ip", "device_index",
         "pixel_format", "frame_rate", "exposure_us", "gain", "white_balance",
         "trigger_mode", "trigger_source", "trigger_activation", "timeout_ms",
         "shm_name", "max_frame_bytes"},
        "hik");
    cfg::version(root);
    HikConfig c;
    c.transport = cfg::value<std::string>(root, "transport");
    c.serial_number = cfg::value<std::string>(root, "serial_number");
    c.camera_ip = cfg::value<std::string>(root, "camera_ip");
    auto unsignedValue = [&](const char* name) {
      const auto value = cfg::value<long long>(root, name);
      if (value < 0 || value > 0xffffffffLL) {
        throw std::invalid_argument(name);
      }
      return static_cast<uint32_t>(value);
    };
    c.device_index = unsignedValue("device_index");
    c.pixel_format = cfg::value<std::string>(root, "pixel_format");
    c.frame_rate = cfg::number(root, "frame_rate");
    c.exposure_us = cfg::number(root, "exposure_us");
    c.gain = cfg::number(root, "gain", true);
    c.white_balance = cfg::value<int>(root, "white_balance");
    c.trigger_mode = cfg::value<bool>(root, "trigger_mode");
    c.trigger_source = unsignedValue("trigger_source");
    c.trigger_activation = unsignedValue("trigger_activation");
    c.timeout_ms = unsignedValue("timeout_ms");
    c.shm_name = cfg::value<std::string>(root, "shm_name");
    c.max_frame_bytes = cfg::count(root, "max_frame_bytes");
    c.validate();
    return c;
  }
}  // namespace pure::driver
