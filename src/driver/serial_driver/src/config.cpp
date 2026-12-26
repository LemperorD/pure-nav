#include "config/yaml.hpp"
#include "serial_driver.hpp"
namespace pure::driver {
  bool isValidSerialBaud(unsigned baud) noexcept {
    for (const unsigned allowed : kSupportedSerialBaudRates) {
      if (baud == allowed) {
        return true;
      }
    }
    return false;
  }

  std::filesystem::path defaultSerialConfigPath() {
    return common::config::moduleFile(PURE_NAV_SERIAL_CONFIG_DIR,
                                      "serial.yaml");
  }
  SerialConfig loadSerialConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root, {"version", "device", "baud", "shm_name", "capacity"},
              "serial");
    cfg::version(root);
    SerialConfig c;
    c.device = cfg::value<std::string>(root, "device");
    const auto baud = cfg::value<int>(root, "baud");
    if (baud <= 0 || !isValidSerialBaud(static_cast<unsigned>(baud))) {
      throw std::invalid_argument("unsupported serial baud");
    }
    c.baud = static_cast<unsigned>(baud);
    c.shmName = cfg::value<std::string>(root, "shm_name");
    c.capacity = cfg::count(root, "capacity");
    if (c.capacity > 1000000 || c.device.empty() || c.shmName.size() < 2
        || c.shmName.size() > 237 || c.shmName[0] != '/'
        || c.shmName.find('/', 1) != std::string::npos) {
      throw std::invalid_argument("invalid serial configuration");
    }
    return c;
  }
}  // namespace pure::driver
