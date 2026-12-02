#pragma once

#include <filesystem>
#include <set>

#include "config/yaml.hpp"
#include "hik_driver/hik_driver.hpp"
#include "livox_driver/livox_types.hpp"
#include "serial_driver.hpp"

namespace pure::app {
  /// @brief 驱动进程选择的设备模块与各自配置。
  struct DriverConfig {
    bool use_livox{false};        ///< 启用激光雷达驱动。
    bool use_serial{false};       ///< 启用串口底盘驱动。
    bool use_hik{false};          ///< 启用海康工业相机。
    driver::LivoxConfig livox;    ///< 激光雷达模块配置。
    driver::SerialConfig serial;  ///< 串口模块配置。
    driver::HikConfig hik;        ///< 相机模块配置。
  };

  /// @brief 校验模块列表并加载各模块自己的内部参数。
  /// @param path 驱动进程配置文件。
  inline DriverConfig loadDriverConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root, {"version", "modules"}, "driver process");
    cfg::version(root);
    const auto modules = root["modules"];
    if (!modules.IsSequence() || modules.size() == 0) {
      throw std::invalid_argument("driver.modules must be a nonempty sequence");
    }
    DriverConfig result;
    std::set<std::string> selected;
    for (const auto& module : modules) {
      const auto name = module.as<std::string>();
      if (!selected.insert(name).second) {
        throw std::invalid_argument("duplicate driver module: " + name);
      }
      if (name == "livox") {
        result.use_livox = true;
        result.livox = driver::loadLivoxConfig();
      } else if (name == "serial") {
        result.use_serial = true;
        result.serial = driver::loadSerialConfig();
      } else if (name == "hik") {
        result.use_hik = true;
        result.hik = driver::loadHikConfig();
      } else {
        throw std::invalid_argument("unknown driver module: " + name);
      }
    }
    return result;
  }
}  // namespace pure::app
