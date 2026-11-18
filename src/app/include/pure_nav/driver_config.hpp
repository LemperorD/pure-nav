#pragma once
#include "config/yaml.hpp"
#include "livox_driver/livox_types.hpp"
#include "serial_driver.hpp"

namespace pure::app {
struct DriverConfig {
  bool use_livox{false}, use_serial{false};
  driver::LivoxConfig livox;
  driver::SerialConfig serial;
};
inline DriverConfig loadDriverConfig(const std::filesystem::path& path) {
  namespace cfg = common::config;
  const auto root = cfg::load(path);
  cfg::keys(root, {"version", "modules"}, "driver process");
  cfg::version(root);
  const auto modules = root["modules"];
  if (!modules.IsSequence() || modules.size() == 0)
    throw std::invalid_argument("driver.modules must be a nonempty sequence");
  DriverConfig result;
  std::set<std::string> selected;
  for (const auto& module : modules) {
    const auto name = module.as<std::string>();
    if (!selected.insert(name).second) throw std::invalid_argument("duplicate driver module: " + name);
    if (name == "livox") { result.use_livox = true; result.livox = driver::loadLivoxConfig(); }
    else if (name == "serial") { result.use_serial = true; result.serial = driver::loadSerialConfig(); }
    else throw std::invalid_argument("unknown driver module: " + name);
  }
  return result;
}
} // namespace pure::app
