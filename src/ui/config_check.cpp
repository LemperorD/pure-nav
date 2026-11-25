#include <iostream>
#include <stdexcept>
#include <string>

#include "app_common/driver_config.hpp"
#include "app_common/process_supervisor.hpp"
#include "config/yaml.hpp"
#include "nav_common/controller.hpp"
#include "nav_common/perception/rog_map.hpp"
#include "nav_common/planner.hpp"
#include "nav_common/runtime/navigation_runtime.hpp"
#include "nav_common/slam.hpp"
#ifdef PURE_NAV_CONFIG_SIMULATION
#include "simulation.hpp"
#endif

// 只创建配置工厂，不启动设备、算法线程或仿真。
int main(int argc, char** argv) {
  try {
    if (argc != 3 && argc != 4) {
      throw std::invalid_argument(
          "usage: pure_nav_config_check kind candidate [target]");
    }
    const std::string kind = argv[1];
    const std::filesystem::path path = argv[2];
    const auto root = pure::common::config::load(path);
    if (kind == "navigation") {
      const auto c = pure::app::loadNavigationConfig(path);
      // 临时文件校验仍须以最终文件检查快照自覆盖约束。
      if (argc == 4 && !c.debug_snapshot.empty()) {
        const auto target = std::filesystem::weakly_canonical(argv[3]);
        if (std::filesystem::weakly_canonical(c.debug_snapshot) == target
            || (c.web_goals
                && std::filesystem::weakly_canonical(c.debug_snapshot.string()
                                                     + ".goal.json")
                       == target)) {
          throw std::invalid_argument(
              "debug snapshot/mailbox must not overwrite navigation config");
        }
      }
      pure::slam::defaultConfigPath(c.slam_algorithm);
      pure::planner::defaultConfigPath(c.planner_algorithm);
      pure::controller::defaultConfigPath(c.controller_algorithm);
    } else if (kind == "driver") {
      pure::app::loadDriverConfig(path);
    } else if (kind == "processes") {
      pure::app::loadProcesses(path);
    } else if (kind == "hik") {
      pure::driver::loadHikConfig(path);
    } else if (kind == "livox") {
      pure::driver::loadLivoxConfig(path);
    } else if (kind == "serial") {
      pure::driver::loadSerialConfig(path);
    } else if (kind == "rog_map") {
      pure::perception::RogMap checked(path);
    } else if (kind.rfind("slam:", 0) == 0 || kind.rfind("planner:", 0) == 0
               || kind.rfind("controller:", 0) == 0) {
      const auto split = kind.find(':');
      if (root["algorithm"].as<std::string>() != kind.substr(split + 1)) {
        throw std::invalid_argument("algorithm must match its module file");
      }
      if (kind.substr(0, split) == "slam") {
        pure::slam::makeFactory(path);
      } else if (kind.substr(0, split) == "planner") {
        pure::planner::makeFactory(path);
      } else {
        pure::controller::makeFactory(path);
      }
#ifdef PURE_NAV_CONFIG_SIMULATION
    } else if (kind == "simulation") {
      pure::simulation::loadConfig(path);
#endif
    } else {
      throw std::invalid_argument("unsupported configuration kind");
    }
    std::cout << "configuration valid\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
