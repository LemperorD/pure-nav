#include "autoaim_common/runtime/autoaim_config.hpp"

#include <stdexcept>

#include "config/yaml.hpp"

namespace pure::app {

  AutoAimConfig loadAutoAimConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    try {
      const auto root = cfg::load(path);
      cfg::keys(root, {"version", "algorithms", "backend"}, "autoaim");
      cfg::version(root);
      const auto algorithms = root["algorithms"];
      cfg::keys(algorithms, {"detector", "predictor", "gimbal"},
                "autoaim.algorithms");

      AutoAimConfig config;
      config.detector_algorithm = cfg::value<std::string>(algorithms,
                                                          "detector");
      config.predictor_algorithm = cfg::value<std::string>(algorithms,
                                                           "predictor");
      config.gimbal_algorithm = cfg::value<std::string>(algorithms, "gimbal");
      config.backend = cfg::resolve(path,
                                    cfg::value<std::string>(root, "backend"));
      return config;
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::app
