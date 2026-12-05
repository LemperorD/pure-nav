#include "autoaim_common/runtime/autoaim_config.hpp"

#include <stdexcept>

#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "config/yaml.hpp"

namespace pure::app {

  AutoAimConfig loadAutoAimConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    try {
      const auto root = cfg::load(path);
      cfg::keys(root, {"version", "algorithms", "backend", "special_targets", "debug_snapshot"},
                "autoaim");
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
      if (root["special_targets"]) {
        const auto special = root["special_targets"];
        cfg::keys(special, {"enabled", "rune_detector"},
                  "autoaim.special_targets");
        config.parallel_special_targets = cfg::value<bool>(special, "enabled");
        config.rune_detector_algorithm = cfg::value<std::string>(
            special, "rune_detector");
        // 进程与 UI 走同一工厂校验路径；不初始化 SDK 或设备。
        if (config.parallel_special_targets) {
          const pure::autoaim::ParallelPredictors validated(
              config.predictor_algorithm, config.rune_detector_algorithm);
        } else if (config.rune_detector_algorithm != "rune_onnxruntime"
                   && config.rune_detector_algorithm != "rune_openvino"
                   && config.rune_detector_algorithm != "rune_cuda") {
          throw std::invalid_argument("invalid special_targets.rune_detector");
        }
      }
      if (root["debug_snapshot"]) {
        config.debug_snapshot = cfg::resolve(path, root["debug_snapshot"].as<std::string>());
      }
      config.backend = cfg::resolve(path,
                                    cfg::value<std::string>(root, "backend"));
      return config;
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::app
