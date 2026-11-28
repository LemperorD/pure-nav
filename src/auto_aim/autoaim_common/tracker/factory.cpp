#include <memory>
#include <stdexcept>

#include "autoaim_common/factory_detail.hpp"
#include "autoaim_common/tracker.hpp"
#include "autoaim_common/tracker/product.hpp"
#include "config/yaml.hpp"

namespace pure::autoaim {
  namespace cfg = common::config;

  std::filesystem::path defaultTrackerConfigPath(const std::string& algorithm) {
    if (algorithm != "constant_velocity") {
      throw std::invalid_argument("unknown tracker algorithm: " + algorithm);
    }
    return cfg::moduleFile(std::filesystem::path(PURE_NAV_AUTOAIM_ROOT)
                           / "tracker" / "backends" / algorithm);
  }

  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultTrackerConfigPath(algorithm);
    const auto root = cfg::load(path);
    if (cfg::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument(
          "tracker config belongs to another algorithm: " + path.string());
    }
    return makeTrackerFactory(path);
  }

  std::unique_ptr<core::IAutoAimFactory> makeTrackerFactory(
      const std::filesystem::path& path) {
    try {
      const auto root = cfg::load(path);
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "target_size_m",
                 "max_prediction_s", "process_noise", "measurement_noise",
                 "gate_distance_m", "min_confidence"},
                "tracker");
      if (cfg::value<int>(root, "version") != 1
          || cfg::value<std::string>(root, "algorithm")
                 != "constant_velocity") {
        throw std::invalid_argument("unsupported tracker version or algorithm");
      }
      detail::ConstantVelocityTracker::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "tracker");
      options.target_size_m = detail::readVector2(root, "target_size_m");
      options.max_prediction_s = cfg::number(root, "max_prediction_s");
      if (options.max_prediction_s > 60) {
        throw std::invalid_argument("max_prediction_s exceeds 60 s");
      }
      options.process_noise = cfg::number(root, "process_noise");
      options.measurement_noise = cfg::number(root, "measurement_noise");
      options.gate_distance_m = cfg::number(root, "gate_distance_m");
      options.min_confidence = cfg::value<double>(root, "min_confidence");
      if (options.min_confidence < 0 || options.min_confidence > 1) {
        throw std::invalid_argument("min_confidence must be within [0,1]");
      }
      return std::make_unique<
          core::AutoAimFactory<detail::ConstantVelocityTracker>>([options] {
        return std::make_unique<detail::ConstantVelocityTracker>(options);
      });
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::autoaim
