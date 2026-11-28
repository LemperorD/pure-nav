#include <cmath>
#include <memory>
#include <stdexcept>

#include "autoaim_common/detector.hpp"
#include "autoaim_common/detector/product.hpp"
#include "autoaim_common/factory_detail.hpp"
#include "config/yaml.hpp"

namespace pure::autoaim {
  namespace cfg = common::config;

  std::filesystem::path defaultDetectorConfigPath(
      const std::string& algorithm) {
    if (algorithm != "color_detector") {
      throw std::invalid_argument("unknown detector algorithm: " + algorithm);
    }
    return cfg::moduleFile(std::filesystem::path(PURE_NAV_AUTOAIM_ROOT)
                           / "detector" / "backends" / algorithm);
  }

  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultDetectorConfigPath(algorithm);
    const auto root = cfg::load(path);
    if (cfg::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument(
          "detector config belongs to another algorithm: " + path.string());
    }
    return makeDetectorFactory(path);
  }

  std::unique_ptr<core::IAutoAimFactory> makeDetectorFactory(
      const std::filesystem::path& path) {
    try {
      const auto root = cfg::load(path);
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "target_rgb",
                 "tolerance", "min_area", "max_detections"},
                "detector");
      if (cfg::value<int>(root, "version") != 1
          || cfg::value<std::string>(root, "algorithm") != "color_detector") {
        throw std::invalid_argument(
            "unsupported detector version or algorithm");
      }
      detail::ColorDetector::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "detector");
      options.target_rgb = detail::readVector3(root, "target_rgb");
      for (const double channel : options.target_rgb) {
        if (channel < 0 || channel > 255) {
          throw std::invalid_argument(
              "target_rgb channels must be within [0,255]");
        }
      }
      options.tolerance = cfg::number(root, "tolerance");
      if (options.tolerance > 255 * std::sqrt(3.0)) {
        throw std::invalid_argument("tolerance exceeds the RGB cube diagonal");
      }
      options.min_area = cfg::count(root, "min_area");
      options.max_detections = cfg::count(root, "max_detections");
      return std::make_unique<core::AutoAimFactory<detail::ColorDetector>>(
          [options] {
            return std::make_unique<detail::ColorDetector>(options);
          });
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::autoaim
