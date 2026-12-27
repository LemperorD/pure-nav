#include "config/yaml.hpp"
#include "nav_common/slam.hpp"
#include "slam/factory_registry.hpp"
namespace pure::slam {
  std::filesystem::path defaultConfigPath(const std::string& algorithm) {
    if (algorithm != "superlio" && algorithm != "pointlio"
        && algorithm != "fasterlio" && algorithm != "fastlio2") {
      throw std::invalid_argument("unknown SLAM algorithm: " + algorithm);
    }
    return std::filesystem::path(PURE_NAV_SLAM_CONFIG_DIR)
         / (algorithm + ".yaml");
  }
  namespace {
    std::unique_ptr<core::INavigationFactory> makeConfiguredFactory(
        detail::FileParameters settings) {
      if (settings.algorithm == "superlio") {
        return detail::superFactory(std::move(settings.common),
                                    settings.profile);
      }
      if (settings.algorithm == "pointlio") {
        return detail::pointFactory(std::move(settings.common),
                                    settings.profile);
      }
      if (settings.algorithm == "fasterlio") {
        return detail::fasterFactory(std::move(settings.common),
                                     settings.profile);
      }
      if (settings.algorithm == "fastlio2") {
        return detail::fastlio2Factory(std::move(settings.common),
                                       settings.profile);
      }
      throw std::invalid_argument("unknown SLAM algorithm: "
                                  + settings.algorithm);
    }
  }  // namespace
  std::unique_ptr<core::INavigationFactory> makeFactoryFor(
      const std::string& algorithm, core::ISlam::SlamMode mode,
      const std::filesystem::path& prior) {
    const auto path = defaultConfigPath(algorithm);
    auto settings = detail::loadParameters(path, mode, prior);
    if (settings.algorithm != algorithm) {
      throw std::invalid_argument("SLAM config belongs to another algorithm");
    }
    return makeConfiguredFactory(std::move(settings));
  }
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& path) {
    return makeConfiguredFactory(detail::loadParameters(path));
  }
  std::unique_ptr<core::INavigationFactory> makeFactory(
      const std::filesystem::path& path, core::ISlam::SlamMode mode,
      const std::filesystem::path& prior) {
    return makeConfiguredFactory(detail::loadParameters(path, mode, prior));
  }
}  // namespace pure::slam
