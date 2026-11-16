#include "pure_nav/slam.hpp"
#include "common/factory_registry.hpp"
namespace pure::slam {
std::filesystem::path defaultConfigPath() { return PURE_NAV_SLAM_DEFAULT_CONFIG; }
namespace {
std::unique_ptr<core::INavigationFactory> makeConfiguredFactory(detail::FileParameters settings) {
  if (settings.algorithm=="superlio") return detail::superFactory(std::move(settings.common),settings.profile);
  if (settings.algorithm=="pointlio") return detail::pointFactory(std::move(settings.common),settings.profile);
  if (settings.algorithm=="fasterlio") return detail::fasterFactory(std::move(settings.common),settings.profile);
  throw std::invalid_argument("unknown SLAM algorithm: "+settings.algorithm);
}
 } // namespace
std::unique_ptr<core::INavigationFactory> makeFactory(const std::filesystem::path& path) {
  return makeConfiguredFactory(detail::loadParameters(path));
}
std::unique_ptr<core::INavigationFactory> makeFactory(const std::filesystem::path& path,
    core::ISlam::SlamMode mode, const std::filesystem::path& prior) {
  return makeConfiguredFactory(detail::loadParameters(path, mode, prior));
}
}
