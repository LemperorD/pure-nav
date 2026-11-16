#include "pure_nav/slam.hpp"
#include "common/factory_registry.hpp"
namespace pure::slam {
std::filesystem::path defaultConfigPath() { return PURE_NAV_SLAM_DEFAULT_CONFIG; }
std::unique_ptr<core::INavigationFactory> makeFactory(const std::filesystem::path& path) {
  auto settings=detail::loadParameters(path);
  if (settings.algorithm=="superlio") return detail::superFactory(std::move(settings.common),settings.profile);
  if (settings.algorithm=="pointlio") return detail::pointFactory(std::move(settings.common),settings.profile);
  if (settings.algorithm=="fasterlio") return detail::fasterFactory(std::move(settings.common),settings.profile);
  throw std::invalid_argument("unknown SLAM algorithm: "+settings.algorithm);
}
}
