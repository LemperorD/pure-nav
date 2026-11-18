#include "pure_nav/slam.hpp"
#include "common/factory_registry.hpp"
#include "config/yaml.hpp"
namespace pure::slam {
std::filesystem::path defaultConfigPath(const std::string& algorithm) {
  std::string folder;
  if (algorithm == "superlio") folder = "Super-LIO";
  else if (algorithm == "pointlio") folder = "Point-LIO";
  else if (algorithm == "fasterlio") folder = "faster-lio";
  else throw std::invalid_argument("unknown SLAM algorithm: " + algorithm);
  return common::config::moduleFile(std::filesystem::path(PURE_NAV_SLAM_ROOT) / folder / "native");
}
namespace {
std::unique_ptr<core::INavigationFactory> makeConfiguredFactory(detail::FileParameters settings) {
  if (settings.algorithm=="superlio") return detail::superFactory(std::move(settings.common),settings.profile);
  if (settings.algorithm=="pointlio") return detail::pointFactory(std::move(settings.common),settings.profile);
  if (settings.algorithm=="fasterlio") return detail::fasterFactory(std::move(settings.common),settings.profile);
  throw std::invalid_argument("unknown SLAM algorithm: "+settings.algorithm);
}
} // namespace
std::unique_ptr<core::INavigationFactory> makeFactoryFor(const std::string& algorithm,
    core::ISlam::SlamMode mode, const std::filesystem::path& prior) {
  const auto path = defaultConfigPath(algorithm);
  auto settings = detail::loadParameters(path, mode, prior);
  if (settings.algorithm != algorithm) throw std::invalid_argument("SLAM config belongs to another algorithm");
  return makeConfiguredFactory(std::move(settings));
}
std::unique_ptr<core::INavigationFactory> makeFactory(const std::filesystem::path& path) {
  return makeConfiguredFactory(detail::loadParameters(path));
}
std::unique_ptr<core::INavigationFactory> makeFactory(const std::filesystem::path& path,
    core::ISlam::SlamMode mode, const std::filesystem::path& prior) {
  return makeConfiguredFactory(detail::loadParameters(path, mode, prior));
}
}
