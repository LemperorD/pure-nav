#include "common/factory_registry.hpp"
namespace pure::slam {
std::unique_ptr<core::INavigationFactory> makeFactory(std::string_view name, Config config) {
  if (name=="superlio") return detail::superFactory(std::move(config));
  if (name=="pointlio") return detail::pointFactory(std::move(config));
  if (name=="fasterlio") return detail::fasterFactory(std::move(config));
  throw std::invalid_argument("unknown SLAM algorithm: "+std::string(name));
}
}
