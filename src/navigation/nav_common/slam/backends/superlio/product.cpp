#include "slam/lio_product.hpp"
#include "slam/factory_registry.hpp"
#include "filter.hpp"
#include "parameters.hpp"

namespace pure::slam::superlio {
namespace {
class SuperLio final : public LioSlam {
public:
  explicit SuperLio(Config config)
      : LioSlam(makeFilter, detail::UpdatePolicy::kScan, std::move(config)) {}
};
// Concrete product and factory adapt the upstream kernel to the core contract.
using Factory = core::NavigationFactory<SuperLio>;
}
}
namespace pure::slam::detail {
std::unique_ptr<core::INavigationFactory> superFactory(Config config, const YAML::Node& profile) {
  config=superlio::loadParameters(std::move(config),profile);
  return std::make_unique<superlio::Factory>([config] {
    return std::make_unique<superlio::SuperLio>(config);
  });
}
}
