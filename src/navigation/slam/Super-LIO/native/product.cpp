#include "common/lio_product.hpp"
#include "common/factory_registry.hpp"
#include "filter.hpp"
#include "parameters.hpp"

namespace pure::slam::superlio {
namespace {
class SuperLio final : public LioSlam {
public:
  explicit SuperLio(Config config)
      : LioSlam(makeFilter, detail::UpdatePolicy::kScan, std::move(config)) {}
};
// Both the concrete product and concrete factory stay inside this algorithm.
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
