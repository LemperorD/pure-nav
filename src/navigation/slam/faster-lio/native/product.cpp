#include "common/lio_product.hpp"
#include "common/factory_registry.hpp"
#include "filter.hpp"
#include "parameters.hpp"

namespace pure::slam::fasterlio {
namespace {
class FasterLio final : public LioSlam {
public:
  explicit FasterLio(Config config)
      : LioSlam(makeFilter, detail::UpdatePolicy::kScan, std::move(config)) {}
};
// Both the concrete product and concrete factory stay inside this algorithm.
using Factory = core::NavigationFactory<FasterLio>;
}
}
namespace pure::slam::detail {
std::unique_ptr<core::INavigationFactory> fasterFactory(Config config, const YAML::Node& profile) {
  config=fasterlio::loadParameters(std::move(config),profile);
  return std::make_unique<fasterlio::Factory>([config] {
    return std::make_unique<fasterlio::FasterLio>(config);
  });
}
}
