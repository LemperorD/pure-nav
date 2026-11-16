#include "common/lio_product.hpp"
#include "common/factory_registry.hpp"
#include "filter.hpp"
#include "parameters.hpp"

namespace pure::slam::pointlio {
namespace {
class PointLio final : public LioSlam {
public:
  explicit PointLio(Config config)
      : LioSlam(makeFilter, detail::UpdatePolicy::kPoint, std::move(config)) {}
};
// Both the concrete product and concrete factory stay inside this algorithm.
using Factory = core::NavigationFactory<PointLio>;
}
}
namespace pure::slam::detail {
std::unique_ptr<core::INavigationFactory> pointFactory(Config config, const YAML::Node& profile) {
  config=pointlio::loadParameters(std::move(config),profile);
  return std::make_unique<pointlio::Factory>([config] {
    return std::make_unique<pointlio::PointLio>(config);
  });
}
}
