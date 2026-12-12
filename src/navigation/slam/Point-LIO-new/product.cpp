#include <memory>
#include <utility>

#include "parameters.hpp"
#include "slam/factory_registry.hpp"
#include "slam/lio_product.hpp"
#include "voxel_index.hpp"

namespace pure::slam::pointlio_new {
  namespace {
    class PointLio final : public LioSlam {
    public:
      explicit PointLio(const Parameters& settings)
          : LioSlam(
                [output = settings.output] {
                  return output ? makeOutputFilter(*output) : makeInputFilter();
                },
                makeVoxelIndex, detail::UpdatePolicy::kPoint, settings.common) {
      }
    };
  }  // namespace
}  // namespace pure::slam::pointlio_new

namespace pure::slam::detail {
  std::unique_ptr<core::INavigationFactory> pointFactory(
      Config config, const YAML::Node& profile) {
    using Product = pointlio_new::PointLio;
    auto settings = pointlio_new::parseParameters(std::move(config), profile);
    return std::make_unique<core::NavigationFactory<Product>>(
        [settings = std::move(settings)] {
          return std::make_unique<Product>(settings);
        });
  }
}  // namespace pure::slam::detail
