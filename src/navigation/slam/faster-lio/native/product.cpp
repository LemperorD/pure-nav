#include <pcl/common/centroid.h>
#include <pcl/point_types.h>
#include "filter.hpp"
#include "ivox3d/ivox3d.h"
#include "parameters.hpp"
#include "slam/factory_registry.hpp"
#include "slam/ivox_index.hpp"
#include "slam/lio_product.hpp"

namespace pure::slam::fasterlio {
namespace {
using IVox = faster_lio::IVox<>;
std::unique_ptr<detail::ScanIndex> makeIndex(const Config& config) {
    return std::make_unique<detail::IVoxIndex<IVox, 3>>(config);
}

class FasterLio final : public LioSlam {
   public:
    explicit FasterLio(Config config)
        : LioSlam(makeFilter, makeIndex, detail::UpdatePolicy::kScan, std::move(config)) {}
};
// Both the concrete product and concrete factory stay inside this algorithm.
using Factory = core::NavigationFactory<FasterLio>;
}  // namespace
}  // namespace pure::slam::fasterlio
namespace pure::slam::detail {
std::unique_ptr<core::INavigationFactory> fasterFactory(Config config, const YAML::Node& profile) {
    config = fasterlio::loadParameters(std::move(config), profile);
    return std::make_unique<fasterlio::Factory>([config] { return std::make_unique<fasterlio::FasterLio>(config); });
}
}  // namespace pure::slam::detail
