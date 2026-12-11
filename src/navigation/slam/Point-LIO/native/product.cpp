#include <pcl/common/centroid.h>
#include <pcl/point_types.h>

#include "filter.hpp"
#include "ivox/ivox3d.h"
#include "parameters.hpp"
#include "slam/factory_registry.hpp"
#include "slam/ivox_index.hpp"
#include "slam/lio_product.hpp"

namespace pure::slam::pointlio {
  namespace {
    using IVox = faster_lio::IVox<>;
    std::unique_ptr<detail::ScanIndex> makeIndex(const Config& config) {
      return std::make_unique<detail::IVoxIndex<IVox, 5>>(config);
    }

    class PointLio final : public LioSlam {
    public:
      PointLio(Config config, detail::FilterCreator creator)
          : LioSlam(std::move(creator), makeIndex, detail::UpdatePolicy::kPoint,
                    std::move(config)) {
      }
    };
    // Both the concrete product and concrete factory stay inside this
    // algorithm.
    using Factory = core::NavigationFactory<PointLio>;
  }  // namespace
}  // namespace pure::slam::pointlio
namespace pure::slam::detail {
  std::unique_ptr<core::INavigationFactory> pointFactory(
      Config config, const YAML::Node& profile) {
    config = pointlio::loadParameters(std::move(config), profile);
    const auto solver = profile["solver"];
    const auto imu_model = solver["imu_model"].as<std::string>("input");
    FilterCreator creator = pointlio::makeFilter;
    if (imu_model == "output") {
      pointlio::OutputOptions options;
      options.gyro_saturation_rps = solver["gyro_saturation_rps"].as<double>(
          options.gyro_saturation_rps);
      options.acceleration_saturation_mps2 =
          solver["acceleration_saturation_mps2"].as<double>(
              options.acceleration_saturation_mps2);
      if (!std::isfinite(options.gyro_saturation_rps)
          || options.gyro_saturation_rps <= 0
          || !std::isfinite(options.acceleration_saturation_mps2)
          || options.acceleration_saturation_mps2 <= 0) {
        throw std::invalid_argument(
            "Point-LIO saturation limits must be positive");
      }
      creator = [options] { return pointlio::makeOutputFilter(options); };
    } else if (imu_model != "input") {
      throw std::invalid_argument(
          "Point-LIO imu_model must be input or output");
    }
    return std::make_unique<pointlio::Factory>([config, creator] {
      return std::make_unique<pointlio::PointLio>(config, creator);
    });
  }
}  // namespace pure::slam::detail
