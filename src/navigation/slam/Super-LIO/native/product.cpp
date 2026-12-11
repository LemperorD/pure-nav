#include "OctVoxMap/OctVoxMap.hpp"
#include "filter.hpp"
#include "parameters.hpp"
#include "slam/factory_registry.hpp"
#include "slam/lio_product.hpp"

namespace pure::slam::superlio {
  namespace {
    class OctVoxIndex final : public detail::ScanIndex {
      using Map = LI2Sup::OctVoxMap<core::Vec3f, float>;

    public:
      explicit OctVoxIndex(const Config& config) {
        map_.SetOptions(
            Map::Options(static_cast<float>(config.index_resolution_m),
                         config.max_map_points + 1));
      }
      void add(const std::vector<core::Vec3f>& points) override {
        map_.insert(Map::Points(points.begin(), points.end()));
      }
      detail::ScanNeighbors nearest(const core::Vec3d& point,
                                    double radius) override {
        Map::KNNHeapType top;
        map_.getTopK(point.cast<float>(), top);
        detail::ScanNeighbors result;
        for (int i = 0; i < top.count; ++i) {
          if (top.dist2_[i] <= radius * radius) {
            result.points[result.count++] = top.points_[i].cast<double>();
          }
        }
        return result;
      }
      int minimumNeighbors() const noexcept override {
        return 4;
      }
      bool refinesPoints() const noexcept override {
        return true;
      }

    private:
      Map map_;
    };
    std::unique_ptr<detail::ScanIndex> makeIndex(const Config& config) {
      return std::make_unique<OctVoxIndex>(config);
    }
    class SuperLio final : public LioSlam {
    public:
      explicit SuperLio(Config config)
          : LioSlam(makeFilter, makeIndex, detail::UpdatePolicy::kScan,
                    std::move(config)) {
      }
    };
    // Concrete product and factory adapt the upstream kernel to the core
    // contract.
    using Factory = core::NavigationFactory<SuperLio>;
  }  // namespace
}  // namespace pure::slam::superlio
namespace pure::slam::detail {
  std::unique_ptr<core::INavigationFactory> superFactory(
      Config config, const YAML::Node& profile) {
    config = superlio::loadParameters(std::move(config), profile);
    return std::make_unique<superlio::Factory>(
        [config] { return std::make_unique<superlio::SuperLio>(config); });
  }
}  // namespace pure::slam::detail
