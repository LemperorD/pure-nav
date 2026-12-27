#include <pcl/point_types.h>

#include <algorithm>
#include <memory>
#include <utility>
#include <vector>

#include "filter.hpp"
#include "ikd-Tree/ikd_Tree.h"
#include "parameters.hpp"
#include "slam/factory_registry.hpp"
#include "slam/lio_product.hpp"
#include "slam/scan_index.hpp"

namespace pure::slam::fastlio2 {
  namespace {
    /**
     * @brief 封装 FAST-LIO2 的增量 ikd-Tree 空间索引。
     * @note KD_TREE 内部包含大型重建队列，须堆分配并由单定位线程串行访问。
     */
    class IkdTreeIndex final : public detail::ScanIndex {
      using Tree = KD_TREE<pcl::PointXYZ>;

    public:
      explicit IkdTreeIndex(const Config& config)
          : tree_(std::make_unique<Tree>(
                0.5F, 0.6F, static_cast<float>(config.index_resolution_m))) {
      }

      void add(const std::vector<core::Vec3f>& points) override {
        if (points.empty()) {
          return;
        }
        Tree::PointVector cloud;
        cloud.reserve(points.size());
        for (const auto& point : points) {
          cloud.emplace_back(point.x(), point.y(), point.z());
        }
        if (!tree_->Root_Node) {
          tree_->Build(std::move(cloud));
          return;
        }
        tree_->Add_Points(cloud, true);
      }

      detail::ScanNeighbors nearest(const core::Vec3d& point,
                                    double radius) override {
        detail::ScanNeighbors result;
        if (!tree_->Root_Node) {
          return result;
        }
        candidates_.clear();
        distances_.clear();
        const pcl::PointXYZ query(static_cast<float>(point.x()),
                                  static_cast<float>(point.y()),
                                  static_cast<float>(point.z()));
        tree_->Nearest_Search(query, detail::ScanNeighbors::kLimit, candidates_,
                              distances_, static_cast<float>(radius));
        const int count = std::min<int>(static_cast<int>(candidates_.size()),
                                        detail::ScanNeighbors::kLimit);
        for (int i = 0; i < count; ++i) {
          result.points[result.count++] =
              candidates_[i].getVector3fMap().cast<double>();
        }
        return result;
      }

      int minimumNeighbors() const noexcept override {
        return detail::ScanNeighbors::kLimit;
      }

      bool refinesPoints() const noexcept override {
        return false;
      }

    private:
      std::unique_ptr<Tree> tree_;
      Tree::PointVector candidates_;
      std::vector<float> distances_;
    };

    std::unique_ptr<detail::ScanIndex> makeIndex(const Config& config) {
      return std::make_unique<IkdTreeIndex>(config);
    }

    class FastLio2 final : public LioSlam {
    public:
      explicit FastLio2(Config config)
          : LioSlam(makeFilter, makeIndex, detail::UpdatePolicy::kScan,
                    std::move(config)) {
      }
    };

    // 具体产品与具体工厂保留在算法内部，对外只通过统一注册表暴露。
    using Factory = core::NavigationFactory<FastLio2>;
  }  // namespace
}  // namespace pure::slam::fastlio2

namespace pure::slam::detail {
  std::unique_ptr<core::INavigationFactory> fastlio2Factory(
      Config config, const YAML::Node& profile) {
    config = fastlio2::loadParameters(std::move(config), profile);
    return std::make_unique<fastlio2::Factory>(
        [config] { return std::make_unique<fastlio2::FastLio2>(config); });
  }
}  // namespace pure::slam::detail
