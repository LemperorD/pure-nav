#include "perception/ROG-Map/rog_map.hpp"

#include <rog_map/prob_map.h>

#include "config/yaml.hpp"

namespace pure::perception {
  namespace {
    // ProbMap exposes the upstream mapping kernel without ROS subscriptions.
    class Kernel : public rog_map::ProbMap {
    public:
      explicit Kernel(const YAML::Node& root) {
        cfg_ = rog_map::Config(NativeParameters(root));
        initProbMap();
      }
      core::GridMap3D snapshot() const {
        core::GridMap3D grid;
        grid.resolution_m = getResolution();
        grid.width = sc_.map_size_i.x();
        grid.height = sc_.map_size_i.y();
        grid.depth = sc_.map_size_i.z();
        // Upstream bounds are cell centers; core origin is the minimum corner.
        grid.origin = local_map_bound_min_d_
                    - core::Vec3d::Constant(grid.resolution_m * 0.5);
        grid.cells.reserve(grid.width * grid.height * grid.depth);
        for (std::size_t z = 0; z < grid.depth; ++z) {
          for (std::size_t y = 0; y < grid.height; ++y) {
            for (std::size_t x = 0; x < grid.width; ++x) {
              const rog_map::Vec3f position =
                  grid.origin
                  + core::Vec3d(x + 0.5, y + 0.5, z + 0.5) * grid.resolution_m;
              const auto type = getGridType(position);
              grid.cells.push_back(
                  type == rog_map::OCCUPIED     ? core::Occupancy::kOccupied
                  : type == rog_map::KNOWN_FREE ? core::Occupancy::kFree
                                                : core::Occupancy::kUnknown);
            }
          }
        }
        return grid;
      }
      core::PointCloudMap distanceSlice(double z) const {
        core::PointCloudMap result;
        if (!esdf_map_ || !std::isfinite(z)) {
          return result;
        }
        rog_map::Vec3f low, high;
        esdf_map_->getUpdatedBbox(low, high);
        const double r = cfg_.esdf_resolution;
        // Query only the updated box, never stale sliding-buffer cells.
        z = std::floor(z / r) * r + r * .5;
        if (z < low.z() || z > high.z()) {
          return result;
        }
        const auto stride = std::max(
            1, static_cast<int>(std::ceil(
                   std::sqrt((high.x() - low.x()) * (high.y() - low.y())
                             / (r * r * 20000)))));
        for (double y = low.y(); y <= high.y(); y += r * stride) {
          for (double x = low.x(); x <= high.x(); x += r * stride) {
            const rog_map::Vec3f position(x, y, z);
            if (getGridType(position) == rog_map::UNKNOWN) {
              continue;
            }
            const double d = esdf_map_->getDistance(position);
            if (!std::isfinite(d) || std::abs(d) > 1000) {
              continue;
            }
            core::LidarPoint point;
            point.position = position.cast<float>();
            point.intensity = d;
            result.points.push_back(point);
          }
        }
        result.complete = true;
        return result;
      }
      void integrate(const rog_map::PointCloud& cloud,
                     const rog_map::Pose& pose) {
        // Upstream returns without integrating after an out-of-window jump.
        // Slide first so the current frame is retained even after a large move.
        if (!insideLocalMap(pose.first)) {
          slideAllMap(pose.first);
        }
        updateProbMap(cloud, pose);
      }
    };

    void validateConfig(const YAML::Node& root) {
      namespace cfg = common::config;
      cfg::keys(root, {"rog_map"}, "ROG-Map configuration");
      const auto c = root["rog_map"];
      if (!c) {
        throw std::invalid_argument("missing rog_map configuration");
      }
      cfg::keys(
          c,
          {"resolution", "inflation_resolution", "map_size", "map_sliding",
           "inflation_step", "unk_inflation_en", "frontier_extraction_en",
           "point_filt_num", "intensity_thresh", "virtual_ground_height",
           "virtual_ceil_height", "raycasting", "esdf"},
          "rog_map");
      cfg::keys(c["map_sliding"], {"enable", "threshold"},
                "rog_map.map_sliding");
      cfg::keys(c["esdf"], {"enable", "resolution", "local_update_box"},
                "rog_map.esdf");
      if (c["esdf"]["enable"].as<bool>()) {
        const double r = c["esdf"]["resolution"].as<double>();
        const auto box =
            c["esdf"]["local_update_box"].as<std::vector<double>>();
        const auto size = c["map_size"].as<std::vector<double>>();
        if (!std::isfinite(r) || r < c["resolution"].as<double>() || r > 10
            || box.size() != 3 || size.size() != 3) {
          throw std::invalid_argument("invalid ESDF resolution/box");
        }
        for (int i = 0; i < 3; ++i) {
          if (!std::isfinite(box[i]) || box[i] <= 0 || box[i] > size[i]) {
            throw std::invalid_argument("invalid ESDF update extent");
          }
        }
      }
      cfg::keys(c["raycasting"],
                {"enable", "batch_update_size", "ray_range", "local_update_box",
                 "p_hit", "p_miss", "p_min", "p_max", "p_occ", "p_free",
                 "unk_thresh"},
                "rog_map.raycasting");
      const double resolution = c["resolution"].as<double>();
      const double inflation = c["inflation_resolution"].as<double>();
      const auto size = c["map_size"].as<std::vector<double>>();
      const auto box =
          c["raycasting"]["local_update_box"].as<std::vector<double>>();
      const auto ranges =
          c["raycasting"]["ray_range"].as<std::vector<double>>();
      if (!std::isfinite(resolution) || resolution < 0.02
          || !std::isfinite(inflation) || inflation < resolution
          || inflation > 10 || size.size() != 3 || box.size() != 3
          || ranges.size() != 2) {
        throw std::invalid_argument("invalid ROG-Map dimensions or resolution");
      }
      double cells = 1;
      for (std::size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(size[i]) || size[i] < resolution || size[i] > 500
            || !std::isfinite(box[i]) || box[i] <= 0 || box[i] > size[i]) {
          throw std::invalid_argument("invalid ROG-Map extent");
        }
        cells *= std::ceil(size[i] / resolution) + 5;
      }
      if (cells > 4000000 || !std::isfinite(ranges[0])
          || !std::isfinite(ranges[1]) || ranges[0] <= 0
          || ranges[1] <= ranges[0] || ranges[1] > 500) {
        throw std::invalid_argument("ROG-Map exceeds memory/range limit");
      }
      const auto ray = c["raycasting"];
      for (const auto* key :
           {"p_hit", "p_miss", "p_min", "p_max", "p_occ", "p_free"}) {
        const double p = ray[key].as<double>();
        if (!std::isfinite(p) || p <= 0 || p >= 1) {
          throw std::invalid_argument("invalid ROG-Map probability");
        }
      }
      if (ray["p_miss"].as<double>() >= 0.5 || ray["p_hit"].as<double>() <= 0.5
          || !(ray["p_min"].as<double>() < ray["p_free"].as<double>()
               && ray["p_free"].as<double>() < 0.5
               && ray["p_occ"].as<double>() > 0.5
               && ray["p_occ"].as<double>() < ray["p_max"].as<double>())
          || ray["batch_update_size"].as<int>() != 1
          || !ray["enable"].as<bool>() || !c["map_sliding"]["enable"].as<bool>()
          || c["inflation_step"].as<int>() < 0
          || c["inflation_step"].as<int>() > 5
          || c["point_filt_num"].as<int>() < 1
          || c["unk_inflation_en"].as<bool>()
          || c["frontier_extraction_en"].as<bool>()
          || !std::isfinite(ray["unk_thresh"].as<double>())
          || ray["unk_thresh"].as<double>() <= 0
          || ray["unk_thresh"].as<double>() >= 1) {
        throw std::invalid_argument(
            "unsupported/invalid ROG-Map update parameters");
      }
      const double ground = c["virtual_ground_height"].as<double>();
      const double ceil = c["virtual_ceil_height"].as<double>();
      const double threshold = c["map_sliding"]["threshold"].as<double>();
      if (!std::isfinite(ground) || !std::isfinite(ceil) || ground >= ceil
          || std::abs(ground) > 1e6 || std::abs(ceil) > 1e6
          || !std::isfinite(threshold) || threshold < 0) {
        throw std::invalid_argument("invalid ROG-Map height/sliding bounds");
      }
    }
  }  // namespace

  struct RogMap::Impl {
    YAML::Node config;
    std::unique_ptr<Kernel> kernel;
    core::DataHeader previous;
    bool has_previous{false};
  };

  RogMap::RogMap(const std::filesystem::path& path)
      : impl_(std::make_unique<Impl>()) {
    impl_->config = common::config::load(path.empty() ? PURE_NAV_ROG_MAP_CONFIG
                                                      : path);
    validateConfig(impl_->config);
  }
  RogMap::~RogMap() = default;
  void RogMap::init() {
    impl_->kernel.reset();
    impl_->has_previous = false;
  }

  core::PointCloudMap RogMap::distanceSlice(double z) const {
    if (!impl_->kernel || !impl_->has_previous) {
      return {};
    }
    auto result = impl_->kernel->distanceSlice(z);
    result.header = impl_->previous;
    result.end_ns = result.header.stamp_ns;
    return result;
  }

  std::shared_ptr<const core::GridMap3D> RogMap::update(
      const core::TerrainInput& input) {
    const auto& state = input.state;
    const auto& scan = input.registered_scan;
    if (state.state != core::LocalizationState::kTracking) {
      init();
      return {};
    }
    const auto& pose = input.sensor_pose;
    if (!scan.complete || scan.points.empty()
        || (scan.header.frame != core::Frame::kMap
            && scan.header.frame != core::Frame::kOdom)
        || scan.header.frame != state.header.frame
        || scan.header.session != state.scan_session
        || scan.header.sequence != state.scan_sequence
        || scan.end_ns != state.header.stamp_ns
        || scan.header.stamp_ns > scan.end_ns || !pose.position.allFinite()
        || pose.position.cwiseAbs().maxCoeff() > 1e6
        || !pose.orientation.coeffs().allFinite()
        || std::abs(pose.orientation.norm() - 1) > 1e-6) {
      throw std::invalid_argument(
          "ROG-Map requires a matching registered scan and sensor pose");
    }
    if (impl_->has_previous && state.header.session == impl_->previous.session
        && state.header.frame == impl_->previous.frame
        && (scan.header.sequence <= impl_->previous.sequence
            || state.header.stamp_ns <= impl_->previous.stamp_ns)) {
      throw std::invalid_argument("ROG-Map scan is duplicate or out of order");
    }
    rog_map::PointCloud cloud;
    cloud.reserve(scan.points.size());
    for (const auto& p : scan.points) {
      if (!p.position.allFinite() || p.position.cwiseAbs().maxCoeff() > 1e6F
          || !std::isfinite(p.intensity)) {
        throw std::invalid_argument("invalid ROG-Map point");
      }
      rog_map::PclPoint point{};
      point.x = p.position.x();
      point.y = p.position.y();
      point.z = p.position.z();
      point.intensity = p.intensity;
      cloud.push_back(point);
    }
    if (!impl_->kernel || state.header.session != impl_->previous.session
        || state.header.frame != impl_->previous.frame) {
      impl_->kernel = std::make_unique<Kernel>(impl_->config);
    }
    impl_->kernel->integrate(cloud, {pose.position, pose.orientation});
    auto grid = std::make_shared<core::GridMap3D>(impl_->kernel->snapshot());
    grid->header = state.header;
    impl_->previous = state.header;
    impl_->previous.sequence = scan.header.sequence;
    impl_->has_previous = true;
    return grid;
  }
}  // namespace pure::perception
