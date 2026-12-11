#include "m_detector.hpp"

#include <m-detector/DynObjFilter.h>

#include "config/yaml.hpp"

namespace pure::perception {
  struct MDetector::Impl {
    YAML::Node parameters;
    std::unique_ptr<DynObjFilter> filter;
    core::DataHeader previous;
    core::Timestamp first_stamp{0};
    std::uint64_t scan_session{0};
    std::uint64_t scan_sequence{0};
    bool started{false};
  };

  MDetector::MDetector(const std::filesystem::path& config)
      : impl_(std::make_unique<Impl>()) {
    const auto root = common::config::load(
        config.empty() ? std::filesystem::path(PURE_NAV_M_DETECTOR_CONFIG)
                       : config);
    common::config::keys(root, {"dyn_obj"}, "M-detector configuration");
    impl_->parameters = root["dyn_obj"];
    if (!impl_->parameters.IsMap()) {
      throw std::invalid_argument(
          "M-detector requires a dyn_obj parameter map");
    }
    init();
  }
  MDetector::~MDetector() = default;

  void MDetector::init() {
    auto filter = std::make_unique<DynObjFilter>();
    filter->init(impl_->parameters);
    impl_->filter = std::move(filter);
    impl_->started = false;
  }

  core::PointCloudMap MDetector::movingPoints(const core::TerrainInput& input) {
    const auto& state = input.state;
    const auto& scan = input.registered_scan;
    const auto& pose = input.sensor_pose;
    if (state.state != core::LocalizationState::kTracking) {
      if (impl_->started) {
        init();
      }
      return {};
    }
    if (!scan.complete || scan.header.stamp_ns < 0
        || scan.header.stamp_ns > scan.end_ns
        || (scan.header.frame != core::Frame::kMap
            && scan.header.frame != core::Frame::kOdom)
        || scan.header.frame != state.header.frame
        || scan.header.session != state.scan_session
        || scan.header.sequence != state.scan_sequence
        || scan.end_ns != state.header.stamp_ns || !pose.position.allFinite()
        || pose.position.cwiseAbs().maxCoeff() > 1e6
        || !pose.orientation.coeffs().allFinite()
        || std::abs(pose.orientation.norm() - 1.) > 1e-6
        || scan.points.size()
               > static_cast<std::size_t>(impl_->filter->points_num_perframe)) {
      throw std::invalid_argument(
          "M-detector requires a matching registered scan and sensor pose");
    }
    const bool same_stream = impl_->started
                          && state.header.session == impl_->previous.session
                          && state.header.frame == impl_->previous.frame
                          && scan.header.session == impl_->scan_session;
    if (same_stream
        && (scan.header.sequence <= impl_->scan_sequence
            || scan.end_ns <= impl_->previous.stamp_ns)) {
      throw std::invalid_argument(
          "M-detector scan is duplicate or out of order");
    }

    const auto sensor_from_world = pose.orientation.conjugate();
    auto cloud = pcl::make_shared<PointCloudXYZI>();
    cloud->reserve(scan.points.size());
    for (const auto& source : scan.points) {
      if (!source.position.allFinite()
          || source.position.cwiseAbs().maxCoeff() > 1e6F
          || !std::isfinite(source.intensity)) {
        throw std::invalid_argument("invalid M-detector point");
      }
      const core::Vec3d local =
          sensor_from_world * (source.position.cast<double>() - pose.position);
      PointType point{};
      point.x = local.x();
      point.y = local.y();
      point.z = local.z();
      point.intensity = source.intensity;
      cloud->push_back(point);
    }

    const double previous_age = (scan.end_ns - impl_->previous.stamp_ns) * 1e-9;
    const auto& filter = *impl_->filter;
    const double history_duration =
        filter.buffer_delay + filter.max_depth_map_num * filter.depth_map_dur;
    if (!same_stream || previous_age > history_duration) {
      if (impl_->started) {
        init();
      }
      impl_->first_stamp = scan.end_ns;
    }
    core::PointCloudMap result;
    result.header = scan.header;
    result.end_ns = scan.end_ns;
    result.complete = true;
    if (!cloud->empty()) {
      auto& active = *impl_->filter;
      active.filter(cloud, pose.orientation.toRotationMatrix(), pose.position,
                    (scan.end_ns - impl_->first_stamp) * 1e-9);
      const auto& tags = active.cluster_coupled ? active.dyn_tag_cluster
                                                : active.dyn_tag_origin;
      for (std::size_t i = 0; i < tags.size(); ++i) {
        if (tags[i] > 0) {
          result.points.push_back(scan.points[i]);
        }
      }
    }
    impl_->previous = state.header;
    impl_->scan_session = scan.header.session;
    impl_->scan_sequence = scan.header.sequence;
    impl_->started = true;
    return result;
  }
}  // namespace pure::perception
