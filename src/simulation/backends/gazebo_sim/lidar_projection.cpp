#include "lidar_projection.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <algorithm>
#include <cmath>

namespace pure::simulation {
  void LidarPoseHistory::record(double time_s, const core::Pose3D& pose) {
    if (!samples_.empty() && time_s < samples_.back().time_s) {
      samples_.clear();
    }
    if (!samples_.empty() && time_s == samples_.back().time_s) {
      samples_.back().pose = pose;
      return;
    }
    samples_.push_back({time_s, pose});
    while (samples_.size() > 8192
           || (samples_.size() > 2 && time_s - samples_.front().time_s > 2.)) {
      samples_.pop_front();
    }
  }

  std::optional<core::Pose3D> LidarPoseHistory::at(double time_s) const {
    // Nanosecond message stamps and duration<double> can round differently.
    constexpr double tolerance = 1e-8;
    if (!std::isfinite(time_s) || samples_.empty()
        || time_s < samples_.front().time_s - tolerance
        || time_s > samples_.back().time_s + tolerance) {
      return std::nullopt;
    }
    const auto upper = std::lower_bound(
        samples_.begin(), samples_.end(), time_s,
        [](const Sample& sample, double time) { return sample.time_s < time; });
    if (upper == samples_.begin()) {
      return upper->pose;
    }
    if (upper == samples_.end()) {
      return samples_.back().pose;
    }
    const auto& lower = *std::prev(upper);
    const double fraction = (time_s - lower.time_s)
                          / (upper->time_s - lower.time_s);
    core::Pose3D pose;
    pose.position = lower.pose.position
                  + fraction * (upper->pose.position - lower.pose.position);
    pose.orientation = lower.pose.orientation.slerp(fraction,
                                                    upper->pose.orientation);
    return pose;
  }

  core::PointCloudMap projectLidarScan(const gz::msgs::LaserScan& m,
                                       const core::Pose3D& map_from_lidar,
                                       const core::DataHeader& header) {
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = false;
    const auto count = static_cast<std::uint64_t>(m.count())
                     * m.vertical_count();
    const auto& rotation = map_from_lidar.orientation;
    const auto& origin = map_from_lidar.position;
    if (header.frame != core::Frame::kMap || count == 0 || count > 1000000
        || count != static_cast<std::uint64_t>(m.ranges_size())
        || !rotation.coeffs().allFinite()
        || std::abs(rotation.norm() - 1) > 1e-4 || !origin.allFinite()
        || !std::isfinite(m.angle_min()) || !std::isfinite(m.angle_step())
        || !std::isfinite(m.vertical_angle_min())
        || !std::isfinite(m.vertical_angle_step())
        || !std::isfinite(m.range_min()) || !std::isfinite(m.range_max())
        || m.range_min() < 0 || m.range_max() <= m.range_min()) {
      return scan;
    }
    // world_pose is not a substitute for the model/link semantic frame chain.
    // Resolve that chain from the ECM at acquisition time, once, before here.
    scan.points.reserve(count);
    for (uint32_t row = 0; row < m.vertical_count(); ++row) {
      const double elevation = m.vertical_angle_min()
                             + row * m.vertical_angle_step();
      for (uint32_t col = 0; col < m.count(); ++col) {
        const auto index = row * m.count() + col;
        const double range = m.ranges(index);
        if (!std::isfinite(range) || range < m.range_min()
            || range >= m.range_max()) {
          continue;
        }
        const double angle = m.angle_min() + col * m.angle_step();
        const core::Vec3d local(range * std::cos(elevation) * std::cos(angle),
                                range * std::cos(elevation) * std::sin(angle),
                                range * std::sin(elevation));
        core::LidarPoint p;
        p.position = (origin + rotation * local).cast<float>();
        p.intensity = index < static_cast<uint32_t>(m.intensities_size())
                        ? static_cast<float>(m.intensities(index))
                        : 1.f;
        scan.points.push_back(p);
      }
    }
    scan.complete = true;
    return scan;
  }
}  // namespace pure::simulation
#endif
