#include "lidar_projection.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <algorithm>
#include <cmath>

namespace pure::simulation {
  namespace {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;

    bool validLaserScanHeader(const gz::msgs::LaserScan& m) {
      const auto count = static_cast<std::uint64_t>(m.count())
                       * m.vertical_count();
      return count > 0 && count <= 1000000
          && count == static_cast<std::uint64_t>(m.ranges_size())
          && std::isfinite(m.angle_min()) && std::isfinite(m.angle_step())
          && std::isfinite(m.vertical_angle_min())
          && std::isfinite(m.vertical_angle_step())
          && std::isfinite(m.range_min()) && std::isfinite(m.range_max())
          && m.range_min() >= 0.0 && m.range_max() > m.range_min();
    }

    bool validRange(const gz::msgs::LaserScan& m, double range) {
      return std::isfinite(range) && range >= m.range_min()
          && range < m.range_max();
    }

    // Sample a continuous (azimuth, elevation) direction from the GPU spherical
    // depth grid using edge-preserving inverse-range bilinear interpolation.
    bool sampleSphericalRange(const gz::msgs::LaserScan& m, double azimuth_rad,
                              double elevation_rad, double& out_range,
                              float& out_intensity) {
      const uint32_t cols = m.count();
      const uint32_t rows = m.vertical_count();
      const double h_step = m.angle_step();
      const double v_step = m.vertical_angle_step();

      // Normalize azimuth into [angle_min, angle_min + 2*pi).
      double d_az = std::fmod(azimuth_rad - m.angle_min(), kTwoPi);
      if (d_az < 0.0) {
        d_az += kTwoPi;
      }
      double u = 0.0;
      const double h_span = cols > 1
                              ? std::abs(h_step) * static_cast<double>(cols - 1)
                              : 0.0;
      const bool wrap_h = cols > 1
                       && h_span >= (kTwoPi - 2.0 * std::abs(h_step) - 1e-4);
      if (cols > 1 && std::abs(h_step) > 1e-12) {
        u = d_az / h_step;
        if (!wrap_h && (u < -0.5 || u > static_cast<double>(cols - 1) + 0.5)) {
          return false;
        }
      }

      double v = 0.0;
      if (rows > 1 && std::abs(v_step) > 1e-12) {
        v = (elevation_rad - m.vertical_angle_min()) / v_step;
        if (v < -0.5 || v > static_cast<double>(rows - 1) + 0.5) {
          return false;
        }
      }

      const int c0_raw = static_cast<int>(std::floor(u));
      const int r0_raw = static_cast<int>(std::floor(v));
      const double fu = std::clamp(u - static_cast<double>(c0_raw), 0.0, 1.0);
      const double fv = std::clamp(v - static_cast<double>(r0_raw), 0.0, 1.0);

      auto wrapCol = [&](int c) -> uint32_t {
        if (wrap_h) {
          int m_col = c % static_cast<int>(cols);
          if (m_col < 0) {
            m_col += static_cast<int>(cols);
          }
          return static_cast<uint32_t>(m_col);
        }
        return static_cast<uint32_t>(
            std::clamp(c, 0, static_cast<int>(cols) - 1));
      };
      auto clampRow = [&](int r) -> uint32_t {
        return static_cast<uint32_t>(
            std::clamp(r, 0, static_cast<int>(rows) - 1));
      };

      const uint32_t c0 = wrapCol(c0_raw);
      const uint32_t c1 = wrapCol(c0_raw + 1);
      const uint32_t r0 = clampRow(r0_raw);
      const uint32_t r1 = clampRow(r0_raw + 1);

      const uint32_t idx00 = r0 * cols + c0;
      const uint32_t idx10 = r0 * cols + c1;
      const uint32_t idx01 = r1 * cols + c0;
      const uint32_t idx11 = r1 * cols + c1;

      const double d00 = m.ranges(idx00);
      const double d10 = m.ranges(idx10);
      const double d01 = m.ranges(idx01);
      const double d11 = m.ranges(idx11);

      const bool v00 = validRange(m, d00);
      const bool v10 = validRange(m, d10);
      const bool v01 = validRange(m, d01);
      const bool v11 = validRange(m, d11);

      auto readIntensity = [&](uint32_t idx) -> float {
        return idx < static_cast<uint32_t>(m.intensities_size())
                 ? static_cast<float>(m.intensities(idx))
                 : 1.f;
      };

      // Bilinear inverse-range interpolation on smooth surfaces preserves
      // planar walls/floors; depth discontinuities fall back to the nearest
      // cell to prevent flying ghost points between foreground obstacles and
      // walls.
      if (v00 && v10 && v01 && v11) {
        const double d_min = std::min({d00, d10, d01, d11});
        const double d_max = std::max({d00, d10, d01, d11});
        const double jump_thresh = std::max(0.15, 0.04 * d_min);
        if (d_max - d_min <= jump_thresh && d_min > 1e-6) {
          const double inv_r = (1.0 - fu) * (1.0 - fv) / d00
                             + fu * (1.0 - fv) / d10 + (1.0 - fu) * fv / d01
                             + fu * fv / d11;
          out_range = 1.0 / inv_r;
          const uint32_t nearest = (fv < 0.5) ? (fu < 0.5 ? idx00 : idx10)
                                              : (fu < 0.5 ? idx01 : idx11);
          out_intensity = readIntensity(nearest);
          return validRange(m, out_range);
        }
      }

      // Edge or partially invalid cell: pick nearest valid neighbor.
      const uint32_t nearest = (fv < 0.5) ? (fu < 0.5 ? idx00 : idx10)
                                          : (fu < 0.5 ? idx01 : idx11);
      const double nearest_d = m.ranges(nearest);
      if (validRange(m, nearest_d)) {
        out_range = nearest_d;
        out_intensity = readIntensity(nearest);
        return true;
      }
      return false;
    }
  }  // namespace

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
    const auto& rotation = map_from_lidar.orientation;
    const auto& origin = map_from_lidar.position;
    if (header.frame != core::Frame::kMap || !validLaserScanHeader(m)
        || !rotation.coeffs().allFinite()
        || std::abs(rotation.norm() - 1) > 1e-4 || !origin.allFinite()) {
      return scan;
    }
    const auto count = static_cast<std::uint64_t>(m.count())
                     * m.vertical_count();
    // world_pose is not a substitute for the model/link semantic frame chain.
    // Resolve that chain from the ECM at acquisition time, once, before here.
    scan.points.reserve(count);
    for (uint32_t row = 0; row < m.vertical_count(); ++row) {
      const double elevation = m.vertical_angle_min()
                             + row * m.vertical_angle_step();
      for (uint32_t col = 0; col < m.count(); ++col) {
        const auto index = row * m.count() + col;
        const double range = m.ranges(index);
        if (!validRange(m, range)) {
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

  core::PointCloudMap projectLidarScanNonRepetitive(
      const gz::msgs::LaserScan& m, const core::Pose3D& map_from_lidar,
      const core::DataHeader& header, double source_time_s,
      const Mid360ScanConfig& config) {
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = false;
    const auto& rotation = map_from_lidar.orientation;
    const auto& origin = map_from_lidar.position;
    if (header.frame != core::Frame::kMap || !validLaserScanHeader(m)
        || !rotation.coeffs().allFinite()
        || std::abs(rotation.norm() - 1) > 1e-4 || !origin.allFinite()) {
      return scan;
    }

    // Clamp vertical scan bounds to the actual GPU sensor FoV.
    Mid360ScanConfig effective = config;
    const double sensor_v_min = std::min(
        m.vertical_angle_min(),
        m.vertical_angle_min()
            + (m.vertical_count() > 1
                   ? (m.vertical_count() - 1) * m.vertical_angle_step()
                   : 0.0));
    const double sensor_v_max = std::max(
        m.vertical_angle_min(),
        m.vertical_angle_min()
            + (m.vertical_count() > 1
                   ? (m.vertical_count() - 1) * m.vertical_angle_step()
                   : 0.0));
    effective.min_elevation_rad = std::max(effective.min_elevation_rad,
                                           sensor_v_min);
    effective.max_elevation_rad = std::min(effective.max_elevation_rad,
                                           sensor_v_max);
    if (effective.max_elevation_rad < effective.min_elevation_rad) {
      effective.min_elevation_rad = sensor_v_min;
      effective.max_elevation_rad = sensor_v_max;
    }

    scan.points.reserve(effective.samples_per_frame);
    for (std::size_t i = 0; i < effective.samples_per_frame; ++i) {
      const Mid360Ray ray = sampleMid360Ray(source_time_s, i, effective);
      double range = 0.0;
      float intensity = 1.f;
      if (!sampleSphericalRange(m, ray.azimuth_rad, ray.elevation_rad, range,
                                intensity)) {
        continue;
      }
      const core::Vec3d local = mid360RayDirection(ray) * range;
      core::LidarPoint p;
      p.position = (origin + rotation * local).cast<float>();
      p.intensity = intensity;
      p.offset_ns = ray.offset_ns;
      scan.points.push_back(p);
    }
    scan.complete = true;
    return scan;
  }

  core::PointCloudMap extractRawLidarScanNonRepetitive(
      const gz::msgs::LaserScan& m, const core::DataHeader& header,
      double source_time_s, const Mid360ScanConfig& config) {
    core::PointCloudMap scan;
    scan.header = header;
    scan.header.frame = core::Frame::kLidar;
    scan.end_ns = header.stamp_ns;
    scan.complete = false;
    if (!validLaserScanHeader(m)) {
      return scan;
    }

    Mid360ScanConfig effective = config;
    const double sensor_v_min = std::min(
        m.vertical_angle_min(),
        m.vertical_angle_min()
            + (m.vertical_count() > 1
                   ? (m.vertical_count() - 1) * m.vertical_angle_step()
                   : 0.0));
    const double sensor_v_max = std::max(
        m.vertical_angle_min(),
        m.vertical_angle_min()
            + (m.vertical_count() > 1
                   ? (m.vertical_count() - 1) * m.vertical_angle_step()
                   : 0.0));
    effective.min_elevation_rad = std::max(effective.min_elevation_rad,
                                           sensor_v_min);
    effective.max_elevation_rad = std::min(effective.max_elevation_rad,
                                           sensor_v_max);
    if (effective.max_elevation_rad < effective.min_elevation_rad) {
      effective.min_elevation_rad = sensor_v_min;
      effective.max_elevation_rad = sensor_v_max;
    }

    scan.points.reserve(effective.samples_per_frame);
    for (std::size_t i = 0; i < effective.samples_per_frame; ++i) {
      const Mid360Ray ray = sampleMid360Ray(source_time_s, i, effective);
      double range = 0.0;
      float intensity = 1.f;
      if (!sampleSphericalRange(m, ray.azimuth_rad, ray.elevation_rad, range,
                                intensity)) {
        continue;
      }
      const core::Vec3d local = mid360RayDirection(ray) * range;
      core::LidarPoint p;
      p.position = local.cast<float>();
      p.intensity = intensity;
      // Preserve zero intra-frame offset when instantaneous_scan is reported.
      p.offset_ns = 0;
      scan.points.push_back(p);
    }
    scan.complete = true;
    return scan;
  }
}  // namespace pure::simulation
#endif
