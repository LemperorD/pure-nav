#include "slam/lio_product.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/QR>
#include <algorithm>
#include <map>
#include <tuple>

namespace pure::slam {
  namespace {
    using namespace core;
    using Key = std::tuple<long long, long long, long long>;
    Key key(const Vec3f& p, double size) {
      const core::Vec3d scaled = p.cast<double>() / size;
      if (!scaled.allFinite()
          || scaled.cwiseAbs().maxCoeff() >= static_cast<double>(
                 std::numeric_limits<long long>::max())) {
        throw std::overflow_error("map point exceeds voxel index range");
      }
      return {static_cast<long long>(std::floor(p.x() / size)),
              static_cast<long long>(std::floor(p.y() / size)),
              static_cast<long long>(std::floor(p.z() / size))};
    }
    bool validPose(const Pose3D& p) {
      return p.position.allFinite() && p.orientation.coeffs().allFinite()
          && std::abs(p.orientation.norm() - 1) < 1e-6;
    }
    Pose3D interpolate(const Pose3D& a, const Pose3D& b, double t) {
      return {a.position + (b.position - a.position) * t,
              a.orientation.slerp(t, b.orientation)};
    }
    Vec3d transform(const Pose3D& p, const Vec3d& v) {
      return p.orientation * v + p.position;
    }
    Eigen::Matrix3d skew(const Vec3d& v) {
      Eigen::Matrix3d s;
      s << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
      return s;
    }
  }  // namespace
  struct LioSlam::Impl {
    detail::FilterCreator filter_creator;
    detail::ScanIndexCreator index_creator;
    detail::UpdatePolicy policy;
    Config config;
    std::unique_ptr<detail::Filter> filter;
    bool initialized{false}, started{false}, cached{false};
    Timestamp time{};
    ImuSample last_imu;
    PointCloudMap prior, cloud;
    std::optional<TerrainInput> registered;
    NavigationState state;
    DataHeader previous;
    Timestamp previous_end{};
    LocalizationInput last_input;
    std::unique_ptr<detail::ScanIndex> index;
    std::map<Key, LidarPoint> voxels;
    std::vector<std::pair<Timestamp, Pose3D>> history;
    PointPlaneMatchStats match_stats;
    std::vector<double> match_residuals;

    Impl(detail::FilterCreator creator, detail::ScanIndexCreator make_index,
         detail::UpdatePolicy p, Config c)
        : filter_creator(std::move(creator)),
          index_creator(std::move(make_index)),
          policy(p),
          config(std::move(c)) {
      detail::validateParameters(config);
      if (!config.prior_map_path.empty()) {
        prior = detail::loadPriorMap(config.prior_map_path);
        if (prior.points.size() > config.max_map_points) {
          throw std::invalid_argument("prior map exceeds map.max_points");
        }
      }
    }
    void refreshSnapshot() {
      cloud.points.clear();
      cloud.points.reserve(voxels.size());
      for (const auto& item : voxels) {
        cloud.points.push_back(item.second);
      }
    }
    void reset() {
      registered.reset();
      filter = filter_creator();
      index = index_creator(config);
      started = false;
      cached = false;
      state = {};
      previous = {};
      history.clear();
      match_stats = {};
      match_residuals.clear();
      voxels.clear();
      cloud = {};
      cloud.header.frame = Frame::kMap;
      cloud.complete = true;
      std::vector<Vec3f> map_points;
      map_points.reserve(prior.points.size());
      for (const auto& p : prior.points) {
        if (voxels.emplace(key(p.position, config.voxel_size_m), p).second
            || index->refinesPoints()) {
          map_points.push_back(p.position);
        }
      }
      index->add(map_points);
      refreshSnapshot();
      initialized = true;
    }
    void validate(const LocalizationInput& input) const {
      const auto& s = input.scan;
      if (!s.complete || s.points.empty() || s.header.frame != Frame::kLidar
          || s.end_ns < s.header.stamp_ns || s.header.stamp_ns < 0
          || s.end_ns
                 > std::numeric_limits<Timestamp>::max() - config.validity_ns
          || input.imu.size() < 2) {
        throw std::invalid_argument(
            "SLAM requires a complete lidar scan and covering IMU history");
      }
      for (const auto& p : s.points) {
        if (!p.position.allFinite() || p.position.cwiseAbs().maxCoeff() > 1e6F
            || !std::isfinite(p.intensity)
            || p.offset_ns
                   > static_cast<std::uint64_t>(s.end_ns - s.header.stamp_ns)) {
          throw std::invalid_argument("invalid lidar point or point time");
        }
      }
      Timestamp prev = -1;
      for (const auto& m : input.imu) {
        if (m.header.stamp_ns <= prev || m.header.frame != Frame::kBase
            || !m.acceleration.allFinite() || !m.angular_velocity.allFinite()) {
          throw std::invalid_argument(
              "IMU must be finite, strictly ordered and in base frame");
        }
        if (prev >= 0
            && (m.header.stamp_ns - prev) * 1e-9 > config.max_imu_gap_s) {
          throw std::invalid_argument("IMU history contains a gap");
        }
        prev = m.header.stamp_ns;
      }
      const Timestamp begin = started ? time : s.header.stamp_ns;
      if (input.imu.front().header.stamp_ns > begin
          || input.imu.back().header.stamp_ns < s.end_ns) {
        throw std::invalid_argument(
            "IMU history does not cover integration interval");
      }
      if (cached
          && (s.header.session != previous.session
              || s.header.sequence <= previous.sequence
              || s.header.stamp_ns < previous_end)) {
        throw std::invalid_argument(
            "scan order/session changed; call init before a new stream");
      }
    }
    ImuSample imuAt(const LocalizationInput& input, Timestamp t) const {
      auto b = std::lower_bound(input.imu.begin(), input.imu.end(), t,
                                [](const ImuSample& m, Timestamp v) {
                                  return m.header.stamp_ns < v;
                                });
      if (b == input.imu.begin() || b->header.stamp_ns == t) {
        return *b;
      }
      const auto& a = *(b - 1);
      const double f = double(t - a.header.stamp_ns)
                     / double(b->header.stamp_ns - a.header.stamp_ns);
      ImuSample m = a;
      m.header.stamp_ns = t;
      m.acceleration = a.acceleration + (b->acceleration - a.acceleration) * f;
      m.angular_velocity = a.angular_velocity
                         + (b->angular_velocity - a.angular_velocity) * f;
      return m;
    }
    void advance(const LocalizationInput& input, Timestamp until) {
      for (const auto& m : input.imu) {
        if (m.header.stamp_ns <= time || m.header.stamp_ns >= until) {
          continue;
        }
        filter->predict(m, (m.header.stamp_ns - time) * 1e-9);
        filter->observeImu(m);
        time = m.header.stamp_ns;
        history.emplace_back(time, filter->pose());
      }
      if (until > time) {
        auto m = imuAt(input, until);
        filter->predict(m, (until - time) * 1e-9);
        const auto measured = std::lower_bound(
            input.imu.begin(), input.imu.end(), until,
            [](const ImuSample& sample, Timestamp stamp) {
              return sample.header.stamp_ns < stamp;
            });
        if (measured != input.imu.end() && measured->header.stamp_ns == until) {
          filter->observeImu(*measured);
        }
        time = until;
        history.emplace_back(time, filter->pose());
      }
      last_imu = imuAt(input, until);
    }
    detail::Observation observe(const Pose3D& pose,
                                const std::vector<Vec3d>& points,
                                std::size_t required) {
      std::vector<Eigen::Matrix<double, 1, 6>> rows;
      std::vector<double> errors;
      const auto rot = pose.orientation.toRotationMatrix();
      for (const auto& body : points) {
        const Vec3d world = transform(pose, body);
        // iVox and OctVox convert world coordinates to 32-bit voxel keys.
        if (!world.allFinite() || world.cwiseAbs().maxCoeff() > 1e6) {
          continue;
        }
        const auto neighbors = index->nearest(world,
                                              config.max_match_distance_m);
        if (neighbors.count < index->minimumNeighbors()) {
          continue;
        }
        const auto end = neighbors.points.begin() + neighbors.count;
        Vec3d center = Vec3d::Zero();
        for (auto p = neighbors.points.begin(); p != end; ++p) {
          center += *p;
        }
        center /= neighbors.count;
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::ColMajor, 5, 3> a(
            neighbors.count, 3);
        for (int i = 0; i < neighbors.count; ++i) {
          const Vec3d d = neighbors.points[i] - center;
          covariance += d * d.transpose();
          a.row(i) = neighbors.points[i].transpose();
        }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
        if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 1e-8
            || eig.eigenvalues()[0]
                   > config.plane_eigenvalue_ratio * eig.eigenvalues()[1]) {
          continue;
        }
        // The upstream observation models solve A*n=-1 and normalize the
        // fit. A plane through the origin uses the equivalent centered form.
        Vec3d normal = a.colPivHouseholderQr().solve(
            Eigen::VectorXd::Constant(neighbors.count, -1.));
        const double norm = normal.norm();
        double offset;
        if (norm > 1e-6 && std::abs(normal.dot(center) + 1.) < .1) {
          offset = 1. / norm;
          normal *= offset;
        } else {
          normal = eig.eigenvectors().col(0);
          offset = -normal.dot(center);
        }
        const double error = normal.dot(world) + offset;
        if (body.norm() <= 81 * error * error
            || std::any_of(neighbors.points.begin(), end, [&](const auto& p) {
                 return std::abs(normal.dot(p) + offset)
                      > config.plane_tolerance_m;
               })) {
          continue;
        }
        Eigen::Matrix<double, 1, 6> h;
        h.head<3>() = normal.transpose();
        h.tail<3>() = -normal.transpose() * rot * skew(body);
        rows.push_back(h);
        errors.push_back(-error);
      }
      if (rows.size() < required) {
        return {};
      }
      match_stats.matched_points += rows.size();
      for (const double error : errors) {
        match_residuals.push_back(std::abs(error));
      }
      detail::Observation o;
      o.h.resize(rows.size(), 6);
      o.residual.resize(rows.size());
      for (std::size_t i = 0; i < rows.size(); ++i) {
        o.h.row(i) = rows[i];
        o.residual[i] = errors[i];
      }
      return o;
    }
    bool sameInput(const LocalizationInput& a) const {
      if (!cached || a.scan.header.session != previous.session
          || a.scan.header.sequence != previous.sequence) {
        return false;
      }
      const auto& b = last_input;
      if (a.scan.header.stamp_ns != b.scan.header.stamp_ns
          || a.scan.end_ns != b.scan.end_ns
          || a.scan.header.frame != b.scan.header.frame
          || a.scan.complete != b.scan.complete
          || a.scan.points.size() != b.scan.points.size()
          || a.imu.size() != b.imu.size()) {
        throw std::invalid_argument("same scan identity with different data");
      }
      for (std::size_t i = 0; i < a.scan.points.size(); ++i) {
        const auto& x = a.scan.points[i];
        const auto& y = b.scan.points[i];
        if (x.position != y.position || x.offset_ns != y.offset_ns
            || x.intensity != y.intensity) {
          throw std::invalid_argument(
              "same scan identity with different points");
        }
      }
      for (std::size_t i = 0; i < a.imu.size(); ++i) {
        const auto& x = a.imu[i];
        const auto& y = b.imu[i];
        if (x.header.stamp_ns != y.header.stamp_ns
            || x.header.frame != y.header.frame
            || x.acceleration != y.acceleration
            || x.angular_velocity != y.angular_velocity) {
          throw std::invalid_argument(
              "same scan identity with different IMU data");
        }
      }
      return true;
    }
    void process(const LocalizationInput& input) {
      if (!initialized) {
        throw std::logic_error("call SLAM init before processing");
      }
      if (sameInput(input)) {
        return;
      }
      validate(input);
      if (config.mode == SlamMode::kLocalization && voxels.empty()) {
        throw std::logic_error("localization requires a prior map");
      }
      if (!started) {
        time = input.scan.header.stamp_ns;
        last_imu = imuAt(input, time);
        filter->reset(config, last_imu);
        started = true;
      }
      history.clear();
      history.emplace_back(time, filter->pose());
      match_stats = {};
      match_residuals.clear();
      match_stats.total_points = input.scan.points.size();
      std::vector<LidarPoint> ordered = input.scan.points;
      std::stable_sort(ordered.begin(), ordered.end(),
                       [](const auto& a, const auto& b) {
                         return a.offset_ns < b.offset_ns;
                       });
      const bool bootstrap = voxels.empty();
      bool matched = false;
      std::size_t point_matches = 0;
      std::vector<Vec3d> body_points;
      if (policy == detail::UpdatePolicy::kPoint) {
        // Point-LIO corrects at each distinct point time. Output-state IMU
        // updates occur only at actual IMU sample timestamps.
        for (std::size_t i = 0; i < ordered.size();) {
          auto stamp = input.scan.header.stamp_ns + ordered[i].offset_ns;
          advance(input, stamp);
          std::vector<Vec3d> group;
          do {
            group.push_back(transform(config.lidar_in_base,
                                      ordered[i].position.cast<double>()));
            ++i;
          } while (i < ordered.size()
                   && input.scan.header.stamp_ns + ordered[i].offset_ns
                          == stamp);
          if (!bootstrap) {
            filter->update([&](const auto& p) {
              auto o = observe(p, group, 1);
              point_matches += static_cast<std::size_t>(o.h.rows());
              return o;
            });
          }
          history.emplace_back(time, filter->pose());
        }
      }
      if (policy == detail::UpdatePolicy::kPoint) {
        matched = point_matches >= config.min_matches;
      }
      advance(input, input.scan.end_ns);
      const Pose3D predicted_end = filter->pose();
      // Transform each acquisition pose into scan-end body coordinates (motion
      // compensation).
      for (const auto& p : ordered) {
        Timestamp t = input.scan.header.stamp_ns + p.offset_ns;
        auto it = std::upper_bound(
            history.begin(), history.end(), t,
            [](Timestamp v, const auto& h) { return v < h.first; });
        Pose3D at = it == history.begin()
                      ? history.front().second
                      : (it == history.end()
                             ? history.back().second
                             : interpolate(
                                   (it - 1)->second, it->second,
                                   double(t - (it - 1)->first)
                                       / double(it->first - (it - 1)->first)));
        Vec3d world = transform(
            at, transform(config.lidar_in_base, p.position.cast<double>()));
        body_points.push_back(predicted_end.orientation.conjugate()
                              * (world - predicted_end.position));
      }
      if (policy != detail::UpdatePolicy::kPoint && !bootstrap) {
        matched = filter->update([&](const auto& p) {
          return observe(p, body_points, config.min_matches);
        });
      }
      state = {};
      state.header = input.scan.header;
      state.header.frame = Frame::kMap;
      state.header.stamp_ns = input.scan.end_ns;
      state.scan_sequence = input.scan.header.sequence;
      state.scan_session = input.scan.header.session;
      state.pose = filter->pose();
      state.pose.orientation.normalize();
      state.linear_velocity = filter->velocity();
      state.angular_velocity = filter->angularVelocity(last_imu);
      state.state = bootstrap ? LocalizationState::kInitializing
                  : matched   ? LocalizationState::kTracking
                              : LocalizationState::kDegraded;
      state.valid_until_ns = matched ? input.scan.end_ns + config.validity_ns
                                     : input.scan.end_ns;
      match_stats.matched = matched;
      if (!match_residuals.empty()) {
        double sum_squared = 0.0;
        for (const double value : match_residuals) {
          sum_squared += value * value;
        }
        match_stats.residual_rms_m = std::sqrt(sum_squared
                                               / match_residuals.size());
        std::vector<double> sorted = match_residuals;
        std::sort(sorted.begin(), sorted.end());
        const auto percentile_index = std::min<std::size_t>(
            sorted.size() - 1,
            static_cast<std::size_t>(std::ceil(sorted.size() * 0.95)) - 1);
        match_stats.residual_p95_m = sorted[percentile_index];
      }
      if (!validPose(state.pose) || !state.linear_velocity.allFinite()) {
        state.state = LocalizationState::kLost;
        state.valid_until_ns = input.scan.end_ns;
        initialized = false;  // reset is required after a numerical failure.
      }
      // Reuse the exact motion-compensated points used by the estimator, rather
      // than treating a moving raw scan as a rigid cloud at the final pose.
      registered.emplace();
      registered->state = state;
      registered->registered_scan.header = input.scan.header;
      registered->registered_scan.header.frame = state.header.frame;
      registered->registered_scan.end_ns = input.scan.end_ns;
      registered->registered_scan.complete = true;
      registered->sensor_pose.position = transform(
          state.pose, config.lidar_in_base.position);
      registered->sensor_pose.orientation = state.pose.orientation
                                          * config.lidar_in_base.orientation;
      for (std::size_t i = 0; i < body_points.size(); ++i) {
        LidarPoint point = ordered[i];
        point.position = transform(state.pose, body_points[i]).cast<float>();
        point.offset_ns = 0;
        registered->registered_scan.points.push_back(point);
      }
      if (config.mode == SlamMode::kMapping && (bootstrap || matched)
          && state.state != LocalizationState::kLost) {
        std::vector<Vec3f> map_points;
        map_points.reserve(body_points.size());
        for (std::size_t i = 0; i < body_points.size(); ++i) {
          LidarPoint p = ordered[i];
          p.position = transform(state.pose, body_points[i]).cast<float>();
          if (!p.position.allFinite()
              || p.position.cwiseAbs().maxCoeff() > 1e6F) {
            continue;
          }
          p.offset_ns = 0;
          const Key k = key(p.position, config.voxel_size_m);
          auto existing = voxels.find(k);
          if (existing != voxels.end()) {
            existing->second = p;
            if (index->refinesPoints()) {
              map_points.push_back(p.position);
            }
          } else if (voxels.size() < config.max_map_points) {
            voxels.emplace(k, p);
            map_points.push_back(p.position);
          }
        }
        index->add(map_points);
        cloud.header = state.header;
        cloud.end_ns = input.scan.end_ns;
        refreshSnapshot();
      }
      previous = input.scan.header;
      previous_end = input.scan.end_ns;
      last_input = input;
      cached = true;
    }
    using SlamMode = core::ISlam::SlamMode;
  };
  LioSlam::LioSlam(detail::FilterCreator creator,
                   detail::ScanIndexCreator index_creator,
                   detail::UpdatePolicy policy, Config config)
      : impl_(std::make_unique<Impl>(std::move(creator),
                                     std::move(index_creator), policy,
                                     std::move(config))) {
  }
  LioSlam::~LioSlam() = default;
  LioSlam::LioSlam(LioSlam&&) noexcept = default;
  LioSlam& LioSlam::operator=(LioSlam&&) noexcept = default;
  void LioSlam::init() {
    impl_->reset();
  }
  LioSlam::SlamMode LioSlam::getMode() const noexcept {
    return impl_->config.mode;
  }
  void LioSlam::setMode(SlamMode mode) {
    if (mode != SlamMode::kMapping && mode != SlamMode::kLocalization) {
      throw std::invalid_argument("invalid SLAM mode");
    }
    if (mode == SlamMode::kLocalization && impl_->prior.points.empty()) {
      throw std::logic_error("install prior map before localization");
    }
    impl_->config.mode = mode;
    impl_->reset();
  }
  void LioSlam::setPriorMap(const core::PointCloudMap& prior) {
    if (!prior.complete || prior.header.frame != core::Frame::kMap
        || prior.points.size() < 5
        || prior.points.size() > impl_->config.max_map_points) {
      throw std::invalid_argument("invalid prior map");
    }
    for (const auto& p : prior.points) {
      if (!p.position.allFinite() || p.position.cwiseAbs().maxCoeff() > 1e6F
          || !std::isfinite(p.intensity)) {
        throw std::invalid_argument("invalid prior point");
      }
    }
    impl_->prior = prior;
    impl_->reset();
  }
  core::NavigationState LioSlam::localize(
      const core::LocalizationInput& input) {
    impl_->process(input);
    return impl_->state;
  }
  std::optional<core::TerrainInput> LioSlam::registeredScan() const {
    return impl_->registered;
  }
  core::PointCloudMap LioSlam::map(const core::LocalizationInput& input) {
    if (getMode() != SlamMode::kMapping) {
      throw std::logic_error("map requires mapping mode");
    }
    impl_->process(input);
    return impl_->cloud;
  }
  PointPlaneMatchStats LioSlam::lastMatchStats() const {
    return impl_->match_stats;
  }
}  // namespace pure::slam
