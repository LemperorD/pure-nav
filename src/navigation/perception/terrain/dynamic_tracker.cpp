#include "dynamic_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace pure::perception {
  namespace {
    using namespace core;

    Timestamp secondsToNs(double seconds) {
      return static_cast<Timestamp>(std::llround(seconds * 1e9));
    }

    bool finitePositive(double value) {
      return std::isfinite(value) && value > 0;
    }

    constexpr double kEpsilon = 1e-9;

    // Minimum-cost one-to-one assignment for a small set of tracks. Detections
    // outside every track's gate are dropped before padding, so static clutter
    // does not inflate the matrix. Rows without a feasible match stay -1.
    std::vector<int> assignTracks(const std::vector<Vec3d>& tracks,
                                  const std::vector<Vec3d>& detections,
                                  double gate) {
      std::vector<int> result(tracks.size(), -1);
      if (tracks.empty() || detections.empty()) {
        return result;
      }
      std::vector<int> candidates;
      candidates.reserve(detections.size());
      for (std::size_t j = 0; j < detections.size(); ++j) {
        for (const auto& track : tracks) {
          if ((track - detections[j]).norm() <= gate) {
            candidates.push_back(static_cast<int>(j));
            break;
          }
        }
      }
      if (candidates.empty()) {
        return result;
      }
      const int rows = static_cast<int>(tracks.size());
      const int cols = static_cast<int>(candidates.size());
      const int size = std::max(rows, cols);
      const double big = gate + 1.0;
      const auto index = [](int value) {
        return static_cast<std::size_t>(value);
      };
      std::vector<std::vector<double>> cost(
          index(size + 1), std::vector<double>(index(size + 1), big));
      for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
          const double distance = (tracks[index(i)]
                                   - detections[index(candidates[index(j)])])
                                      .norm();
          cost[index(i + 1)][index(j + 1)] = std::min(distance, big);
        }
      }
      std::vector<double> u(index(size + 1), 0.0), v(index(size + 1), 0.0);
      std::vector<int> p(index(size + 1), 0), way(index(size + 1), 0);
      for (int i = 1; i <= size; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<double> minimum(index(size + 1),
                                    std::numeric_limits<double>::infinity());
        std::vector<bool> used(index(size + 1), false);
        do {
          used[index(j0)] = true;
          const int i0 = p[index(j0)];
          int j1 = 0;
          double delta = std::numeric_limits<double>::infinity();
          for (int j = 1; j <= size; ++j) {
            if (used[index(j)]) {
              continue;
            }
            const double current = cost[index(i0)][index(j)] - u[index(i0)]
                                 - v[index(j)];
            if (current < minimum[index(j)]) {
              minimum[index(j)] = current;
              way[index(j)] = j0;
            }
            if (minimum[index(j)] < delta) {
              delta = minimum[index(j)];
              j1 = j;
            }
          }
          for (int j = 0; j <= size; ++j) {
            if (used[index(j)]) {
              u[index(p[index(j)])] += delta;
              v[index(j)] -= delta;
            } else {
              minimum[index(j)] -= delta;
            }
          }
          j0 = j1;
        } while (p[index(j0)] != 0);
        do {
          const int j1 = way[index(j0)];
          p[index(j0)] = p[index(j1)];
          j0 = j1;
        } while (j0 != 0);
      }
      for (int j = 1; j <= cols; ++j) {
        const int row = p[index(j)] - 1;
        if (row < 0 || row >= rows) {
          continue;
        }
        if (cost[index(row + 1)][index(j)] <= gate) {
          result[index(row)] = candidates[index(j - 1)];
        }
      }
      return result;
    }
  }  // namespace

  MotionEvidence evaluateMotionEvidence(const TrackCandidate& candidate,
                                        const DynamicTrackerOptions& options) {
    MotionEvidence evidence;
    const auto& observations = candidate.observations;
    if (observations.size() < 2) {
      return evidence;
    }
    for (std::size_t i = 0; i < observations.size(); ++i) {
      if (!observations[i].center_xy.allFinite()
          || !std::isfinite(observations[i].radius_m)) {
        return {};
      }
      if (i > 0 && observations[i].stamp_ns <= observations[i - 1].stamp_ns) {
        return {};
      }
    }
    const Timestamp first_stamp = observations.front().stamp_ns;
    const double duration = (observations.back().stamp_ns - first_stamp) * 1e-9;
    if (!std::isfinite(duration) || duration <= 0) {
      return {};
    }
    const double count = static_cast<double>(observations.size());
    double mean_t = 0.0;
    Eigen::Vector2d mean_p = Eigen::Vector2d::Zero();
    for (const auto& observation : observations) {
      mean_t += (observation.stamp_ns - first_stamp) * 1e-9 / count;
      mean_p += observation.center_xy / count;
    }
    double denominator = 0.0;
    Eigen::Vector2d numerator = Eigen::Vector2d::Zero();
    double path_length = 0.0;
    for (std::size_t i = 0; i < observations.size(); ++i) {
      const double t = (observations[i].stamp_ns - first_stamp) * 1e-9;
      const double dt = t - mean_t;
      denominator += dt * dt;
      numerator += dt * (observations[i].center_xy - mean_p);
      if (i > 0) {
        path_length +=
            (observations[i].center_xy - observations[i - 1].center_xy).norm();
      }
    }
    Eigen::Vector2d velocity = Eigen::Vector2d::Zero();
    if (denominator > kEpsilon) {
      velocity = numerator / denominator;
    }
    const Eigen::Vector2d last_observation = observations.back().center_xy;
    const Eigen::Vector2d first_observation = observations.front().center_xy;
    // 累计净位移与路径长度都只在 XY 平面中计算，避免高度抖动触发运动。
    const double displacement = (last_observation - first_observation).norm();
    const double consistency = displacement / std::max(path_length, kEpsilon);
    double residual_square_sum = 0.0;
    for (const auto& observation : observations) {
      const double t = (observation.stamp_ns - first_stamp) * 1e-9;
      const Eigen::Vector2d fitted = mean_p + velocity * (t - mean_t);
      residual_square_sum += (observation.center_xy - fitted).squaredNorm();
    }
    const double rms = std::sqrt(residual_square_sum / count);
    const double speed = velocity.norm();

    evidence.velocity_mps = velocity;
    evidence.duration_s = duration;
    evidence.displacement_m = displacement;
    evidence.path_length_m = path_length;
    evidence.direction_consistency = consistency;
    evidence.regression_rms_m = rms;
    evidence.confirmed =
        static_cast<int>(observations.size()) >= options.confirmation_min_hits
        && duration + 1e-12 >= options.confirmation_min_span_s
        && displacement + 1e-12 >= options.confirmation_min_displacement_m
        && speed >= options.min_speed_mps && speed <= options.max_speed_mps
        && consistency + 1e-12 >= options.direction_consistency_min
        && rms <= options.regression_rms_max_m + 1e-12;
    return evidence;
  }

  std::vector<DynamicTracker::Detection> DynamicTracker::cluster(
      const TerrainInput& input, const DynamicTrackerOptions& options,
      Timestamp valid_until_ns) {
    const auto& header = input.state.header;
    using Key = std::pair<int, int>;
    std::map<Key, std::vector<Vec3d>> bins;
    const double resolution = options.cluster_resolution_m;
    for (const auto& point : input.registered_scan.points) {
      const Vec3d p = point.position.cast<double>();
      const Vec3d relative = p - input.state.pose.position;
      // The tracker deliberately works on the ground layer. Static walls,
      // ceilings and terrain continuations are guarded by terrain/volume.
      if (!p.allFinite() || relative.z() < .12 || relative.z() > 2.
          || relative.head<2>().norm() > 12.) {
        continue;
      }
      bins[{static_cast<int>(std::floor(p.x() / resolution)),
            static_cast<int>(std::floor(p.y() / resolution))}]
          .push_back(p);
    }
    std::vector<DynamicTracker::Detection> clusters;
    while (!bins.empty()) {
      std::deque<Key> queue{bins.begin()->first};
      std::vector<Vec3d> points;
      while (!queue.empty()) {
        const auto key = queue.front();
        queue.pop_front();
        const auto found = bins.find(key);
        if (found == bins.end()) {
          continue;
        }
        points.insert(points.end(), found->second.begin(), found->second.end());
        bins.erase(found);
        for (int y = -1; y <= 1; ++y) {
          for (int x = -1; x <= 1; ++x) {
            const Key neighbor{key.first + x, key.second + y};
            if (bins.count(neighbor)) {
              queue.push_back(neighbor);
            }
          }
        }
      }
      if (points.size()
          < static_cast<std::size_t>(options.min_cluster_points)) {
        continue;
      }
      DynamicObstacle object;
      object.header = header;
      for (const auto& p : points) {
        object.position += p;
      }
      object.position /= static_cast<double>(points.size());
      for (const auto& p : points) {
        object.radius_m = std::max(object.radius_m,
                                   (p - object.position).norm());
      }
      // 墙体等静态结构即使只露出局部，包围球半径也远超运动目标；过大的
      // 聚类不建航迹，从源头抑制可见面变化引起的质心漂移假航迹。
      if (object.radius_m > options.max_object_radius_m) {
        continue;
      }
      // Filter self-body clusters after clustering rather than removing
      // near-body points. Point filtering clips static walls and surfaces
      // differently as the robot moves; their centroid then appears to
      // move and creates false dynamic tracks. A cluster centered inside
      // the chassis footprint is self-return or an already-overlapping
      // object, so it cannot be treated as a free-space target.
      const double body_radius =
          .5 * std::hypot(input.robot.length_m, input.robot.width_m)
          + input.robot.safety_margin_m;
      if ((object.position.head<2>() - input.state.pose.position.head<2>())
              .norm()
          < body_radius) {
        continue;
      }
      object.radius_m += .25;
      object.valid_until_ns = valid_until_ns;
      DynamicTracker::Detection detection;
      detection.object = object;
      detection.points = std::move(points);
      clusters.push_back(std::move(detection));
    }
    return clusters;
  }

  void DynamicTracker::matchForeground(const PointCloudMap& scan,
                                       const PointCloudMap& foreground,
                                       std::vector<Detection>& detections) {
    if (!foreground.complete || foreground.points.empty()
        || foreground.header.sequence != scan.header.sequence
        || foreground.header.session != scan.header.session
        || foreground.header.frame != scan.header.frame
        || foreground.header.stamp_ns != scan.header.stamp_ns
        || foreground.end_ns != scan.end_ns) {
      return;
    }
    // 分割器原样拷贝扫描点。精确匹配 XYZ 可避免按包围球匹配时把证据借给邻簇。
    std::set<std::array<float, 3>> points;
    for (const auto& source : foreground.points) {
      const auto& p = source.position;
      if (p.allFinite()) {
        points.insert({p.x(), p.y(), p.z()});
      }
    }
    for (auto& detection : detections) {
      std::size_t matches = 0;
      for (const auto& point : detection.points) {
        const Vec3f p = point.cast<float>();
        matches += points.erase({p.x(), p.y(), p.z()});
      }
      detection.moving_support = matches >= 3
                              && matches * 5 >= detection.points.size();
    }
  }

  DynamicTracker::DynamicTracker(DynamicTrackerOptions options)
      : options_(options) {
    const auto confirmation = options_.confirmation;
    const bool valid_confirmation = confirmation == ConfirmationMode::kLegacy
                                 || confirmation == ConfirmationMode::kCurrent
                                 || confirmation == ConfirmationMode::kWindow;
    const auto& s = options_.static_support;
    const bool valid_static =
        !s.enabled
        || (finitePositive(s.resolution_m) && s.min_observation_frames >= 1
            && std::isfinite(s.min_duration_s) && s.min_duration_s >= 0
            && std::isfinite(s.support_ratio) && s.support_ratio >= 0
            && s.support_ratio <= 1 && finitePositive(s.local_radius_m));
    if (!valid_confirmation || !valid_static
        || !finitePositive(options_.cluster_resolution_m)
        || options_.cluster_resolution_m > 2.0 || options_.min_speed_mps < 0
        || !std::isfinite(options_.min_speed_mps)
        || !finitePositive(options_.max_speed_mps)
        || !finitePositive(options_.association_gate_m)
        || !finitePositive(options_.measurement_noise_m)
        || !finitePositive(options_.process_noise_mps2)
        || !finitePositive(options_.prediction_valid_s)
        || !finitePositive(options_.max_coast_s) || options_.max_lost_frames < 1
        || options_.max_static_frames < 1 || options_.min_confirm_hits < 1
        || !finitePositive(options_.max_object_radius_m)
        || options_.min_cluster_points < 3
        || !finitePositive(options_.confirmation_window_s)
        || options_.confirmation_min_hits < 1
        || !std::isfinite(options_.confirmation_min_span_s)
        || options_.confirmation_min_span_s < 0
        || !std::isfinite(options_.confirmation_min_displacement_m)
        || options_.confirmation_min_displacement_m < 0
        || !std::isfinite(options_.direction_consistency_min)
        || options_.direction_consistency_min < 0
        || options_.direction_consistency_min > 1
        || !finitePositive(options_.regression_rms_max_m)
        || options_.max_candidate_count < 1
        || options_.max_candidate_observations < 1
        || !finitePositive(options_.max_frame_gap_s)) {
      throw std::invalid_argument("invalid dynamic tracker bounds");
    }
  }

  void DynamicTracker::reset() {
    tracks_.clear();
    candidates_.clear();
    previous_clusters_.clear();
    last_output_.clear();
    static_voxels_.clear();
    previous_header_ = {};
    next_track_id_ = 1;
    stats_.active_tracks = 0;
    stats_.active_candidates = 0;
  }

  void DynamicTracker::predict(Track& track, Timestamp stamp_ns) {
    const double dt = (stamp_ns - track.state_stamp_ns) * 1e-9;
    if (!(dt > 0) || dt > 2.0) {
      track.state_stamp_ns = stamp_ns;
      return;
    }
    Eigen::Matrix<double, 6, 6> transition =
        Eigen::Matrix<double, 6, 6>::Identity();
    transition.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity() * dt;
    const double variance = options_.process_noise_mps2
                          * options_.process_noise_mps2;
    const double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt;
    Eigen::Matrix<double, 6, 6> noise = Eigen::Matrix<double, 6, 6>::Zero();
    noise.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity()
                            * (variance * dt4 / 4.);
    noise.block<3, 3>(0, 3) = Eigen::Matrix3d::Identity()
                            * (variance * dt3 / 2.);
    noise.block<3, 3>(3, 0) = noise.block<3, 3>(0, 3);
    noise.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * (variance * dt2);
    track.state = transition * track.state;
    track.covariance = transition * track.covariance * transition.transpose()
                     + noise;
    track.state_stamp_ns = stamp_ns;
  }

  void DynamicTracker::updateWithMeasurement(Track& track,
                                             const DynamicObstacle& measurement,
                                             Timestamp stamp_ns) {
    const double measured = options_.measurement_noise_m;
    const Eigen::Matrix3d noise = Eigen::Matrix3d::Identity()
                                * (measured * measured);
    const Eigen::Vector3d innovation = measurement.position
                                     - track.state.head<3>();
    const Eigen::Matrix3d innovation_covariance =
        track.covariance.block<3, 3>(0, 0) + noise;
    const Eigen::Matrix<double, 6, 3> gain = track.covariance.block<6, 3>(0, 0)
                                           * innovation_covariance.inverse();
    track.state += gain * innovation;
    const Eigen::Matrix<double, 6, 6> identity =
        Eigen::Matrix<double, 6, 6>::Identity();
    // H selects position, so K H has the same left block as K. Joseph form
    // keeps the covariance symmetric and positive semidefinite.
    Eigen::Matrix<double, 6, 6> update = identity;
    update.block<6, 3>(0, 0) -= gain;
    track.covariance = update * track.covariance * update.transpose()
                     + gain * noise * gain.transpose();
    track.radius_m = std::max(measurement.radius_m, track.radius_m * 0.95);
    // 速度方向与大小连续一致才累计确认次数，防止墙体质心漂移等单帧假速度
    // 被当成运动目标。已确认航迹不因速度变化回退，避免加速或转向时丢目标。
    const core::Vec3d velocity = track.state.tail<3>();
    if (track.confirmed
        || consistentVelocity(track.confirm_velocity, velocity)) {
      ++track.hits;
    } else {
      track.hits = 1;
    }
    track.confirm_velocity = velocity;
    track.confirmed = track.confirmed
                   || track.hits >= options_.min_confirm_hits;
    track.lost_frames = 0;
    // 动态障碍位于地面，竖直方向质心漂移多来自遮挡或可见面变化，不能
    // 作为运动证据；速度门限只比较水平分量。
    track.still_frames = velocity.head<2>().norm() >= options_.min_speed_mps
                           ? 0
                           : track.still_frames + 1;
    track.observed_stamp_ns = stamp_ns;
    track.observed_header = measurement.header;
    track.observed_state = track.state;
  }

  bool DynamicTracker::consistentVelocity(const core::Vec3d& a,
                                          const core::Vec3d& b) const {
    const double na = a.head<2>().norm(), nb = b.head<2>().norm();
    if (na < options_.min_speed_mps || nb < options_.min_speed_mps) {
      return false;
    }
    if (a.head<2>().dot(b.head<2>()) < .707 * na * nb) {
      return false;
    }
    return std::max(na, nb) <= 2. * std::min(na, nb);
  }

  std::uint64_t DynamicTracker::voxelKey(const Vec3d& point) const {
    const double resolution = options_.static_support.resolution_m;
    constexpr long long kOffset = 1LL << 20;
    constexpr long long kLimit = (1LL << 21) - 1;
    const auto quantize = [&](double value) {
      const long long index = static_cast<long long>(
          std::floor(value / resolution));
      return static_cast<std::uint64_t>(std::clamp(index, -kOffset, kLimit));
    };
    const auto qx = quantize(point.x()) + static_cast<std::uint64_t>(kOffset);
    const auto qy = quantize(point.y()) + static_cast<std::uint64_t>(kOffset);
    const auto qz = quantize(point.z()) + static_cast<std::uint64_t>(kOffset);
    return (qx << 42) | (qy << 21) | qz;
  }

  bool DynamicTracker::isStableVoxel(const Vec3d& point) const {
    const auto found = static_voxels_.find(voxelKey(point));
    if (found == static_voxels_.end()) {
      return false;
    }
    const auto& info = found->second;
    return info.frames >= options_.static_support.min_observation_frames
        && (info.last_stamp_ns - info.first_stamp_ns) * 1e-9 + 1e-12
               >= options_.static_support.min_duration_s;
  }

  void DynamicTracker::computeStaticSupport(
      std::vector<Detection>& detections) const {
    if (!options_.static_support.enabled) {
      return;
    }
    for (auto& detection : detections) {
      if (detection.points.empty()) {
        continue;
      }
      std::size_t support = 0;
      for (const auto& point : detection.points) {
        if (isStableVoxel(point)) {
          ++support;
        }
      }
      detection.static_support_ratio = static_cast<double>(support)
                                     / static_cast<double>(
                                           detection.points.size());
    }
  }

  void DynamicTracker::updateStaticVoxels(const TerrainInput& input) {
    if (!options_.static_support.enabled) {
      return;
    }
    // 先查询历史、再更新本帧；运动候选或确认航迹附近只延续已有静态体素，
    // 不创建新体素，避免移动目标沿途写入稳定静态背景。
    struct Exclusion {
      Eigen::Vector2d center;
      double radius;
    };
    std::vector<Exclusion> exclusions;
    for (const auto& track : tracks_) {
      if (!track.confirmed
          || track.state.tail<3>().head<2>().norm() < options_.min_speed_mps) {
        continue;
      }
      exclusions.push_back({track.state.head<2>(), track.radius_m + 0.25});
    }
    for (const auto& candidate : candidates_) {
      if (candidate.candidate.observations.size() < 2) {
        continue;
      }
      const auto evidence = evaluateMotionEvidence(candidate.candidate,
                                                   options_);
      if (evidence.velocity_mps.norm() < options_.min_speed_mps) {
        continue;
      }
      exclusions.push_back(
          {candidate.last_position.head<2>(), candidate.radius_m + 0.25});
    }
    const auto& header = input.state.header;
    const Timestamp stamp = header.stamp_ns;
    const double local_radius = options_.static_support.local_radius_m;
    const Eigen::Vector2d robot_xy = input.state.pose.position.head<2>();
    std::unordered_set<std::uint64_t, VoxelKeyHash> observed_this_frame;
    observed_this_frame.reserve(input.registered_scan.points.size());
    for (const auto& source : input.registered_scan.points) {
      const Vec3d point = source.position.cast<double>();
      if (!point.allFinite()) {
        continue;
      }
      if ((point.head<2>() - robot_xy).norm() > local_radius) {
        continue;
      }
      const auto key = voxelKey(point);
      if (!observed_this_frame.insert(key).second) {
        continue;
      }
      bool excluded = false;
      for (const auto& exclusion : exclusions) {
        if ((point.head<2>() - exclusion.center).norm() <= exclusion.radius) {
          excluded = true;
          break;
        }
      }
      auto found = static_voxels_.find(key);
      if (excluded && found == static_voxels_.end()) {
        continue;
      }
      if (found == static_voxels_.end()) {
        VoxelInfo info;
        info.frames = 1;
        info.first_stamp_ns = stamp;
        info.last_stamp_ns = stamp;
        static_voxels_.emplace(key, info);
      } else {
        ++found->second.frames;
        found->second.last_stamp_ns = stamp;
      }
    }
  }

  std::vector<DynamicObstacle> DynamicTracker::output(Timestamp now) const {
    std::vector<DynamicObstacle> result;
    for (const auto& track : tracks_) {
      if (!track.confirmed) {
        continue;
      }
      if (track.still_frames > 0) {
        continue;
      }
      if (now >= track.observed_stamp_ns + secondsToNs(options_.max_coast_s)
          || track.lost_frames > options_.max_lost_frames) {
        continue;
      }
      DynamicObstacle object;
      object.header = track.observed_header;
      object.position = track.observed_state.head<3>();
      object.velocity = track.observed_state.tail<3>();
      if (!object.position.allFinite() || !object.velocity.allFinite()) {
        continue;
      }
      object.radius_m = track.radius_m;
      object.valid_until_ns = track.observed_stamp_ns
                            + secondsToNs(options_.prediction_valid_s);
      object.track_id = track.id;
      object.confirmed = true;
      result.push_back(object);
    }
    std::sort(result.begin(), result.end(),
              [](const DynamicObstacle& a, const DynamicObstacle& b) {
                return a.track_id < b.track_id;
              });
    return result;
  }

  std::vector<DynamicObstacle> DynamicTracker::updateLegacyOrCurrent(
      const TerrainInput& input, const DataHeader& header, double dt,
      const std::vector<Detection>& detections, Timestamp valid_until_ns) {
    (void)input;
    (void)valid_until_ns;
    std::vector<Vec3d> track_positions;
    track_positions.reserve(tracks_.size());
    for (auto& track : tracks_) {
      predict(track, header.stamp_ns);
      track_positions.push_back(track.state.head<3>());
    }
    std::vector<Vec3d> detection_positions;
    detection_positions.reserve(detections.size());
    for (const auto& detection : detections) {
      detection_positions.push_back(detection.object.position);
    }
    const auto assignment = assignTracks(track_positions, detection_positions,
                                         options_.association_gate_m);
    if (std::getenv("PN_TRACKER_DEBUG")) {
      std::cerr << "frame " << header.sequence << " tracks=" << tracks_.size()
                << " dets=" << detections.size();
      for (std::size_t i = 0; i < tracks_.size(); ++i) {
        std::cerr << " T" << i << "=" << track_positions[i].transpose();
      }
      for (std::size_t j = 0; j < detections.size(); ++j) {
        std::cerr << " D" << j << "=" << detection_positions[j].transpose()
                  << " r=" << detections[j].object.radius_m;
      }
      std::cerr << "\n";
    }
    std::vector<bool> used(detections.size(), false);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      const int match = assignment[i];
      if (match >= 0) {
        used[static_cast<std::size_t>(match)] = true;
        auto& track = tracks_[i];
        const auto& detection = detections[static_cast<std::size_t>(match)];
        updateWithMeasurement(track, detection.object, header.stamp_ns);
        // 有遮挡证据时最多提前一帧，仍需两次方向一致的速度估计。
        if (detection.moving_support && track.hits >= 2
            && track.hits >= options_.min_confirm_hits - 1) {
          track.confirmed = true;
        }
      } else {
        ++tracks_[i].lost_frames;
      }
    }
    std::vector<bool> previous_used(previous_clusters_.size(), false);
    for (std::size_t j = 0; j < detections.size(); ++j) {
      if (used[j]) {
        continue;
      }
      std::size_t best = previous_clusters_.size();
      double distance = options_.association_gate_m;
      for (std::size_t i = 0; i < previous_clusters_.size(); ++i) {
        if (previous_used[i]) {
          continue;
        }
        const double candidate = (detections[j].object.position
                                  - previous_clusters_[i].position)
                                     .norm();
        if (candidate < distance) {
          distance = candidate;
          best = i;
        }
      }
      if (best == previous_clusters_.size()) {
        continue;
      }
      previous_used[best] = true;
      if (!(dt > 0)) {
        continue;
      }
      const Vec3d velocity = (detections[j].object.position
                              - previous_clusters_[best].position)
                           / dt;
      const double speed = velocity.head<2>().norm();
      if (speed < options_.min_speed_mps || speed > options_.max_speed_mps) {
        continue;
      }
      Track track;
      track.id = next_track_id_++;
      track.state.head<3>() = detections[j].object.position;
      track.state.tail<3>() = velocity;
      track.covariance.setZero();
      const double measured = options_.measurement_noise_m;
      track.covariance.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity()
                                         * (measured * measured);
      track.covariance.block<3, 3>(
          3, 3) = Eigen::Matrix3d::Identity()
                * std::max(1.0, 2.0 * measured * measured / (dt * dt));
      track.radius_m = detections[j].object.radius_m;
      // 旧版两帧差分确认直接输出；当前模式需连续多帧速度一致才确认。
      if (options_.confirmation == ConfirmationMode::kLegacy) {
        track.hits = 2;
        track.confirmed = true;
      } else {
        track.hits = 1;
        track.confirmed = options_.min_confirm_hits <= 1;
      }
      track.confirm_velocity = velocity;
      track.still_frames = 0;
      track.state_stamp_ns = header.stamp_ns;
      track.observed_stamp_ns = header.stamp_ns;
      track.observed_header = header;
      track.observed_state = track.state;
      tracks_.push_back(track);
    }
    const auto before = tracks_.size();
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [&](const Track& track) {
                         return track.lost_frames > options_.max_lost_frames
                             || track.still_frames > options_.max_static_frames
                             || header.stamp_ns
                                    >= track.observed_stamp_ns
                                           + secondsToNs(options_.max_coast_s);
                       }),
        tracks_.end());
    stats_.tracks_removed += before - tracks_.size();
    previous_clusters_.clear();
    previous_clusters_.reserve(detections.size());
    for (const auto& detection : detections) {
      previous_clusters_.push_back(detection.object);
    }
    return output(header.stamp_ns);
  }

  std::vector<DynamicObstacle> DynamicTracker::updateWindow(
      const TerrainInput& input, const DataHeader& header, double dt,
      const std::vector<Detection>& detections, Timestamp valid_until_ns) {
    (void)input;
    (void)valid_until_ns;
    std::vector<Vec3d> track_positions;
    track_positions.reserve(tracks_.size());
    for (auto& track : tracks_) {
      predict(track, header.stamp_ns);
      track_positions.push_back(track.state.head<3>());
    }
    std::vector<Vec3d> detection_positions;
    detection_positions.reserve(detections.size());
    for (const auto& detection : detections) {
      detection_positions.push_back(detection.object.position);
    }
    std::vector<bool> used(detections.size(), false);
    const auto assignment = assignTracks(track_positions, detection_positions,
                                         options_.association_gate_m);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      const int match = assignment[i];
      if (match >= 0) {
        used[static_cast<std::size_t>(match)] = true;
        updateWithMeasurement(
            tracks_[i], detections[static_cast<std::size_t>(match)].object,
            header.stamp_ns);
      } else {
        ++tracks_[i].lost_frames;
      }
    }

    // 剩余检测先与候选航迹一对一关联，未分配检测才创建新候选。
    std::vector<std::size_t> remaining;
    for (std::size_t j = 0; j < detections.size(); ++j) {
      if (!used[j]) {
        remaining.push_back(j);
      }
    }
    std::vector<Vec3d> candidate_predictions(candidates_.size());
    for (std::size_t i = 0; i < candidates_.size(); ++i) {
      const auto& candidate = candidates_[i];
      const auto evidence = evaluateMotionEvidence(candidate.candidate,
                                                   options_);
      const double age = std::max(
          0.0, (header.stamp_ns - candidate.observed_stamp_ns) * 1e-9);
      Eigen::Vector2d predicted =
          candidate.candidate.observations.back().center_xy;
      if (evidence.duration_s > 0 && age <= options_.max_frame_gap_s) {
        predicted += evidence.velocity_mps * age;
      }
      candidate_predictions[i] = Vec3d(predicted.x(), predicted.y(),
                                       candidate.last_position.z());
    }
    std::vector<Vec3d> remaining_positions;
    remaining_positions.reserve(remaining.size());
    for (const auto index : remaining) {
      remaining_positions.push_back(detections[index].object.position);
    }
    const double candidate_gate = std::min(
        options_.association_gate_m,
        options_.max_speed_mps * (dt > 0 ? dt : 0.0) + 0.05);
    const auto candidate_assignment = assignTracks(
        candidate_predictions, remaining_positions, candidate_gate);
    std::vector<bool> candidate_matched(candidates_.size(), false);
    for (std::size_t i = 0; i < candidates_.size(); ++i) {
      const int match = candidate_assignment[i];
      if (match < 0) {
        continue;
      }
      candidate_matched[i] = true;
      const auto detection_index = remaining[static_cast<std::size_t>(match)];
      const auto& detection = detections[detection_index];
      used[detection_index] = true;
      auto& candidate = candidates_[i];
      MotionObservation observation;
      observation.stamp_ns = header.stamp_ns;
      observation.center_xy =
          detection.object.position.head<2>().cast<double>();
      observation.radius_m = detection.object.radius_m;
      observation.point_count = detection.points.size();
      candidate.candidate.observations.push_back(observation);
      candidate.candidate.consecutive_hits++;
      candidate.last_position = detection.object.position;
      candidate.radius_m = detection.object.radius_m;
      candidate.moving_support = detection.moving_support;
      candidate.static_support_ratio = detection.static_support_ratio;
      candidate.observed_header = header;
      candidate.observed_stamp_ns = header.stamp_ns;
    }

    const Timestamp window_ns = secondsToNs(options_.confirmation_window_s);
    const Timestamp gap_ns = secondsToNs(options_.max_frame_gap_s);
    // 新检测创建候选；候选不分配公开 track_id。
    for (std::size_t j = 0; j < detections.size(); ++j) {
      if (used[j]) {
        continue;
      }
      if (candidates_.size()
          >= static_cast<std::size_t>(options_.max_candidate_count)) {
        continue;
      }
      CandidateState candidate;
      candidate.last_position = detections[j].object.position;
      candidate.radius_m = detections[j].object.radius_m;
      candidate.moving_support = detections[j].moving_support;
      candidate.static_support_ratio = detections[j].static_support_ratio;
      candidate.observed_header = header;
      candidate.observed_stamp_ns = header.stamp_ns;
      MotionObservation observation;
      observation.stamp_ns = header.stamp_ns;
      observation.center_xy =
          detections[j].object.position.head<2>().cast<double>();
      observation.radius_m = detections[j].object.radius_m;
      observation.point_count = detections[j].points.size();
      candidate.candidate.observations.push_back(observation);
      candidate.candidate.consecutive_hits = 1;
      candidates_.push_back(std::move(candidate));
      ++stats_.candidates_created;
    }

    // 统一裁剪过期观测并评估候选运动证据。
    std::vector<CandidateState> retained;
    retained.reserve(candidates_.size());
    for (auto& candidate : candidates_) {
      auto& observations = candidate.candidate.observations;
      while (!observations.empty()
             && header.stamp_ns - observations.front().stamp_ns > window_ns) {
        observations.pop_front();
      }
      while (static_cast<int>(observations.size())
             > options_.max_candidate_observations) {
        observations.pop_front();
      }
      if (observations.empty()
          || header.stamp_ns - candidate.observed_stamp_ns > gap_ns) {
        continue;
      }
      auto gates = options_;
      if (candidate.moving_support
          && candidate.observed_stamp_ns == header.stamp_ns) {
        // 20 Hz 的相邻两帧可给出一次速度估计。仍检查净位移、速度、
        // 方向、残差和稳定体素，不能仅凭分割结果给静止物体分配航迹。
        gates.confirmation_min_hits = std::min(gates.confirmation_min_hits, 2);
        gates.confirmation_min_span_s = std::min(gates.confirmation_min_span_s,
                                                 .05);
        gates.confirmation_min_displacement_m = std::min(
            gates.confirmation_min_displacement_m, .06);
      }
      const auto evidence = evaluateMotionEvidence(candidate.candidate, gates);
      candidate.candidate.displacement_m = evidence.displacement_m;
      candidate.candidate.direction_consistency =
          evidence.direction_consistency;
      candidate.candidate.regression_rms_m = evidence.regression_rms_m;
      if (!evidence.confirmed) {
        retained.push_back(std::move(candidate));
        continue;
      }
      if (options_.static_support.enabled
          && candidate.static_support_ratio
                 > options_.static_support.support_ratio) {
        ++stats_.candidates_suppressed;
        continue;
      }
      Track track;
      track.id = next_track_id_++;
      track.state.head<3>() = candidate.last_position;
      track.state.tail<3>() = Vec3d(evidence.velocity_mps.x(),
                                    evidence.velocity_mps.y(), 0.0);
      track.covariance.setZero();
      const double measured = options_.measurement_noise_m;
      track.covariance.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity()
                                         * (measured * measured);
      const double span = std::max(0.05, evidence.duration_s);
      track.covariance.block<3, 3>(
          3, 3) = Eigen::Matrix3d::Identity()
                * std::max(0.04, 2.0 * measured * measured / (span * span));
      track.radius_m = candidate.radius_m;
      track.hits = static_cast<int>(candidate.candidate.observations.size());
      track.confirmed = true;
      track.confirm_velocity = track.state.tail<3>();
      track.still_frames = 0;
      track.state_stamp_ns = header.stamp_ns;
      track.observed_stamp_ns = header.stamp_ns;
      track.observed_header = header;
      track.observed_state = track.state;
      tracks_.push_back(std::move(track));
      ++stats_.candidates_confirmed;
    }
    candidates_ = std::move(retained);

    const auto before = tracks_.size();
    tracks_.erase(
        std::remove_if(tracks_.begin(), tracks_.end(),
                       [&](const Track& track) {
                         return track.lost_frames > options_.max_lost_frames
                             || track.still_frames > options_.max_static_frames
                             || header.stamp_ns
                                    >= track.observed_stamp_ns
                                           + secondsToNs(options_.max_coast_s);
                       }),
        tracks_.end());
    stats_.tracks_removed += before - tracks_.size();
    previous_clusters_.clear();
    return output(header.stamp_ns);
  }

  std::vector<DynamicObstacle> DynamicTracker::update(
      const TerrainInput& input, const PointCloudMap* foreground) {
    using namespace core;
    ++stats_.frames;
    const auto& header = input.state.header;
    double dt = (header.stamp_ns - previous_header_.stamp_ns) * 1e-9;
    const bool continuous = header.session == previous_header_.session
                         && header.frame == previous_header_.frame && dt > 0
                         && dt <= options_.max_frame_gap_s;
    if (!continuous) {
      const bool had_previous = stats_.frames > 1;
      tracks_.clear();
      candidates_.clear();
      previous_clusters_.clear();
      previous_header_ = {};
      last_output_.clear();
      static_voxels_.clear();
      next_track_id_ = 1;
      if (had_previous) {
        ++stats_.resets;
      }
      dt = 0;
    }
    if (!input.registered_scan.complete
        || input.registered_scan.header.frame != header.frame) {
      stats_.active_tracks = tracks_.size();
      stats_.active_candidates = candidates_.size();
      return last_output_;
    }
    const Timestamp valid_until_ns = header.stamp_ns
                                   + secondsToNs(options_.prediction_valid_s);
    auto detections = cluster(input, options_, valid_until_ns);
    if (foreground) {
      matchForeground(input.registered_scan, *foreground, detections);
    }
    computeStaticSupport(detections);
    std::vector<DynamicObstacle> result;
    if (options_.confirmation == ConfirmationMode::kWindow) {
      result = updateWindow(input, header, dt, detections, valid_until_ns);
    } else {
      result = updateLegacyOrCurrent(input, header, dt, detections,
                                     valid_until_ns);
    }
    updateStaticVoxels(input);
    previous_header_ = header;
    last_output_ = std::move(result);
    stats_.active_tracks = tracks_.size();
    stats_.active_candidates = candidates_.size();
    return last_output_;
  }
}  // namespace pure::perception
