#include "dynamic_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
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

    std::vector<DynamicObstacle> cluster(const TerrainInput& input,
                                         const DynamicTrackerOptions& options,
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
      std::vector<DynamicObstacle> clusters;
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
          points.insert(points.end(), found->second.begin(),
                        found->second.end());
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
        if (points.size() < 3) {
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
        clusters.push_back(object);
      }
      return clusters;
    }
  }  // namespace

  DynamicTracker::DynamicTracker(DynamicTrackerOptions options)
      : options_(options) {
    if (!finitePositive(options_.cluster_resolution_m)
        || options_.cluster_resolution_m > 2.0 || options_.min_speed_mps < 0
        || !std::isfinite(options_.min_speed_mps)
        || !finitePositive(options_.max_speed_mps)
        || !finitePositive(options_.association_gate_m)
        || !finitePositive(options_.measurement_noise_m)
        || !finitePositive(options_.process_noise_mps2)
        || !finitePositive(options_.prediction_valid_s)
        || !finitePositive(options_.max_coast_s) || options_.max_lost_frames < 1
        || options_.max_static_frames < 1 || options_.min_confirm_hits < 1
        || !finitePositive(options_.max_object_radius_m)) {
      throw std::invalid_argument("invalid dynamic tracker bounds");
    }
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

  std::vector<DynamicObstacle> DynamicTracker::update(
      const TerrainInput& input) {
    using namespace core;
    const auto& header = input.state.header;
    double dt = (header.stamp_ns - previous_header_.stamp_ns) * 1e-9;
    const bool continuous = header.session == previous_header_.session
                         && header.frame == previous_header_.frame && dt > 0
                         && dt <= .5;
    if (!continuous) {
      tracks_.clear();
      previous_clusters_.clear();
      last_output_.clear();
      next_track_id_ = 1;
      dt = 0;
    }
    if (!input.registered_scan.complete
        || input.registered_scan.header.frame != header.frame) {
      return last_output_;
    }
    const Timestamp valid_until_ns = header.stamp_ns
                                   + secondsToNs(options_.prediction_valid_s);
    auto detections = cluster(input, options_, valid_until_ns);
    std::vector<Vec3d> track_positions;
    track_positions.reserve(tracks_.size());
    for (auto& track : tracks_) {
      predict(track, header.stamp_ns);
      track_positions.push_back(track.state.head<3>());
    }
    std::vector<Vec3d> detection_positions;
    detection_positions.reserve(detections.size());
    for (const auto& detection : detections) {
      detection_positions.push_back(detection.position);
    }
    const auto assignment = assignTracks(track_positions, detection_positions,
                                         options_.association_gate_m);
    std::vector<bool> used(detections.size(), false);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      const int match = assignment[i];
      if (match >= 0) {
        used[static_cast<std::size_t>(match)] = true;
        updateWithMeasurement(tracks_[i],
                              detections[static_cast<std::size_t>(match)],
                              header.stamp_ns);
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
        const double candidate =
            (detections[j].position - previous_clusters_[i].position).norm();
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
      const Vec3d velocity =
          (detections[j].position - previous_clusters_[best].position) / dt;
      const double speed = velocity.head<2>().norm();
      if (speed < options_.min_speed_mps || speed > options_.max_speed_mps) {
        continue;
      }
      Track track;
      track.id = next_track_id_++;
      track.state.head<3>() = detections[j].position;
      track.state.tail<3>() = velocity;
      track.covariance.setZero();
      const double measured = options_.measurement_noise_m;
      track.covariance.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity()
                                         * (measured * measured);
      track.covariance.block<3, 3>(
          3, 3) = Eigen::Matrix3d::Identity()
                * std::max(1.0, 2.0 * measured * measured / (dt * dt));
      track.radius_m = detections[j].radius_m;
      // 候选航迹需连续多帧速度一致才确认，避免单帧质心漂移立即输出假目标。
      track.hits = 1;
      track.confirmed = options_.min_confirm_hits <= 1;
      track.confirm_velocity = velocity;
      track.still_frames = 0;
      track.state_stamp_ns = header.stamp_ns;
      track.observed_stamp_ns = header.stamp_ns;
      track.observed_header = header;
      track.observed_state = track.state;
      tracks_.push_back(track);
    }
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
    last_output_ = output(header.stamp_ns);
    previous_header_ = header;
    previous_clusters_ = std::move(detections);
    return last_output_;
  }
}  // namespace pure::perception
