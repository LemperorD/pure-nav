#include "autoaim_common/tracker/product.hpp"

#include <Eigen/Geometry>
#include <stdexcept>

#include "autoaim_common/tracker/prediction.hpp"

namespace pure::autoaim::detail {

  ConstantVelocityTracker::ConstantVelocityTracker(Options options)
      : options_(options),
        filter_(options.process_noise, options.measurement_noise) {
  }

  void ConstantVelocityTracker::init() {
    latest_ = {};
    initialized_ = true;
    track_id_ = 0;
    last_now_ns_.reset();
    last_obs_ns_.reset();
    filter_ = predictor::Filter(options_.process_noise,
                                options_.measurement_noise);
  }

  double ConstantVelocityTracker::getFreq() const noexcept {
    return options_.frequency_hz;
  }

  core::TargetState ConstantVelocityTracker::track(
      const core::AutoAimInput& input, const core::DetectionFrame& detections) {
    latest_ = update(input, detections);
    return latest_;
  }

  core::TargetState ConstantVelocityTracker::update(
      const core::AutoAimInput& input, const core::DetectionFrame& detections) {
    core::TargetState result;
    result.header = input.observer.header;
    if (!initialized_) {
      throw std::logic_error("tracker must be initialized");
    }

    const core::Timestamp now = input.observer.header.stamp_ns;
    double dt = 0;
    if (last_now_ns_) {
      if (now <= *last_now_ns_) {
        // 时间倒退或重复：不推进滤波，输出丢失。
        result.pose.position = filter_.position();
        result.velocity = filter_.velocity();
        result.track_id = track_id_;
        result.tracking = core::TrackingState::kLost;
        result.valid_until_ns = now;
        return result;
      }
      dt = static_cast<double>(now - *last_now_ns_) * 1e-9;
    }
    last_now_ns_ = now;

    // 选择置信度最高且不低于门限的检测。
    const core::DetectResult* best = nullptr;
    double best_confidence = options_.min_confidence;
    for (const auto& detection : detections.detections) {
      if (detection.confidence > best_confidence) {
        best_confidence = detection.confidence;
        best = &detection;
      }
    }

    const bool observer_valid = input.observer.status
                             == core::DataStatus::kValid;
    const bool camera_ready = input.camera.calibrated;
    std::optional<core::Vec3d> measurement;
    if (best && observer_valid && camera_ready) {
      const auto& box = best->bounding_box;
      const double fx = input.camera.intrinsics(0, 0);
      const double fy = input.camera.intrinsics(1, 1);
      const double cx = input.camera.intrinsics(0, 2);
      const double cy = input.camera.intrinsics(1, 2);
      const double u = box.x + box.width / 2.0;
      const double v = box.y + box.height / 2.0;
      Eigen::Vector3d in_camera;
      if (predictor::triangulate(fx, fy, cx, cy, box.width, box.height, u, v,
                                 options_.target_size_m[0],
                                 options_.target_size_m[1], in_camera)) {
        measurement = toReference(input, in_camera);
      }
    }

    if (measurement) {
      if (last_obs_ns_) {
        filter_.predict(dt);
        // 预测位置与观测距离超过门限视为目标跳变，重置并换新 track_id。
        const core::Vec3d predicted = filter_.position();
        if ((predicted - *measurement).norm() > options_.gate_distance_m) {
          ++track_id_;
          filter_.reset(*measurement);
        } else {
          filter_.update(*measurement);
        }
      } else {
        if (track_id_ == 0) {
          track_id_ = 1;
        }
        filter_.reset(*measurement);
      }
      last_obs_ns_ = now;
      result.tracking = core::TrackingState::kTracking;
      result.confidence = best_confidence;
    } else {
      if (!last_obs_ns_) {
        result.tracking = core::TrackingState::kLost;
        result.valid_until_ns = now;
        result.pose.position = core::Vec3d::Zero();
        result.velocity = core::Vec3d::Zero();
        result.track_id = track_id_;
        return result;
      }
      const double since_obs = static_cast<double>(now - *last_obs_ns_) * 1e-9;
      if (since_obs > options_.max_prediction_s) {
        result.tracking = core::TrackingState::kLost;
      } else {
        filter_.predict(dt);
        result.tracking = core::TrackingState::kPredicting;
      }
    }

    result.pose.position = filter_.position();
    result.pose.orientation = core::Quaterniond::Identity();
    result.velocity = filter_.velocity();
    result.track_id = track_id_;
    result.valid_until_ns = *last_obs_ns_
                          + static_cast<core::Timestamp>(
                              options_.max_prediction_s * 1e9);
    result.header.stamp_ns = now;
    result.header.frame = input.observer.header.frame;
    return result;
  }

  core::TargetPrediction ConstantVelocityTracker::predict(
      const core::TargetPredictionRequest& request) const {
    return buildPrediction(latest_, request, [&](double dt) {
      core::TargetPredictionPoint point;
      point.pose = latest_.pose;
      point.pose.position += latest_.velocity * dt;
      point.velocity = latest_.velocity;
      return point;
    });
  }

  std::optional<core::Vec3d> ConstantVelocityTracker::toReference(
      const core::AutoAimInput& input, const core::Vec3d& point) const {
    const auto& camera_in_gimbal = input.camera.camera_in_gimbal;
    const auto& gimbal = input.observer.gimbal;
    const auto& base_pose = input.observer.base_pose;

    // camera -> gimbal：相机外参直接作用。
    core::Vec3d in_gimbal = camera_in_gimbal.orientation * point
                          + camera_in_gimbal.position;

    // gimbal -> base：按 yaw/pitch/roll 叠加旋转，忽略安装平移。
    // 云台安装平移未在数据结构中表达，实车须按标定扩展。
    core::Quaterniond gimbal_rotation =
        Eigen::AngleAxisd(gimbal.yaw, core::Vec3d::UnitZ())
        * Eigen::AngleAxisd(gimbal.pitch, core::Vec3d::UnitY())
        * Eigen::AngleAxisd(gimbal.roll, core::Vec3d::UnitX());
    core::Vec3d in_base = gimbal_rotation * in_gimbal;

    // base -> reference：车体位姿直接作用。
    return base_pose.orientation * in_base + base_pose.position;
  }

}  // namespace pure::autoaim::detail
