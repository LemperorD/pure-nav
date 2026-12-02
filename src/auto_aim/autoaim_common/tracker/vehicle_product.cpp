#include "autoaim_common/tracker/vehicle_product.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "autoaim_common/tracker/prediction.hpp"
#include "predictor/armor_pose.hpp"

namespace pure::autoaim::detail {
  namespace {
    bool validPose(const core::Pose3D& pose) {
      return pose.position.allFinite() && pose.orientation.coeffs().allFinite()
          && std::abs(pose.orientation.norm() - 1) < 1e-6;
    }

    bool validInput(const core::AutoAimInput& input,
                    const core::DetectionFrame& detections,
                    core::Timestamp lifetime) {
      const auto& image = input.image.header;
      const auto& observer = input.observer;
      const auto& gimbal = observer.gimbal;
      const auto& detection = detections.header;
      return image.stamp_ns >= 0
          && image.stamp_ns
                 <= std::numeric_limits<core::Timestamp>::max() - lifetime
          && image.frame == core::Frame::kCamera
          && detection.frame == core::Frame::kCamera
          && image.stamp_ns == detection.stamp_ns
          && image.sequence == detection.sequence
          && image.session == detection.session
          && observer.header.stamp_ns == image.stamp_ns
          && gimbal.header.stamp_ns == image.stamp_ns
          && gimbal.header.frame == core::Frame::kBase
          && (observer.header.frame == core::Frame::kMap
              || observer.header.frame == core::Frame::kOdom)
          && observer.status == core::DataStatus::kValid
          && gimbal.status == core::DataStatus::kValid
          && std::isfinite(gimbal.yaw) && std::isfinite(gimbal.pitch)
          && std::isfinite(gimbal.roll) && validPose(observer.base_pose)
          && input.camera.calibrated
          && validPose(input.camera.camera_in_gimbal);
    }
  }  // namespace

  VehicleEkfTracker::VehicleEkfTracker(Options options)
      : options_(std::move(options)), filter_(options_.filter) {
    for (double value :
         {options_.frequency_hz, options_.max_reprojection_error_px,
          options_.max_prediction_s}) {
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument(
            "invalid vehicle tracker positive parameter");
      }
    }
    for (const auto& size :
         {options_.small_armor_size_m, options_.large_armor_size_m}) {
      for (double value : size) {
        if (!std::isfinite(value) || value <= 0 || value > 1) {
          throw std::invalid_argument(
              "vehicle armor size must be within (0,1] m");
        }
      }
    }
    if (options_.frequency_hz > 10000 || options_.max_prediction_s > 60
        || !std::isfinite(options_.min_confidence)
        || options_.min_confidence < 0 || options_.min_confidence > 1
        || options_.min_tracking_frames == 0) {
      throw std::invalid_argument(
          "invalid vehicle tracker frequency or lifecycle");
    }
    std::sort(options_.large_class_ids.begin(), options_.large_class_ids.end());
    if (std::adjacent_find(options_.large_class_ids.begin(),
                           options_.large_class_ids.end())
            != options_.large_class_ids.end()
        || std::any_of(options_.large_class_ids.begin(),
                       options_.large_class_ids.end(),
                       [](int id) { return id < 0 || id > 5; })) {
      throw std::invalid_argument(
          "large_class_ids must contain unique four-armor classes 0..5");
    }
  }

  void VehicleEkfTracker::init() {
    latest_ = {};
    filter_.clear();
    initialized_ = true;
    track_id_ = accepted_frames_ = 0;
    last_stamp_.reset();
    last_observation_.reset();
    image_source_ = {};
    observer_source_ = {};
  }

  double VehicleEkfTracker::getFreq() const noexcept {
    return options_.frequency_hz;
  }

  std::vector<predictor::ArmorObservation> VehicleEkfTracker::observations(
      const core::AutoAimInput& input,
      const core::DetectionFrame& detections) const {
    std::vector<predictor::ArmorObservation> result;
    if (detections.status != core::DataStatus::kValid) {
      return result;
    }
    const auto& gimbal = input.observer.gimbal;
    const auto gimbal_rotation =
        Eigen::AngleAxisd(gimbal.yaw, core::Vec3d::UnitZ())
        * Eigen::AngleAxisd(gimbal.pitch, core::Vec3d::UnitY())
        * Eigen::AngleAxisd(gimbal.roll, core::Vec3d::UnitX());
    const auto& camera = input.camera;
    const auto& base = input.observer.base_pose;
    // 与既有坐标链一致：相机->云台->base->固定参考系。
    // 当前 GimbalState 未表达云台枢轴相对 base 的安装平移，部署前须保证
    // base 位于云台枢轴，或在设备适配层提供等效且正确的外参链。
    const core::Quaterniond rotation = base.orientation * gimbal_rotation
                                     * camera.camera_in_gimbal.orientation;
    const core::Vec3d translation =
        base.orientation * (gimbal_rotation * camera.camera_in_gimbal.position)
        + base.position;
    for (const auto& detection : detections.detections) {
      if (detection.kind != core::DetectionKind::kArmor
          || detection.class_id < 0 || detection.class_id > 5
          || detection.color_id < 0 || detection.color_id > 2
          || !std::isfinite(detection.confidence)
          || detection.confidence < options_.min_confidence
          || detection.confidence > 1 || detection.keypoints.size() != 4) {
        continue;
      }
      std::array<Eigen::Vector2d, 4> corners;
      for (int i = 0; i < 4; ++i) {
        corners[i] = {detection.keypoints[i].x, detection.keypoints[i].y};
      }
      const bool large = std::binary_search(options_.large_class_ids.begin(),
                                            options_.large_class_ids.end(),
                                            detection.class_id);
      const auto pose = predictor::estimateArmorPose(
          corners, camera.intrinsics, camera.distortion,
          large ? options_.large_armor_size_m : options_.small_armor_size_m,
          options_.max_reprojection_error_px);
      if (!pose) {
        continue;
      }
      const core::Vec3d normal = rotation * pose->orientation
                               * core::Vec3d::UnitZ();
      if (normal.head<2>().norm() < 0.2) {
        continue;
      }
      predictor::ArmorObservation observation;
      observation.position = rotation * pose->position + translation;
      observation.yaw_rad = std::atan2(normal.y(), normal.x());
      observation.confidence = detection.confidence;
      observation.class_id = detection.class_id;
      observation.color_id = detection.color_id;
      result.push_back(observation);
    }
    std::stable_sort(result.begin(), result.end(),
                     [](const auto& a, const auto& b) {
                       return a.confidence > b.confidence;
                     });
    if (result.size() > 16) {
      result.resize(16);
    }
    return result;
  }

  core::TargetState VehicleEkfTracker::output(const core::DataHeader& header,
                                              core::TrackingState tracking,
                                              double confidence) const {
    core::TargetState target;
    target.header = header;
    target.track_id = track_id_;
    target.tracking = tracking;
    target.confidence = confidence;
    if (!filter_.initialized() || tracking == core::TrackingState::kLost) {
      target.valid_until_ns = header.stamp_ns;
      return target;
    }
    target.valid_until_ns = *last_observation_
                          + static_cast<core::Timestamp>(
                              options_.max_prediction_s * 1e9);
    const auto& x = filter_.state();
    const auto& p = filter_.covariance();
    core::VehicleState vehicle;
    vehicle.center_position = {x[0], x[2], x[4]};
    vehicle.linear_velocity = {x[1], x[3], x[5]};
    vehicle.yaw_rad = x[6];
    vehicle.yaw_rate_rps = x[7];
    vehicle.covariance = p;
    auto& geometry = vehicle.geometry;
    geometry.radii_m = {x[8], x[9]};
    geometry.height_difference_m = x[10];
    geometry.covariance = p.block<3, 3>(8, 8);
    for (int i = 0; i < 3; ++i) {
      geometry.stddev_m[i] = std::sqrt(
          std::max(0.0, geometry.covariance(i, i)));
    }
    geometry.observation_count = filter_.observationCounts();
    geometry.ready = filter_.geometryReady();
    geometry.all_ready = std::all_of(geometry.ready.begin(),
                                     geometry.ready.end(),
                                     [](bool ready) { return ready; });
    vehicle.observed_face_mask = filter_.observedFaceMask();
    vehicle.selected_face_index = filter_.selectedFace();
    for (int face = 0; face < 4; ++face) {
      const auto state = filter_.armor(face);
      auto& armor = vehicle.armors[face];
      armor.pose.position = state.head<3>();
      armor.pose.orientation = Eigen::AngleAxisd(state[3],
                                                 core::Vec3d::UnitZ());
      armor.velocity = filter_.armorVelocity(face);
      armor.covariance = filter_.armorCovariance(face);
    }
    target.pose = vehicle.armors[vehicle.selected_face_index].pose;
    target.velocity = vehicle.armors[vehicle.selected_face_index].velocity;
    target.vehicle = std::move(vehicle);
    return target;
  }

  core::TargetPrediction VehicleEkfTracker::predict(
      const core::TargetPredictionRequest& request) const {
    // 仅在副本上传播，保持真实滤波时刻、协方差及关联身份不变。
    auto forecast = filter_;
    double previous = 0;
    return buildPrediction(latest_, request, [&](double dt) {
      forecast.predict(dt - previous);
      previous = dt;
      const auto armor = forecast.armor(forecast.selectedFace());
      core::TargetPredictionPoint point;
      point.pose.position = armor.head<3>();
      point.pose.orientation = Eigen::AngleAxisd(armor[3],
                                                 core::Vec3d::UnitZ());
      point.velocity = forecast.armorVelocity(forecast.selectedFace());
      return point;
    });
  }

  core::TargetState VehicleEkfTracker::track(
      const core::AutoAimInput& input, const core::DetectionFrame& detections) {
    latest_ = update(input, detections);
    return latest_;
  }

  core::TargetState VehicleEkfTracker::update(
      const core::AutoAimInput& input, const core::DetectionFrame& detections) {
    if (!initialized_) {
      throw std::logic_error("vehicle tracker must be initialized");
    }
    const auto now = input.image.header.stamp_ns;
    core::TargetState lost;
    lost.header = input.observer.header;
    lost.track_id = track_id_;
    lost.valid_until_ns = now;
    const auto lifetime = static_cast<core::Timestamp>(options_.max_prediction_s
                                                       * 1e9);
    if (!validInput(input, detections, lifetime)) {
      return lost;
    }
    const bool source_changed =
        last_stamp_
        && (input.image.header.session != image_source_.session
            || input.observer.header.session != observer_source_.session
            || input.observer.header.frame != observer_source_.frame);
    if (source_changed) {
      filter_.clear();
      last_stamp_.reset();
      last_observation_.reset();
      accepted_frames_ = 0;
    }
    if (last_stamp_
        && (now <= *last_stamp_
            || input.image.header.sequence <= image_source_.sequence)) {
      return lost;
    }
    image_source_ = input.image.header;
    observer_source_ = input.observer.header;
    if (last_observation_ && now > *last_observation_ + lifetime) {
      filter_.clear();
      last_observation_.reset();
      accepted_frames_ = 0;
    }
    if (filter_.initialized()) {
      filter_.predict(static_cast<double>(now - *last_stamp_) * 1e-9);
    }
    last_stamp_ = now;

    auto measurements = observations(input, detections);
    double confidence = 0;
    bool accepted = false;
    if (!filter_.initialized()) {
      const auto seed = std::find_if(measurements.begin(), measurements.end(),
                                     [](const auto& observation) {
                                       return observation.color_id == 0
                                           || observation.color_id == 1;
                                     });
      if (seed != measurements.end()) {
        filter_.initialize(*seed);
        confidence = seed->confidence;
        measurements.erase(seed);  // 初始观测已用于状态/P0，不能重复更新。
        ++track_id_;
        accepted = true;
      }
    }
    if (filter_.initialized()) {
      const auto matches = filter_.update(measurements);
      for (std::size_t i = 0; i < matches.size(); ++i) {
        if (matches[i] >= 0) {
          accepted = true;
          confidence = std::max(confidence, measurements[i].confidence);
        }
      }
    }
    if (accepted) {
      ++accepted_frames_;
      last_observation_ = now;
    }
    const auto state = !filter_.initialized() ? core::TrackingState::kLost
                     : !accepted              ? core::TrackingState::kPredicting
                     : accepted_frames_ < options_.min_tracking_frames
                         ? core::TrackingState::kAcquiring
                         : core::TrackingState::kTracking;
    return output(input.observer.header, state, confidence);
  }

}  // namespace pure::autoaim::detail
