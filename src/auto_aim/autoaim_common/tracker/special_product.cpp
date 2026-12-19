#include "autoaim_common/tracker/special_product.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

#include "autoaim_common/tracker/prediction.hpp"
#include "predictor/armor_pose.hpp"

namespace pure::autoaim::detail {
  namespace {
    bool validPose(const core::Pose3D& p) {
      return p.position.allFinite() && p.orientation.coeffs().allFinite()
          && std::abs(p.orientation.norm() - 1) < 1e-6;
    }
    bool validInput(const core::AutoAimInput& input,
                    const core::DetectionFrame& frame,
                    core::Timestamp lifetime) {
      const auto& h = input.image.header;
      const auto& o = input.observer;
      const auto& g = o.gimbal;
      return h.stamp_ns >= 0
          && h.stamp_ns
                 <= std::numeric_limits<core::Timestamp>::max() - lifetime
          && h.frame == core::Frame::kCamera && frame.header.frame == h.frame
          && h.stamp_ns == frame.header.stamp_ns
          && h.sequence == frame.header.sequence
          && h.session == frame.header.session
          && o.header.stamp_ns == h.stamp_ns && g.header.stamp_ns == h.stamp_ns
          && (o.header.frame == core::Frame::kOdom
              || o.header.frame == core::Frame::kMap)
          && g.header.frame == core::Frame::kBase
          && o.status == core::DataStatus::kValid
          && g.status == core::DataStatus::kValid && std::isfinite(g.yaw)
          && std::isfinite(g.pitch) && std::isfinite(g.roll)
          && validPose(o.base_pose) && input.camera.calibrated
          && validPose(input.camera.camera_in_gimbal);
    }
    Eigen::Isometry3d cameraInWorld(const core::AutoAimInput& input) {
      const auto& g = input.observer.gimbal;
      const auto& c = input.camera.camera_in_gimbal;
      const auto& b = input.observer.base_pose;
      const core::Quaterniond rotation =
          Eigen::AngleAxisd(g.yaw, core::Vec3d::UnitZ())
          * Eigen::AngleAxisd(g.pitch, core::Vec3d::UnitY())
          * Eigen::AngleAxisd(g.roll, core::Vec3d::UnitX());
      Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
      result.linear() =
          (b.orientation * rotation * c.orientation).toRotationMatrix();
      result.translation() = b.position
                           + b.orientation * (rotation * c.position);
      return result;
    }
    core::Vec3d planeUp(const core::Vec3d& normal) {
      return (core::Vec3d::UnitZ() - normal * normal.z()).normalized();
    }
    std::optional<std::array<core::Vec3d, 2>> intersectRunePlane(
        const core::DetectResult& detection, const core::CameraModel& camera,
        const Eigen::Isometry3d& transform, const core::Vec3d& center,
        const core::Vec3d& normal) {
      if (!camera.intrinsics.allFinite() || camera.intrinsics(0, 0) <= 0
          || camera.intrinsics(1, 1) <= 0) {
        return std::nullopt;
      }
      cv::Mat k(3, 3, CV_64F);
      for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
          k.at<double>(r, c) = camera.intrinsics(r, c);
        }
      }
      std::vector<cv::Point2d> pixels, normalized;
      for (const auto& p : detection.keypoints) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
          return std::nullopt;
        }
        pixels.emplace_back(p.x, p.y);
      }
      try {
        cv::undistortPoints(pixels, normalized, k, camera.distortion);
      } catch (const cv::Exception&) {
        return std::nullopt;
      }
      std::array<core::Vec3d, 5> world;
      for (int i = 0; i < 5; ++i) {
        const core::Vec3d ray = transform.linear()
                              * core::Vec3d(normalized[i].x, normalized[i].y,
                                            1);
        const double denominator = normal.dot(ray);
        if (std::abs(denominator) < 1e-6) {
          return std::nullopt;
        }
        const double distance = normal.dot(center - transform.translation())
                              / denominator;
        if (!std::isfinite(distance) || distance <= 0) {
          return std::nullopt;
        }
        world[i] = transform.translation() + distance * ray;
      }
      const core::Vec3d armor = (world[0] + world[1] + world[3] + world[4]) / 4;
      return std::array<core::Vec3d, 2>{world[2], armor - world[2]};
    }
    struct RunePose {
      core::Vec3d center, normal, radial;
    };
    std::optional<RunePose> runePose(const core::DetectResult& detection,
                                     const core::CameraModel& camera,
                                     const SpecialTracker::Options& options) {
      if (!camera.intrinsics.allFinite() || camera.intrinsics(0, 0) <= 0
          || camera.intrinsics(1, 1) <= 0
          || (camera.intrinsics.row(2) - Eigen::RowVector3d(0, 0, 1)).norm()
                 > 1e-9) {
        return std::nullopt;
      }
      const auto& d = camera.distortion;
      if ((!d.empty() && d.size() != 4 && d.size() != 5 && d.size() != 8
           && d.size() != 12 && d.size() != 14)
          || std::any_of(d.begin(), d.end(),
                         [](double v) { return !std::isfinite(v); })) {
        return std::nullopt;
      }
      // 公开五点模型：四个符靶菱形极点 + 共用 R 点。半轴和旋转半径
      // 由实物配置给出，不把普通装甲板的宽高套用到符上。
      const double r = options.rune_radius_m;
      const double w = options.rune_half_width_m,
                   h = options.rune_half_height_m;
      const std::vector<cv::Point3d> object{
          { 0, -r - h, 0},
          {-w,     -r, 0},
          { 0,      0, 0},
          { w,     -r, 0},
          { 0, -r + h, 0}
      };
      std::vector<cv::Point2d> pixels;
      for (const auto& p : detection.keypoints) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
          return std::nullopt;
        }
        pixels.emplace_back(p.x, p.y);
      }
      cv::Mat k(3, 3, CV_64F);
      for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
          k.at<double>(row, col) = camera.intrinsics(row, col);
        }
      }
      try {
        std::vector<cv::Mat> rotations, translations;
        cv::solvePnPGeneric(object, pixels, k, d, rotations, translations,
                            false, cv::SOLVEPNP_IPPE);
        double best_error = options.max_reprojection_error_px;
        std::optional<RunePose> result;
        for (std::size_t i = 0; i < rotations.size(); ++i) {
          cv::Mat matrix;
          cv::Rodrigues(rotations[i], matrix);
          core::Vec3d t;
          Eigen::Matrix3d rotation;
          for (int row = 0; row < 3; ++row) {
            t[row] = translations[i].at<double>(row);
            for (int col = 0; col < 3; ++col) {
              rotation(row, col) = matrix.at<double>(row, col);
            }
          }
          if (!t.allFinite() || !rotation.allFinite() || t.z() <= 0
              || rotation.col(2).dot(t) <= 0) {
            continue;
          }
          bool positive = true;
          for (const auto& p : object) {
            positive = positive
                    && (rotation * core::Vec3d(p.x, p.y, p.z) + t).z() > 0;
          }
          if (!positive) {
            continue;
          }
          std::vector<cv::Point2d> projected;
          cv::projectPoints(object, rotations[i], translations[i], k, d,
                            projected);
          double error = 0;
          for (int p = 0; p < 5; ++p) {
            const auto delta = projected[p] - pixels[p];
            error += delta.dot(delta);
          }
          error = std::sqrt(error / 5);
          if (std::isfinite(error) && error < best_error) {
            best_error = error;
            result = RunePose{t, rotation.col(2), -rotation.col(1)};
          }
        }
        return result;
      } catch (const cv::Exception&) {
        return std::nullopt;
      }
    }
  }  // namespace

  SpecialTracker::SpecialTracker(Options options)
      : options_(std::move(options)),
        outpost_(options_.outpost),
        motion_(options_.motion) {
    for (double v : {options_.frequency_hz, options_.max_prediction_s,
                     options_.max_reprojection_error_px, options_.rune_radius_m,
                     options_.rune_half_width_m, options_.rune_half_height_m,
                     options_.center_gate_m, options_.radius_gate_m,
                     options_.armor_size_m[0], options_.armor_size_m[1]}) {
      if (!std::isfinite(v) || v <= 0) {
        throw std::invalid_argument("invalid special tracker parameter");
      }
    }
    if (options_.frequency_hz > 10000 || options_.max_prediction_s > 10
        || options_.min_tracking_frames == 0
        || !std::isfinite(options_.prediction_horizon_s)
        || options_.prediction_horizon_s < 0
        || options_.prediction_horizon_s > options_.max_prediction_s
        || !std::isfinite(options_.min_confidence)
        || options_.min_confidence < 0 || options_.min_confidence > 1
        || options_.radius_gate_m >= options_.rune_radius_m
        || options_.armor_size_m[0] > 1 || options_.armor_size_m[1] > 1
        || options_.rune_radius_m > 2
        || options_.rune_half_width_m >= options_.rune_radius_m
        || options_.rune_half_height_m >= options_.rune_radius_m
        || options_.motion.large != (options_.kind == Kind::kLargeRune)) {
      throw std::invalid_argument(
          "invalid special tracker lifecycle or geometry");
    }
  }
  void SpecialTracker::clear() {
    outpost_.clear();
    motion_.clear();
    accepted_frames_ = 0;
    last_stamp_.reset();
    last_observation_.reset();
    confidence_ = 0;
  }
  void SpecialTracker::init() {
    latest_ = {};
    clear();
    initialized_ = true;
    id_ = 0;
  }
  double SpecialTracker::getFreq() const noexcept {
    return options_.frequency_hz;
  }

  bool SpecialTracker::updateOutpost(const core::AutoAimInput& input,
                                     const core::DetectionFrame& detections) {
    const auto transform = cameraInWorld(input);
    std::vector<predictor::ArmorObservation> values;
    for (const auto& d : detections.detections) {
      if (d.kind != core::DetectionKind::kArmor || d.class_id != 6
          || d.color_id < 0 || d.color_id > 2 || d.keypoints.size() != 4
          || !std::isfinite(d.confidence)
          || d.confidence < options_.min_confidence || d.confidence > 1) {
        continue;
      }
      std::array<Eigen::Vector2d, 4> corners;
      for (int i = 0; i < 4; ++i) {
        corners[i] = {d.keypoints[i].x, d.keypoints[i].y};
      }
      const auto pose = predictor::estimateArmorPose(
          corners, input.camera.intrinsics, input.camera.distortion,
          options_.armor_size_m, options_.max_reprojection_error_px);
      if (!pose) {
        continue;
      }
      const core::Vec3d normal = transform.linear() * pose->orientation
                               * core::Vec3d::UnitZ();
      if (normal.head<2>().norm() < .2) {
        continue;
      }
      values.push_back({transform * pose->position,
                        std::atan2(normal.y(), normal.x()), d.confidence,
                        d.class_id, d.color_id});
    }
    std::stable_sort(values.begin(), values.end(),
                     [](const auto& a, const auto& b) {
                       return a.confidence > b.confidence;
                     });
    if (values.size() > 16) {
      values.resize(16);
    }
    bool accepted = false;
    if (!outpost_.initialized()) {
      const auto seed = std::find_if(
          values.begin(), values.end(),
          [](const auto& v) { return v.color_id != 2; });
      if (seed == values.end()) {
        return false;
      }
      outpost_.initialize(*seed);
      confidence_ = seed->confidence;
      values.erase(seed);
      ++id_;
      accepted = true;
    }
    if (outpost_.update(values) > 0) {
      accepted = true;
      confidence_ = values.empty() ? confidence_ : values.front().confidence;
    }
    return accepted;
  }

  bool SpecialTracker::updateRune(const core::AutoAimInput& input,
                                  const core::DetectionFrame& detections) {
    const auto transform = cameraInWorld(input);
    std::vector<const core::DetectResult*> candidates;
    for (const auto& d : detections.detections) {
      // 1/2 是已击打的符叶，不能因为模型叫“小符已激活”就把它当新目标。
      if (d.kind == core::DetectionKind::kRune && d.class_id == 0
          && d.keypoints.size() == 5 && std::isfinite(d.confidence)
          && d.confidence >= options_.min_confidence && d.confidence <= 1) {
        candidates.push_back(&d);
      }
    }
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const auto* a, const auto* b) {
                       return a->confidence > b->confidence;
                     });
    for (const auto* d : candidates) {
      core::Vec3d center, normal, radial;
      if (!motion_.initialized()) {
        const auto pose = runePose(*d, input.camera, options_);
        if (!pose) {
          continue;
        }
        center = transform * pose->center;
        normal = transform.linear() * pose->normal;
        radial = transform.linear() * pose->radial;
        if (std::abs(normal.z()) > .9) {
          continue;
        }
      } else {
        // 已知符平面在惯性系固定。用去畸变光线与该平面相交更新相位，
        // 避免小靶角点的逐帧 IPPE 双解跳动旋转相位坐标基。
        const auto projected = intersectRunePlane(*d, input.camera, transform,
                                                  center_, normal_);
        if (!projected) {
          continue;
        }
        center = (*projected)[0];
        radial = (*projected)[1];
        normal = normal_;
        if ((center - center_).norm() > options_.center_gate_m
            || std::abs(radial.norm() - options_.rune_radius_m)
                   > options_.radius_gate_m) {
          continue;
        }
      }
      const core::Vec3d up = planeUp(motion_.initialized() ? normal_ : normal);
      const core::Vec3d tangent =
          (motion_.initialized() ? normal_ : normal).cross(up);
      const double angle = std::atan2(radial.dot(tangent), radial.dot(up));
      const bool first = !motion_.initialized();
      if (!motion_.update(input.image.header.stamp_ns * 1e-9, angle)) {
        continue;
      }
      if (first) {
        center_ = center;
        normal_ = normal;
        ++id_;
      } else {
        center_ = .95 * center_ + .05 * center;
        // 相位历史使用同一平面基；不在拟合过程中旋转坐标基。
      }
      confidence_ = d->confidence;
      return true;  // 同帧多扇叶不重复推进时间。
    }
    return false;
  }

  core::TargetState SpecialTracker::output(const core::AutoAimInput& input,
                                           bool accepted) const {
    core::TargetState result;
    result.header = input.observer.header;
    result.track_id = id_;
    result.valid_until_ns = input.image.header.stamp_ns;
    if (!last_observation_) {
      return result;
    }
    result.valid_until_ns = *last_observation_
                          + static_cast<core::Timestamp>(
                              options_.max_prediction_s * 1e9);
    result.confidence = accepted ? confidence_ : 0;
    const bool ready = accepted_frames_ >= options_.min_tracking_frames
                    && (options_.kind == Kind::kOutpost || motion_.ready());
    result.tracking = !accepted ? core::TrackingState::kPredicting
                    : ready     ? core::TrackingState::kTracking
                                : core::TrackingState::kAcquiring;
    // 未完成获取时即使短时失检也保持 acquiring，避免下游把未拟合符当可用预测。
    if (!ready) {
      result.tracking = core::TrackingState::kAcquiring;
    }
    if (options_.kind == Kind::kOutpost) {
      core::OutpostState state;
      const auto& x = outpost_.state();
      // 对外中心高度为三面平均值，保留原五维消息及其协方差语义。
      Eigen::Matrix<double, 5, 7> center =
          Eigen::Matrix<double, 5, 7>::Identity();
      center(2, 5) = center(2, 6) = 1.0 / 3.0;
      state.center_position = (center * x).head<3>();
      state.radius_m = options_.outpost.radius_m;
      state.phase_rad = x[3];
      state.angular_speed_rps = x[4];
      state.covariance = center * outpost_.covariance() * center.transpose();
      state.observed_face_mask = outpost_.observedMask();
      state.selected_face = outpost_.selectedFace();
      state.horizon_s = std::min(
          options_.prediction_horizon_s,
          (result.valid_until_ns - input.image.header.stamp_ns) * 1e-9);
      for (int face = 0; face < 3; ++face) {
        const auto p = outpost_.armor(face);
        state.armors[face].pose.position = p.head<3>();
        state.armors[face].pose.orientation = Eigen::AngleAxisd(
            p[3], core::Vec3d::UnitZ());
        state.armors[face].velocity = outpost_.velocity(face);
        const auto h = outpost_.observationJacobian(face);
        state.armors[face].covariance = h * outpost_.covariance()
                                      * h.transpose();
        state.predicted_positions[face] =
            outpost_.armor(face, state.horizon_s).head<3>();
      }
      result.pose = state.armors[state.selected_face].pose;
      result.velocity = state.armors[state.selected_face].velocity;
      result.outpost = state;
    } else {
      core::RuneState state;
      const double time = input.image.header.stamp_ns * 1e-9;
      state.large = options_.kind == Kind::kLargeRune;
      state.motion_ready = motion_.ready();
      state.center_position = center_;
      state.plane_normal = normal_;
      state.radius_m = options_.rune_radius_m;
      state.phase_rad = motion_.phase(time) + motion_.bladeOffset();
      state.angular_speed_rps = motion_.speed(time);
      state.fit_rms_rad = motion_.residual();
      state.horizon_s = std::min(
          options_.prediction_horizon_s,
          (result.valid_until_ns - input.image.header.stamp_ns) * 1e-9);
      const core::Vec3d up = planeUp(normal_), tangent = normal_.cross(up);
      const auto radial = [&](double a) -> core::Vec3d {
        return options_.rune_radius_m
             * (std::cos(a) * up + std::sin(a) * tangent);
      };
      result.pose.position = center_ + radial(state.phase_rad);
      Eigen::Matrix3d axes;
      axes.col(0) = normal_;
      axes.col(2) = radial(state.phase_rad).normalized();
      axes.col(1) = axes.col(2).cross(axes.col(0));
      result.pose.orientation = axes;
      result.velocity = state.angular_speed_rps
                      * normal_.cross(radial(state.phase_rad));
      state.predicted_position = center_
                               + radial(motion_.phase(time + state.horizon_s)
                                        + motion_.bladeOffset());
      result.rune = state;
    }
    return result;
  }

  core::TargetPrediction SpecialTracker::predict(
      const core::TargetPredictionRequest& request) const {
    return buildPrediction(latest_, request, [&](double dt) {
      core::TargetPredictionPoint point;
      if (options_.kind == Kind::kOutpost) {
        const auto armor = outpost_.armor(outpost_.selectedFace(), dt);
        point.pose.position = armor.head<3>();
        point.pose.orientation = Eigen::AngleAxisd(armor[3],
                                                   core::Vec3d::UnitZ());
        const double speed = outpost_.state()[4];
        point.velocity = {
            options_.outpost.radius_m * speed * std::sin(armor[3]),
            -options_.outpost.radius_m * speed * std::cos(armor[3]), 0};
      } else {
        const double time = latest_.header.stamp_ns * 1e-9 + dt;
        const double phase = motion_.phase(time) + motion_.bladeOffset();
        const core::Vec3d up = planeUp(normal_), tangent = normal_.cross(up);
        const core::Vec3d radial = options_.rune_radius_m
                                 * (std::cos(phase) * up
                                    + std::sin(phase) * tangent);
        point.pose.position = center_ + radial;
        Eigen::Matrix3d axes;
        axes.col(0) = normal_;
        axes.col(2) = radial.normalized();
        axes.col(1) = axes.col(2).cross(axes.col(0));
        point.pose.orientation = axes;
        point.velocity = motion_.speed(time) * normal_.cross(radial);
      }
      return point;
    });
  }

  core::TargetState SpecialTracker::track(
      const core::AutoAimInput& input, const core::DetectionFrame& detections) {
    latest_ = update(input, detections);
    return latest_;
  }

  core::TargetState SpecialTracker::update(
      const core::AutoAimInput& input, const core::DetectionFrame& detections) {
    if (!initialized_) {
      throw std::logic_error("special tracker must be initialized");
    }
    core::TargetState lost;
    lost.header = input.observer.header;
    lost.track_id = id_;
    lost.valid_until_ns = input.image.header.stamp_ns;
    const auto lifetime = static_cast<core::Timestamp>(options_.max_prediction_s
                                                       * 1e9);
    if (!validInput(input, detections, lifetime)) {
      return lost;
    }
    const auto now = input.image.header.stamp_ns;
    if (last_stamp_
        && (input.image.header.session != image_source_.session
            || input.observer.header.session != observer_source_.session
            || input.observer.header.frame != observer_source_.frame)) {
      clear();
    }
    if (last_stamp_
        && (now <= *last_stamp_
            || input.image.header.sequence <= image_source_.sequence)) {
      return lost;
    }
    if (last_observation_ && now > *last_observation_ + lifetime) {
      clear();
    }
    if (outpost_.initialized() && last_stamp_) {
      outpost_.predict((now - *last_stamp_) * 1e-9);
    }
    last_stamp_ = now;
    image_source_ = input.image.header;
    observer_source_ = input.observer.header;
    bool accepted = false;
    if (detections.status == core::DataStatus::kValid) {
      accepted = options_.kind == Kind::kOutpost
                   ? updateOutpost(input, detections)
                   : updateRune(input, detections);
    }
    if (accepted) {
      ++accepted_frames_;
      last_observation_ = now;
    }
    return output(input, accepted);
  }
}  // namespace pure::autoaim::detail
