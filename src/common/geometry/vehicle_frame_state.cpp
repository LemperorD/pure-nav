#include "geometry/vehicle_frame_state.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace pure::common {
  namespace {
    constexpr std::int64_t kFutureToleranceNs = 1000000;

    bool finiteIsometry(const Eigen::Isometry3d& transform) noexcept {
      if (!transform.matrix().allFinite()
          || std::abs(transform.linear().determinant() - 1.0) >= 1e-6) {
        return false;
      }
      const Eigen::Matrix3d identity = transform.linear().transpose()
                                     * transform.linear();
      return (identity - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff()
           < 1e-5;
    }

    bool validJoint(const JointMountCalibration& joint) {
      if (!std::isfinite(joint.sign)
          || (joint.sign != 1.0 && joint.sign != -1.0)
          || !std::isfinite(joint.zero_rad) || !joint.axis.allFinite()
          || joint.axis.norm() < 1e-9 || !finiteIsometry(joint.parent_from_axis)
          || !finiteIsometry(joint.rotor_from_child)) {
        return false;
      }
      return true;
    }

    bool validAxisName(const std::string& parent) {
      return parent == "chassis" || parent == "gimbal_big_yaw"
          || parent == "gimbal_yaw" || parent == "gimbal_roll"
          || parent == "gimbal_small_yaw" || parent == "gimbal_pitch"
          || parent == "camera" || parent == "camera_link";
    }

    std::size_t ancestorJointCount(const std::string& parent) {
      if (parent == "chassis") {
        return 0;
      }
      if (parent == "gimbal_big_yaw" || parent == "gimbal_yaw") {
        return 1;
      }
      if (parent == "gimbal_roll") {
        return 2;
      }
      if (parent == "gimbal_small_yaw") {
        return 3;
      }
      return 4;
    }

    Eigen::Isometry3d jointTransform(const JointMountCalibration& joint,
                                     double angle_rad) {
      Eigen::Isometry3d rotation = Eigen::Isometry3d::Identity();
      rotation.linear() = Eigen::AngleAxisd(angle_rad, joint.axis.normalized())
                              .toRotationMatrix();
      return joint.parent_from_axis * rotation * joint.rotor_from_child;
    }

    bool finiteJointSample(const JointSample& sample) noexcept {
      return std::isfinite(sample.position_rad)
          && std::isfinite(sample.velocity_radps);
    }

    bool validBaseFeedback(const McuFeedback& feedback) noexcept {
      constexpr std::uint32_t kJoints = kBigYawValid | kRollValid
                                      | kSmallYawValid | kPitchValid;
      return (feedback.valid_mask & kJoints) == kJoints
          && finiteJointSample(feedback.yaw_big)
          && finiteJointSample(feedback.roll)
          && finiteJointSample(feedback.yaw_small)
          && finiteJointSample(feedback.pitch)
          && feedback.chassis_orientation.coeffs().allFinite()
          && feedback.chassis_gyro.allFinite();
    }

    JointSample interpolateJoint(const JointSample& a, const JointSample& b,
                                 double fraction) noexcept {
      return {
          (1.0 - fraction) * a.position_rad + fraction * b.position_rad,
          (1.0 - fraction) * a.velocity_radps + fraction * b.velocity_radps};
    }

    Eigen::Quaterniond sameHemisphereSlerp(const Eigen::Quaterniond& a,
                                           const Eigen::Quaterniond& b,
                                           double fraction) {
      Eigen::Quaterniond start = a.normalized();
      Eigen::Quaterniond end = b.normalized();
      if (start.dot(end) < 0.0) {
        end.coeffs() = -end.coeffs();
      }
      return start.slerp(fraction, end).normalized();
    }
  }  // namespace

  void validateHistoryOptions(const HistoryOptions& options) {
    if (options.duration_ns <= 0 || options.max_gap_ns <= 0
        || options.max_age_ns <= 0 || options.max_wait_ns < 0
        || options.max_gap_ns > options.duration_ns
        || options.max_age_ns > options.duration_ns
        || options.max_wait_ns > options.duration_ns) {
      throw std::invalid_argument("invalid feedback history thresholds");
    }
  }

  JointSample applyJointCalibration(const JointMountCalibration& joint,
                                    const JointSample& raw) noexcept {
    return {joint.sign * (raw.position_rad - joint.zero_rad),
            joint.sign * raw.velocity_radps};
  }

  void validateVehicleCalibration(const VehicleCalibration& calibration) {
    validateHistoryOptions(calibration.history);
    for (const auto* joint : {&calibration.yaw_big, &calibration.roll,
                              &calibration.yaw_small, &calibration.pitch}) {
      if (!validJoint(*joint)) {
        throw std::invalid_argument("invalid joint mount calibration");
      }
    }
    for (const auto* mount :
         {&calibration.chassis_mount, &calibration.gimbal_mount}) {
      if (!validAxisName(mount->parent)
          || !finiteIsometry(mount->parent_from_imu)) {
        throw std::invalid_argument("invalid mount calibration");
      }
    }
    for (const auto* transform :
         {&calibration.imu_from_lidar, &calibration.pitch_from_camera,
          &calibration.camera_from_optical,
          &calibration.base_from_chassis_imu}) {
      if (!finiteIsometry(*transform)) {
        throw std::invalid_argument("invalid vehicle extrinsic");
      }
    }
    if (!std::isfinite(calibration.max_angle_error_rad)
        || calibration.max_angle_error_rad <= 0.0
        || !std::isfinite(calibration.linear_velocity_scale)
        || calibration.linear_velocity_scale == 0.0
        || !std::isfinite(calibration.yaw_rate_scale)
        || calibration.yaw_rate_scale == 0.0
        || !std::isfinite(calibration.vx_sign) || calibration.vx_sign == 0.0
        || !std::isfinite(calibration.vy_sign) || calibration.vy_sign == 0.0
        || !std::isfinite(calibration.wz_sign) || calibration.wz_sign == 0.0
        || calibration.rx_delay_ns < 0 || calibration.uncertainty_ns < 0) {
      throw std::invalid_argument("invalid vehicle command calibration");
    }
  }

  McuFeedback makeNeutralFeedback() {
    McuFeedback feedback;
    feedback.valid_mask = kBigYawValid | kRollValid | kSmallYawValid
                        | kPitchValid | kTimestampValid;
    return feedback;
  }

  McuFeedbackHistory::McuFeedbackHistory(HistoryOptions options)
      : options_(options) {
    validateHistoryOptions(options_);
  }

  PushStatus McuFeedbackHistory::push(const McuFeedback& feedback) {
    if (!validBaseFeedback(feedback) || feedback.sample_ns < 0
        || feedback.receive_ns < 0 || feedback.uncertainty_ns < 0) {
      return PushStatus::kRejectedInvalid;
    }

    std::unique_lock<std::shared_mutex> lock(mutex_);
    bool new_session = false;
    if (!has_session_) {
      session_ = feedback.session;
      has_session_ = true;
    } else if (feedback.session < session_) {
      return PushStatus::kRejectedSession;
    } else if (feedback.session > session_) {
      samples_.clear();
      session_ = feedback.session;
      has_mark_ = false;
      last_mark_ = 0;
      dropped_frames_ = 0;
      mark_gap_events_ = 0;
      new_session = true;
    }
    if (!samples_.empty() && feedback.sample_ns <= samples_.back().sample_ns) {
      return PushStatus::kRejectedTimeRegression;
    }

    if (has_mark_) {
      const std::uint8_t expected = static_cast<std::uint8_t>(last_mark_ + 1u);
      if (feedback.mark != expected) {
        if (feedback.mark != last_mark_) {
          const std::uint8_t gap = static_cast<std::uint8_t>(feedback.mark
                                                             - expected);
          dropped_frames_ += gap;
          ++mark_gap_events_;
        }
      }
    }
    last_mark_ = feedback.mark;
    has_mark_ = true;

    samples_.push_back(feedback);
    const std::int64_t floor_ns = feedback.sample_ns - options_.duration_ns;
    while (samples_.size() > 1 && samples_.front().sample_ns < floor_ns) {
      samples_.pop_front();
    }
    return new_session ? PushStatus::kNewSession : PushStatus::kAccepted;
  }

  std::optional<McuFeedback> McuFeedbackHistory::at(
      std::int64_t stamp_ns, std::uint64_t session) const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (samples_.empty() || session != session_ || stamp_ns < 0) {
      return std::nullopt;
    }
    if (stamp_ns < samples_.front().sample_ns
        || stamp_ns > samples_.back().sample_ns) {
      return std::nullopt;
    }
    const auto upper = std::lower_bound(
        samples_.begin(), samples_.end(), stamp_ns,
        [](const McuFeedback& sample, std::int64_t stamp) {
          return sample.sample_ns < stamp;
        });
    if (upper != samples_.end() && upper->sample_ns == stamp_ns) {
      return *upper;
    }
    if (upper == samples_.begin() || upper == samples_.end()) {
      return std::nullopt;
    }
    const auto& lower = *std::prev(upper);
    const std::int64_t dt = upper->sample_ns - lower.sample_ns;
    if (dt <= 0 || dt > options_.max_gap_ns) {
      return std::nullopt;
    }
    const double fraction = static_cast<double>(stamp_ns - lower.sample_ns)
                          / static_cast<double>(dt);
    McuFeedback result = lower;
    result.sample_ns = stamp_ns;
    result.receive_ns = static_cast<std::int64_t>(
        static_cast<double>(lower.receive_ns)
        + fraction * static_cast<double>(upper->receive_ns - lower.receive_ns));
    result.uncertainty_ns = std::max(lower.uncertainty_ns,
                                     upper->uncertainty_ns);
    result.valid_mask = lower.valid_mask & upper->valid_mask;
    result.yaw_big = interpolateJoint(lower.yaw_big, upper->yaw_big, fraction);
    result.roll = interpolateJoint(lower.roll, upper->roll, fraction);
    result.yaw_small = interpolateJoint(lower.yaw_small, upper->yaw_small,
                                        fraction);
    result.pitch = interpolateJoint(lower.pitch, upper->pitch, fraction);
    result.chassis_gyro = (1.0 - fraction) * lower.chassis_gyro
                        + fraction * upper->chassis_gyro;
    if ((result.valid_mask & kChassisImuValid) != 0u) {
      result.chassis_orientation = sameHemisphereSlerp(
          lower.chassis_orientation, upper->chassis_orientation, fraction);
    } else {
      result.chassis_orientation = Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0);
    }
    return result;
  }

  std::optional<McuFeedback> McuFeedbackHistory::latest() const {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    if (samples_.empty()) {
      return std::nullopt;
    }
    return samples_.back();
  }

  void McuFeedbackHistory::reset(std::uint64_t session) {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    samples_.clear();
    session_ = session;
    has_session_ = true;
    has_mark_ = false;
    last_mark_ = 0;
    dropped_frames_ = 0;
    mark_gap_events_ = 0;
  }

  std::size_t McuFeedbackHistory::size() const noexcept {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return samples_.size();
  }

  std::uint64_t McuFeedbackHistory::session() const noexcept {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return has_session_ ? session_ : 0;
  }

  std::uint64_t McuFeedbackHistory::droppedFrames() const noexcept {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return dropped_frames_;
  }

  std::uint64_t McuFeedbackHistory::markGapEvents() const noexcept {
    std::shared_lock<std::shared_mutex> lock(mutex_);
    return mark_gap_events_;
  }

  VehicleFrameState::VehicleFrameState(const VehicleCalibration& calibration)
      : calibration_(calibration), history_(calibration.history) {
    validateVehicleCalibration(calibration_);
  }

  PushStatus VehicleFrameState::ingest(const McuFeedback& feedback) {
    const auto status = history_.push(feedback);
    if (status == PushStatus::kAccepted || status == PushStatus::kNewSession) {
      wait_cv_.notify_all();
    }
    return status;
  }

  FrameSnapshot VehicleFrameState::buildSnapshot(const McuFeedback& feedback,
                                                 MountKind mount) const {
    FrameSnapshot snapshot;
    snapshot.stamp_ns = feedback.sample_ns;
    snapshot.valid_until_ns = feedback.sample_ns
                            + calibration_.history.max_age_ns;
    snapshot.session = feedback.session;
    snapshot.mount = mount;
    snapshot.feedback = feedback;

    const JointMountCalibration* joints[4] = {
        &calibration_.yaw_big, &calibration_.roll, &calibration_.yaw_small,
        &calibration_.pitch};
    const JointSample samples[4] = {feedback.yaw_big, feedback.roll,
                                    feedback.yaw_small, feedback.pitch};
    JointSample effective[4];
    Eigen::Isometry3d chain[4];
    Eigen::Isometry3d current = Eigen::Isometry3d::Identity();
    for (std::size_t i = 0; i < 4; ++i) {
      effective[i] = applyJointCalibration(*joints[i], samples[i]);
      current = current * jointTransform(*joints[i], effective[i].position_rad);
      chain[i] = current;
    }
    snapshot.base_from_big_yaw = chain[0];
    snapshot.base_from_roll = chain[1];
    snapshot.base_from_small_yaw = chain[2];
    snapshot.base_from_pitch = chain[3];
    snapshot.base_from_camera = snapshot.base_from_pitch
                              * calibration_.pitch_from_camera;
    snapshot.base_from_optical = snapshot.base_from_camera
                               * calibration_.camera_from_optical;

    const MountCalibration& mount_calibration = mount == MountKind::kChassis
                                                  ? calibration_.chassis_mount
                                                  : calibration_.gimbal_mount;
    Eigen::Isometry3d base_from_parent = Eigen::Isometry3d::Identity();
    const std::string& parent = mount_calibration.parent;
    if (parent == "gimbal_big_yaw" || parent == "gimbal_yaw") {
      base_from_parent = snapshot.base_from_big_yaw;
    } else if (parent == "gimbal_roll") {
      base_from_parent = snapshot.base_from_roll;
    } else if (parent == "gimbal_small_yaw") {
      base_from_parent = snapshot.base_from_small_yaw;
    } else if (parent == "gimbal_pitch") {
      base_from_parent = snapshot.base_from_pitch;
    } else if (parent == "camera" || parent == "camera_link") {
      base_from_parent = snapshot.base_from_camera;
    }
    const Eigen::Isometry3d base_from_imu = base_from_parent
                                          * mount_calibration.parent_from_imu;
    snapshot.base_from_imu = base_from_imu;
    snapshot.imu_from_base = base_from_imu.inverse();
    snapshot.base_from_lidar = base_from_imu * calibration_.imu_from_lidar;

    // 解析相对运动学：对挂载点之前的所有祖先旋转关节求和。
    const std::size_t ancestor_count = ancestorJointCount(parent);
    if (ancestor_count > 0) {
      const Eigen::Vector3d p_bi = base_from_imu.translation();
      Eigen::Vector3d lambda = Eigen::Vector3d::Zero();
      Eigen::Vector3d p_dot = Eigen::Vector3d::Zero();
      for (std::size_t i = 0; i < ancestor_count; ++i) {
        const Eigen::Isometry3d base_from_parent_joint =
            i == 0 ? Eigen::Isometry3d::Identity() : chain[i - 1];
        const Eigen::Isometry3d base_from_axis = base_from_parent_joint
                                               * joints[i]->parent_from_axis;
        const Eigen::Vector3d axis_world = base_from_axis.linear()
                                         * joints[i]->axis.normalized();
        const Eigen::Vector3d axis_origin = base_from_axis.translation();
        const double velocity = effective[i].velocity_radps;
        lambda += axis_world * velocity;
        p_dot += axis_world.cross(p_bi - axis_origin) * velocity;
      }
      const Eigen::Matrix3d rotation = base_from_imu.linear();  // R_B,I = Q
      snapshot.relative_angular_velocity = -rotation.transpose() * lambda;
      snapshot.relative_linear_velocity = rotation.transpose()
                                        * (lambda.cross(p_bi) - p_dot);
    }
    return snapshot;
  }

  std::optional<FrameSnapshot> VehicleFrameState::sample(
      std::int64_t stamp_ns, std::uint64_t session, MountKind mount) const {
    const auto feedback = history_.at(stamp_ns, session);
    if (!feedback) {
      return std::nullopt;
    }
    auto snapshot = buildSnapshot(*feedback, mount);
    snapshot.stamp_ns = stamp_ns;
    snapshot.valid_until_ns = stamp_ns + calibration_.history.max_age_ns;
    return snapshot;
  }

  std::optional<FrameSnapshot> VehicleFrameState::sample(
      std::int64_t stamp_ns, std::uint64_t session) const {
    return sample(stamp_ns, session, calibration_.active_mount);
  }

  std::optional<FrameSnapshot> VehicleFrameState::latest(
      std::int64_t now_ns, MountKind mount) const {
    const auto feedback = history_.latest();
    if (!feedback) {
      return std::nullopt;
    }
    const std::int64_t age = now_ns - feedback->sample_ns;
    if (age < -kFutureToleranceNs || age > calibration_.history.max_age_ns) {
      return std::nullopt;
    }
    return buildSnapshot(*feedback, mount);
  }

  std::optional<FrameSnapshot> VehicleFrameState::latest(
      std::int64_t now_ns) const {
    return latest(now_ns, calibration_.active_mount);
  }

  void VehicleFrameState::reset(std::uint64_t session) {
    history_.reset(session);
    wait_cv_.notify_all();
  }

  bool VehicleFrameState::waitForSample(std::int64_t stamp_ns,
                                        std::uint64_t session,
                                        std::int64_t timeout_ns) const {
    if (history_.at(stamp_ns, session)) {
      return true;
    }
    const auto deadline = std::chrono::steady_clock::now()
                        + std::chrono::nanoseconds(
                              std::max<std::int64_t>(0, timeout_ns));
    std::unique_lock<std::mutex> lock(wait_mutex_);
    while (true) {
      if (history_.at(stamp_ns, session)) {
        return true;
      }
      if (wait_cv_.wait_until(lock, deadline) == std::cv_status::timeout) {
        return history_.at(stamp_ns, session).has_value();
      }
    }
  }

  std::size_t VehicleFrameState::historySize() const noexcept {
    return history_.size();
  }

  std::uint64_t VehicleFrameState::currentSession() const noexcept {
    return history_.session();
  }

  std::uint64_t VehicleFrameState::droppedFrames() const noexcept {
    return history_.droppedFrames();
  }
}  // namespace pure::common
