#include "nav_common/runtime/vehicle_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

#include "config/yaml.hpp"

namespace pure::app {
  namespace {
    template <class T>
    T finiteScalar(const YAML::Node& node, const char* name,
                   const std::string& context) {
      if (!node[name] || !node[name].IsScalar()) {
        throw std::invalid_argument(context + ": missing scalar " + name);
      }
      const T value = node[name].as<T>();
      if (!std::isfinite(static_cast<double>(value))) {
        throw std::invalid_argument(context + ": non-finite " + name);
      }
      return value;
    }

    Eigen::Vector3d parseVector3(const YAML::Node& node, const char* name,
                                 const std::string& context) {
      if (!node[name] || !node[name].IsSequence() || node[name].size() != 3) {
        throw std::invalid_argument(context + ": " + name + " needs 3 values");
      }
      Eigen::Vector3d result;
      for (int i = 0; i < 3; ++i) {
        result[i] = node[name][i].as<double>();
        if (!std::isfinite(result[i])) {
          throw std::invalid_argument(context + ": non-finite " + name);
        }
      }
      return result;
    }

    Eigen::Quaterniond parseQuaternion(const YAML::Node& node, const char* name,
                                       const std::string& context) {
      if (!node[name] || !node[name].IsSequence() || node[name].size() != 4) {
        throw std::invalid_argument(context + ": " + name + " needs 4 values");
      }
      double values[4];
      for (int i = 0; i < 4; ++i) {
        values[i] = node[name][i].as<double>();
        if (!std::isfinite(values[i])) {
          throw std::invalid_argument(context + ": non-finite " + name);
        }
      }
      Eigen::Quaterniond quaternion(values[3], values[0], values[1], values[2]);
      const double norm = quaternion.norm();
      if (!std::isfinite(norm) || norm <= 1e-9 || std::abs(norm - 1.0) > 1e-3) {
        throw std::invalid_argument(context + ": non-unit quaternion " + name);
      }
      return quaternion.normalized();
    }

    Eigen::Isometry3d parsePose(const YAML::Node& node,
                                const std::string& context) {
      namespace cfg = common::config;
      cfg::keys(node, {"position_m", "orientation_xyzw"}, context);
      Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
      transform.translation() = parseVector3(node, "position_m", context);
      transform.linear() =
          parseQuaternion(node, "orientation_xyzw", context).toRotationMatrix();
      return transform;
    }

    Eigen::Isometry3d parseMountPose(const YAML::Node& node,
                                     const std::string& context) {
      Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
      transform.translation() = parseVector3(node, "xyz_m", context);
      const auto& sequence = node["wxyz"];
      if (!sequence.IsSequence() || sequence.size() != 4) {
        throw std::invalid_argument(context + ": wxyz needs 4 values");
      }
      double w = sequence[0].as<double>();
      double x = sequence[1].as<double>();
      double y = sequence[2].as<double>();
      double z = sequence[3].as<double>();
      Eigen::Quaterniond q(w, x, y, z);
      const double norm = q.norm();
      if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y)
          || !std::isfinite(z) || !std::isfinite(norm) || norm <= 1e-9
          || std::abs(norm - 1.0) > 1e-3) {
        throw std::invalid_argument(context + ": invalid wxyz quaternion");
      }
      transform.linear() = q.normalized().toRotationMatrix();
      return transform;
    }

    void parseAxis(const YAML::Node& node, common::JointMountCalibration& joint,
                   const std::string& context) {
      namespace cfg = common::config;
      cfg::keys(node, {"sign", "zero_rad", "axis"}, context);
      joint.sign = finiteScalar<double>(node, "sign", context);
      if (joint.sign != 1.0 && joint.sign != -1.0) {
        throw std::invalid_argument(context + ": sign must be +1 or -1");
      }
      joint.zero_rad = finiteScalar<double>(node, "zero_rad", context);
      joint.axis = parseVector3(node, "axis", context);
      if (joint.axis.norm() < 1e-9) {
        throw std::invalid_argument(context + ": axis must be nonzero");
      }
    }

    void parseJoint(const YAML::Node& node,
                    common::JointMountCalibration& joint,
                    const std::string& context) {
      namespace cfg = common::config;
      cfg::keys(node, {"parent_from_axis", "rotor_from_child"}, context);
      joint.parent_from_axis = parsePose(node["parent_from_axis"],
                                         context + ".parent_from_axis");
      joint.rotor_from_child = parsePose(node["rotor_from_child"],
                                         context + ".rotor_from_child");
    }

    void zeroChassisVelocity(driver::SentrySendPacket& packet) noexcept {
      packet.displacement_target_velocity_x = 0.0f;
      packet.displacement_target_velocity_y = 0.0f;
      packet.displacement_target_velocity_yaw = 0.0f;
    }

    TrackingFromBase invalidTracking(core::Timestamp stamp_ns) {
      TrackingFromBase result;
      const double nan = std::numeric_limits<double>::quiet_NaN();
      result.pose.position = core::Vec3d::Constant(nan);
      result.linear_velocity = core::Vec3d::Constant(nan);
      result.angular_velocity = core::Vec3d::Constant(nan);
      result.stamp_ns = stamp_ns;
      result.valid_until_ns = stamp_ns - 1;
      return result;
    }

    common::MountKind toMountKind(LidarMount mount) noexcept {
      return mount == LidarMount::kChassis ? common::MountKind::kChassis
                                           : common::MountKind::kGimbal;
    }
  }  // namespace

  common::VehicleCalibration loadVehicleCalibration(
      const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version", "monitor_only", "history", "clock", "command", "axes",
               "joints", "mounts", "extrinsics", "active_mount"},
              "vehicle_frames");
    cfg::version(root);
    common::VehicleCalibration calibration;
    calibration.monitor_only = root["monitor_only"].as<bool>(true);
    if (root["active_mount"]) {
      const auto mount = cfg::value<std::string>(root, "active_mount");
      if (mount == "chassis") {
        calibration.active_mount = common::MountKind::kChassis;
      } else if (mount == "gimbal") {
        calibration.active_mount = common::MountKind::kGimbal;
      } else {
        throw std::invalid_argument(
            "vehicle_frames.active_mount must be chassis or gimbal");
      }
    }

    const auto history = root["history"];
    if (!history) {
      throw std::invalid_argument("vehicle_frames.history is required");
    }
    cfg::keys(history,
              {"duration_ms", "max_gap_ms", "max_age_ms", "max_wait_ms"},
              "vehicle_frames.history");
    auto milliseconds = [&](const char* name) {
      const double value = cfg::number(history, name);
      return static_cast<std::int64_t>(std::llround(value * 1e6));
    };
    calibration.history.duration_ns = milliseconds("duration_ms");
    calibration.history.max_gap_ns = milliseconds("max_gap_ms");
    calibration.history.max_age_ns = milliseconds("max_age_ms");
    calibration.history.max_wait_ns = static_cast<std::int64_t>(
        std::llround(history["max_wait_ms"].as<double>(10.0) * 1e6));
    if (history["max_wait_ms"] && history["max_wait_ms"].as<double>() < 0) {
      throw std::invalid_argument(
          "vehicle_frames.history.max_wait_ms must be nonnegative");
    }

    if (const auto clock = root["clock"]) {
      cfg::keys(clock, {"rx_delay_ms", "uncertainty_ms", "calibrated"},
                "vehicle_frames.clock");
      const double delay = clock["rx_delay_ms"].as<double>(0.0);
      const double uncertainty = clock["uncertainty_ms"].as<double>(5.0);
      if (!std::isfinite(delay) || delay < 0 || !std::isfinite(uncertainty)
          || uncertainty < 0) {
        throw std::invalid_argument("invalid vehicle_frames.clock values");
      }
      calibration.rx_delay_ns = static_cast<std::int64_t>(
          std::llround(delay * 1e6));
      calibration.uncertainty_ns = static_cast<std::int64_t>(
          std::llround(uncertainty * 1e6));
      calibration.clock_calibrated = clock["calibrated"].as<bool>(false);
    }
    if (const auto command = root["command"]) {
      cfg::keys(command,
                {"profile", "rotate_chassis_to_cloud", "linear_velocity_scale",
                 "yaw_rate_scale", "vx_sign", "vy_sign", "wz_sign",
                 "max_angle_error_rad"},
                "vehicle_frames.command");
      calibration.command_profile = command["profile"].as<std::string>(
          "si_cloud");
      if (calibration.command_profile != "si_cloud"
          && calibration.command_profile != "si_contract") {
        throw std::invalid_argument(
            "vehicle_frames.command.profile must be si_cloud or si_contract");
      }
      calibration.rotate_chassis_to_cloud =
          command["rotate_chassis_to_cloud"].as<bool>(true);
      calibration.linear_velocity_scale =
          command["linear_velocity_scale"].as<double>(1.0);
      calibration.yaw_rate_scale = command["yaw_rate_scale"].as<double>(1.0);
      calibration.vx_sign = command["vx_sign"].as<double>(1.0);
      calibration.vy_sign = command["vy_sign"].as<double>(1.0);
      calibration.wz_sign = command["wz_sign"].as<double>(1.0);
      calibration.max_angle_error_rad =
          command["max_angle_error_rad"].as<double>(0.03);
    }

    const auto axes = root["axes"];
    const auto joints = root["joints"];
    if (!axes || !joints) {
      throw std::invalid_argument(
          "vehicle_frames.axes and joints are required");
    }
    const struct {
      const char* name;
      common::JointMountCalibration* joint;
    } joint_fields[] = {
        {  "yaw_big",   &calibration.yaw_big},
        {     "roll",      &calibration.roll},
        {"yaw_small", &calibration.yaw_small},
        {    "pitch",     &calibration.pitch},
    };
    cfg::keys(axes, {"yaw_big", "roll", "yaw_small", "pitch"},
              "vehicle_frames.axes");
    cfg::keys(joints, {"yaw_big", "roll", "yaw_small", "pitch"},
              "vehicle_frames.joints");
    for (const auto& field : joint_fields) {
      if (!axes[field.name] || !joints[field.name]) {
        throw std::invalid_argument(std::string("vehicle_frames missing axis ")
                                    + field.name);
      }
      parseAxis(axes[field.name], *field.joint,
                std::string("vehicle_frames.axes.") + field.name);
      parseJoint(joints[field.name], *field.joint,
                 std::string("vehicle_frames.joints.") + field.name);
    }

    const auto mounts = root["mounts"];
    const auto extrinsics = root["extrinsics"];
    if (!mounts || !extrinsics) {
      throw std::invalid_argument(
          "vehicle_frames.mounts and extrinsics are required");
    }
    cfg::keys(mounts, {"chassis", "gimbal"}, "vehicle_frames.mounts");
    for (const auto& [name, mount] :
         std::vector<std::pair<const char*, common::MountCalibration*>>{
             {"chassis", &calibration.chassis_mount},
             { "gimbal",  &calibration.gimbal_mount}
    }) {
      if (!mounts[name]) {
        throw std::invalid_argument(std::string("vehicle_frames.mounts.") + name
                                    + " is required");
      }
      const auto node = mounts[name];
      const std::string context = std::string("vehicle_frames.mounts.") + name;
      cfg::keys(node, {"parent", "xyz_m", "wxyz"}, context);
      mount->parent = cfg::value<std::string>(node, "parent");
      mount->parent_from_imu = parseMountPose(node, context);
    }
    cfg::keys(extrinsics,
              {"imu_from_lidar", "pitch_from_camera", "camera_from_optical",
               "base_from_chassis_imu"},
              "vehicle_frames.extrinsics");
    for (const auto& [name, target] :
         std::vector<std::pair<const char*, Eigen::Isometry3d*>>{
             {       "imu_from_lidar",        &calibration.imu_from_lidar},
             {    "pitch_from_camera",     &calibration.pitch_from_camera},
             {  "camera_from_optical",   &calibration.camera_from_optical},
             {"base_from_chassis_imu", &calibration.base_from_chassis_imu}
    }) {
      if (!extrinsics[name]) {
        throw std::invalid_argument(std::string("vehicle_frames.extrinsics.")
                                    + name + " is required");
      }
      *target = parsePose(extrinsics[name],
                          std::string("vehicle_frames.extrinsics.") + name);
    }
    try {
      common::validateVehicleCalibration(calibration);
    } catch (const std::exception& error) {
      throw std::invalid_argument(std::string("vehicle_frames: ")
                                  + error.what());
    }
    return calibration;
  }

  bool applyTrackingFromBase(core::NavigationState& state,
                             const TrackingFromBase& transform) {
    const double norm = transform.pose.orientation.norm();
    const bool valid = transform.stamp_ns == state.header.stamp_ns
                    && transform.valid_until_ns >= transform.stamp_ns
                    && transform.pose.position.allFinite()
                    && transform.pose.orientation.coeffs().allFinite()
                    && std::isfinite(norm) && std::abs(norm - 1.0) <= 1e-6
                    && transform.linear_velocity.allFinite()
                    && transform.angular_velocity.allFinite()
                    && state.pose.position.allFinite()
                    && state.pose.orientation.coeffs().allFinite()
                    && std::isfinite(state.pose.orientation.norm())
                    && std::abs(state.pose.orientation.norm() - 1.0) <= 1e-6
                    && state.linear_velocity.allFinite()
                    && state.angular_velocity.allFinite();
    if (!valid) {
      state.state = core::LocalizationState::kLost;
      state.valid_until_ns = state.header.stamp_ns;
      return false;
    }

    const auto rotation = state.pose.orientation;
    state.linear_velocity +=
        rotation
        * (state.angular_velocity.cross(transform.pose.position)
           + transform.linear_velocity);
    state.pose.position += rotation * transform.pose.position;
    state.pose.orientation = rotation * transform.pose.orientation;
    state.pose.orientation.normalize();
    state.angular_velocity = transform.pose.orientation.conjugate()
                           * (state.angular_velocity
                              + transform.angular_velocity);
    state.tracked_frame = core::Frame::kBase;
    state.valid_until_ns = std::min(state.valid_until_ns,
                                    transform.valid_until_ns);
    return true;
  }

  VehicleAdapter::VehicleAdapter(
      std::shared_ptr<common::VehicleFrameState> frames,
      common::VehicleCalibration calibration)
      : frames_(std::move(frames)),
        calibration_(std::move(calibration)),
        mount_(calibration_.active_mount == common::MountKind::kGimbal
                   ? LidarMount::kGimbal
                   : LidarMount::kChassis) {
    if (!frames_) {
      throw std::invalid_argument("vehicle adapter requires frame state");
    }
    common::validateVehicleCalibration(calibration_);
  }

  VehicleAdapter::VehicleAdapter(
      std::shared_ptr<common::VehicleFrameState> frames)
      : VehicleAdapter(std::move(frames), frames
                                              ? frames->calibration()
                                              : common::VehicleCalibration{}) {
  }

  TrackingFromBase VehicleAdapter::trackingFromBase(core::Timestamp stamp_ns,
                                                    LidarMount mount) const {
    const common::MountKind kind = toMountKind(mount);
    const auto session = frames_->currentSession();
    auto snapshot = frames_->sample(stamp_ns, session, kind);
    if (!snapshot && calibration_.history.max_wait_ns > 0 && session != 0) {
      if (frames_->waitForSample(stamp_ns, session,
                                 calibration_.history.max_wait_ns)) {
        snapshot = frames_->sample(stamp_ns, session, kind);
      }
    }
    if (!snapshot) {
      snapshot = frames_->latest(stamp_ns, kind);
    }
    if (!snapshot && kind == common::MountKind::kChassis
        && calibration_.chassis_mount.parent == "chassis") {
      // 底盘固连构型的 T_IB 由标定常量给出，不依赖关节反馈；
      // 定位仍可在反馈断流时工作，但控制命令侧会因缺少新鲜反馈被撤销。
      const Eigen::Isometry3d imu_from_base =
          calibration_.chassis_mount.parent_from_imu.inverse();
      TrackingFromBase fixed;
      fixed.pose.position = imu_from_base.translation();
      fixed.pose.orientation =
          Eigen::Quaterniond(imu_from_base.linear()).normalized();
      fixed.linear_velocity = Eigen::Vector3d::Zero();
      fixed.angular_velocity = Eigen::Vector3d::Zero();
      fixed.stamp_ns = stamp_ns;
      fixed.valid_until_ns = stamp_ns + calibration_.history.max_age_ns;
      return fixed;
    }
    if (!snapshot || snapshot->valid_until_ns < stamp_ns) {
      return invalidTracking(stamp_ns);
    }

    TrackingFromBase result;
    result.pose.position = snapshot->imu_from_base.translation();
    result.pose.orientation =
        Eigen::Quaterniond(snapshot->imu_from_base.linear()).normalized();
    result.linear_velocity = snapshot->relative_linear_velocity;
    result.angular_velocity = snapshot->relative_angular_velocity;
    result.stamp_ns = stamp_ns;
    result.valid_until_ns = snapshot->valid_until_ns;
    return result;
  }

  bool VehicleAdapter::fillChassisCommand(
      const core::ChassisCommand& command, core::Timestamp now_ns,
      driver::SentrySendPacket& packet) const {
    zeroChassisVelocity(packet);
    if (calibration_.monitor_only) {
      return false;
    }
    const bool command_valid = command.status == core::DataStatus::kValid
                            && command.valid_until_ns > now_ns
                            && command.linear_velocity.allFinite()
                            && std::isfinite(command.yaw_rate_rps);
    if (!command_valid) {
      return false;
    }
    const auto snapshot = frames_->latest(now_ns, toMountKind(mount_));
    if (!snapshot || !snapshot->feedback.timestampValid()) {
      return false;
    }
    const auto yaw = common::applyJointCalibration(calibration_.yaw_big,
                                                   snapshot->feedback.yaw_big);
    if (!std::isfinite(yaw.position_rad)
        || !std::isfinite(yaw.velocity_radps)) {
      return false;
    }

    const std::int64_t age_ns = std::max<std::int64_t>(
        0, now_ns - snapshot->feedback.sample_ns);
    const std::int64_t uncertainty_ns = std::max<std::int64_t>(
        snapshot->feedback.uncertainty_ns, calibration_.uncertainty_ns);
    const double angle_error_rad = std::abs(yaw.velocity_radps)
                                 * (static_cast<double>(age_ns + uncertainty_ns)
                                    * 1e-9);
    if (angle_error_rad > calibration_.max_angle_error_rad) {
      return false;
    }

    driver::SentryFrameCalibration frame_calibration{};
    frame_calibration.rotate_chassis_to_cloud =
        calibration_.rotate_chassis_to_cloud;
    frame_calibration.linear_velocity_scale =
        calibration_.linear_velocity_scale;
    frame_calibration.yaw_rate_scale = calibration_.yaw_rate_scale;
    frame_calibration.vx_sign = calibration_.vx_sign;
    frame_calibration.vy_sign = calibration_.vy_sign;
    frame_calibration.wz_sign = calibration_.wz_sign;
    driver::fillSentryChassisVelocity(
        command, now_ns, yaw.position_rad, frame_calibration, packet,
        driver::SentryChassisControl::kUpperControl);
    return true;
  }

  void VehicleAdapter::setMount(LidarMount mount) noexcept {
    mount_ = mount;
  }

  LidarMount VehicleAdapter::mount() const noexcept {
    return mount_;
  }

  MountCoordinator::MountCoordinator(MountSwitchConfig config,
                                     std::optional<LidarMount> initial_mount)
      : config_(config),
        active_mount_(initial_mount.value_or(LidarMount::kChassis)) {
    if (!std::isfinite(config_.max_linear_speed_mps)
        || config_.max_linear_speed_mps < 0
        || !std::isfinite(config_.max_angular_speed_rps)
        || config_.max_angular_speed_rps < 0
        || !std::isfinite(config_.stillness_s) || config_.stillness_s < 0
        || config_.tracking_timeout_ns <= 0) {
      throw std::invalid_argument("invalid mount switch thresholds");
    }
  }

  MountSwitchResult MountCoordinator::request(LidarMount mount,
                                              CalibrationId calibration_id) {
    MountSwitchResult result;
    result.state = state_;
    result.session = session_;
    if (state_ != MountSwitchState::kReady
        && state_ != MountSwitchState::kFailed) {
      result.accepted = false;
      result.reason = "switch already in progress";
      return result;
    }
    if (state_ == MountSwitchState::kReady && mount == active_mount_) {
      result.accepted = false;
      result.reason = "mount already active";
      return result;
    }
    pending_mount_ = mount;
    pending_calibration_ = calibration_id;
    state_ = MountSwitchState::kStopping;
    stillness_started_ = false;
    stillness_start_ns_ = 0;
    result.accepted = true;
    result.cancel_command = true;
    result.state = state_;
    result.reason = "switch requested";
    return result;
  }

  MountSwitchResult MountCoordinator::update(core::Timestamp now_ns,
                                             double linear_speed_mps,
                                             double angular_speed_rps,
                                             bool calibration_matches,
                                             bool tracking_valid) {
    MountSwitchResult result;
    result.state = state_;
    result.session = session_;
    if (!std::isfinite(linear_speed_mps) || !std::isfinite(angular_speed_rps)) {
      state_ = MountSwitchState::kFailed;
      result.state = state_;
      result.reason = "non-finite velocity";
      return result;
    }
    if (state_ == MountSwitchState::kStopping) {
      result.cancel_command = true;
      const bool stationary = linear_speed_mps < config_.max_linear_speed_mps
                           && angular_speed_rps < config_.max_angular_speed_rps;
      if (!stationary) {
        stillness_started_ = false;
        result.accepted = false;
        result.reason = "not stationary";
        result.state = state_;
        return result;
      }
      if (!stillness_started_) {
        stillness_started_ = true;
        stillness_start_ns_ = now_ns;
      }
      const double still_s = static_cast<double>(now_ns - stillness_start_ns_)
                           * 1e-9;
      if (still_s + 1e-12 < config_.stillness_s) {
        result.accepted = false;
        result.reason = "waiting for stillness";
        result.state = state_;
        return result;
      }
      state_ = MountSwitchState::kValidating;
    }
    if (state_ == MountSwitchState::kValidating) {
      if (!calibration_matches || !pending_mount_) {
        state_ = MountSwitchState::kFailed;
        result.accepted = false;
        result.reason = "calibration mismatch";
        result.state = state_;
        return result;
      }
      state_ = MountSwitchState::kReinitializing;
    }
    if (state_ == MountSwitchState::kReinitializing) {
      active_mount_ = *pending_mount_;
      active_calibration_ = pending_calibration_;
      pending_mount_.reset();
      ++session_;
      state_ = MountSwitchState::kWaitingForTracking;
      waiting_start_ns_ = now_ns;
      result.accepted = true;
      result.reset_history = true;
      result.cancel_command = true;
      result.session = session_;
      result.reason = "reinitializing";
    }
    if (state_ == MountSwitchState::kWaitingForTracking) {
      if (tracking_valid) {
        state_ = MountSwitchState::kReady;
        result.accepted = true;
        result.changed = true;
        result.reason = "switch complete";
      } else if (now_ns - waiting_start_ns_ > config_.tracking_timeout_ns) {
        state_ = MountSwitchState::kFailed;
        result.accepted = false;
        result.reason = "tracking timeout";
      } else {
        result.reason = "waiting for tracking";
      }
    } else if (state_ == MountSwitchState::kFailed) {
      result.accepted = false;
      result.reason = "failed";
    } else if (state_ == MountSwitchState::kReady) {
      result.accepted = true;
      result.reason = "ready";
    }
    result.state = state_;
    result.session = session_;
    return result;
  }

  void MountCoordinator::reset() {
    state_ = MountSwitchState::kReady;
    active_mount_ = LidarMount::kChassis;
    pending_mount_.reset();
    active_calibration_ = 0;
    pending_calibration_ = 0;
    session_ = 0;
    stillness_started_ = false;
    stillness_start_ns_ = 0;
    waiting_start_ns_ = 0;
  }
}  // namespace pure::app
