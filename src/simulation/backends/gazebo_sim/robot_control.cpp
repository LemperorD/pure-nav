#include "robot_control.hpp"

#include "simulation/bridge/navigation_frames.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/JointAxis.hh>

namespace pure::simulation {
  namespace {
    constexpr double kGravityMps2 = 9.81;

    core::Pose3D convert(const gz::math::Pose3d& p) {
      core::Pose3D result;
      result.position = {p.X(), p.Y(), p.Z()};
      result.orientation = core::Quaterniond(p.Rot().W(), p.Rot().X(),
                                             p.Rot().Y(), p.Rot().Z());
      return result;
    }
    core::Vec3d convert(const gz::math::Vector3d& v) {
      return {v.X(), v.Y(), v.Z()};
    }
    double position(gz::sim::Entity id,
                    const gz::sim::EntityComponentManager& ecm) {
      const auto value = gz::sim::Joint(id).Position(ecm);
      return value && !value->empty() ? value->front() : 0.;
    }
    double jointVelocity(gz::sim::Entity id,
                         const gz::sim::EntityComponentManager& ecm) {
      const auto value = gz::sim::Joint(id).Velocity(ecm);
      return value && !value->empty() ? value->front() : 0.;
    }
    std::string firstLink(const gz::sim::Model& model,
                          const gz::sim::EntityComponentManager& ecm,
                          std::initializer_list<const char*> names) {
      for (const char* name : names) {
        if (model.LinkByName(ecm, name) != gz::sim::kNullEntity) {
          return name;
        }
      }
      return {};
    }
  }  // namespace
  struct RobotControl::Impl {
    explicit Impl(SimulationConfig c, const core::Pose3D& imu_pose)
        : config(std::move(c)), lidar_imu_from_link(imu_pose) {
    }
    SimulationConfig config;
    gz::sim::Entity model{gz::sim::kNullEntity}, chassis{gz::sim::kNullEntity};
    gz::sim::Entity yaw{gz::sim::kNullEntity}, pitch{gz::sim::kNullEntity},
        roll{gz::sim::kNullEntity}, small_yaw{gz::sim::kNullEntity},
        sensor{gz::sim::kNullEntity};
    core::Pose3D lidar_imu_from_link;
    std::string yaw_link{"gimbal_yaw"};
    std::string roll_link, small_yaw_link, pitch_link{"gimbal_pitch"};
    std::string camera_link{"front_industrial_camera_optical_frame"};
    core::Vec3d target_linear{core::Vec3d::Zero()},
        target_angular{core::Vec3d::Zero()};
    double target_yaw{0}, target_pitch{0}, target_roll{0}, target_small_yaw{0};
    double pitch_min{-.785}, pitch_max{.5652};
    bool world_yaw_hold{false};
    double world_yaw_target{0};
    double world_yaw_max_rate{12.0};
    core::Vec3d integral{core::Vec3d::Zero()};
    bool commanded{false}, bound{false};
    core::SimulationState state;
    RobotControlState feedback;
    core::Pose3D sensor_pose;
    LidarPoseHistory sensor_history;
    std::deque<core::ImuSample> lidar_imu_samples;
    std::deque<core::ImuSample> chassis_imu_samples;
    std::uint64_t imu_sequence{0};
    void bind(gz::sim::EntityComponentManager& ecm) {
      model = ecm.EntityByComponents(gz::sim::components::Model(),
                                     gz::sim::components::Name(config.model));
      if (model == gz::sim::kNullEntity) {
        return;
      }
      gz::sim::Model robot(model);
      chassis = robot.LinkByName(ecm, config.chassis_link);
      yaw = robot.JointByName(ecm, "gimbal_yaw_joint");
      if (yaw == gz::sim::kNullEntity) {
        yaw = robot.JointByName(ecm, "gimbal_big_yaw_joint");
      }
      roll = robot.JointByName(ecm, "gimbal_roll_joint");
      small_yaw = robot.JointByName(ecm, "gimbal_small_yaw_joint");
      pitch = robot.JointByName(ecm, "gimbal_pitch_joint");
      if (chassis == gz::sim::kNullEntity || yaw == gz::sim::kNullEntity
          || pitch == gz::sim::kNullEntity) {
        throw std::runtime_error(
            "robot control requires configured chassis and independent gimbal "
            "joints");
      }
      if (!config.lidar_link.empty()) {
        sensor = robot.LinkByName(ecm, config.lidar_link);
        if (sensor == gz::sim::kNullEntity) {
          throw std::runtime_error("configured lidar link not found");
        }
      }
      gz::sim::Link(chassis).EnableVelocityChecks(ecm);
      gz::sim::Link(chassis).EnableAccelerationChecks(ecm);
      if (sensor != gz::sim::kNullEntity) {
        gz::sim::Link(sensor).EnableVelocityChecks(ecm);
        gz::sim::Link(sensor).EnableAccelerationChecks(ecm);
      }
      for (auto id : {yaw, pitch, roll, small_yaw}) {
        if (id == gz::sim::kNullEntity) {
          continue;
        }
        gz::sim::Joint(id).EnablePositionCheck(ecm);
        gz::sim::Joint(id).EnableVelocityCheck(ecm);
      }
      if (const auto axes = gz::sim::Joint(pitch).Axis(ecm);
          axes && !axes->empty()) {
        pitch_min = axes->front().Lower();
        pitch_max = axes->front().Upper();
      }
      feedback.chassis_link = config.chassis_link;
      const auto canonical = ecm.Component<gz::sim::components::Name>(
          robot.CanonicalLink(ecm));
      feedback.canonical_link = canonical ? canonical->Data() : "unknown";
      yaw_link = firstLink(robot, ecm, {"gimbal_yaw", "gimbal_big_yaw"});
      roll_link = firstLink(robot, ecm, {"gimbal_roll"});
      small_yaw_link = firstLink(robot, ecm, {"gimbal_small_yaw"});
      pitch_link = firstLink(robot, ecm, {"gimbal_pitch"});
      camera_link = firstLink(robot, ecm,
                              {"front_industrial_camera_optical_frame",
                               "camera", "front_industrial_camera"});
      feedback.has_roll = roll != gz::sim::kNullEntity;
      feedback.has_small_yaw = small_yaw != gz::sim::kNullEntity;
      bound = true;
    }
  };
  RobotControl::RobotControl(SimulationConfig config,
                             const core::Pose3D& lidar_imu_from_link)
      : impl_(std::make_unique<Impl>(std::move(config), lidar_imu_from_link)) {
  }
  RobotControl::~RobotControl() = default;
  void RobotControl::velocity(const core::Vec3d& linear,
                              const core::Vec3d& angular) {
    if (!linear.allFinite() || !angular.allFinite()
        || std::abs(linear.z()) > 1e-9 || std::abs(angular.x()) > 1e-9
        || std::abs(angular.y()) > 1e-9) {
      throw std::invalid_argument(
          "robot velocity must be finite planar chassis velocity");
    }
    const core::Vec3d previous(impl_->target_linear.x(),
                               impl_->target_linear.y(),
                               impl_->target_angular.z());
    const core::Vec3d target(linear.x(), linear.y(), angular.z());
    for (int i = 0; i < 3; ++i) {
      if (target[i] != previous[i] && target[i] * previous[i] <= 0) {
        impl_->integral[i] = 0;
      }
    }
    impl_->target_linear = linear;
    impl_->target_angular = angular;
    impl_->commanded = true;
  }
  void RobotControl::gimbal(double yaw_rad, double pitch_rad) {
    if (!std::isfinite(yaw_rad) || !std::isfinite(pitch_rad)) {
      throw std::invalid_argument("gimbal target must be finite");
    }
    impl_->world_yaw_hold = false;
    impl_->target_yaw = yaw_rad;
    impl_->target_roll = 0.0;
    impl_->target_small_yaw = 0.0;
    impl_->target_pitch = pitch_rad;
  }
  void RobotControl::gimbalFourAxis(double big_yaw_rad, double roll_rad,
                                    double small_yaw_rad, double pitch_rad) {
    if (!std::isfinite(big_yaw_rad) || !std::isfinite(roll_rad)
        || !std::isfinite(small_yaw_rad) || !std::isfinite(pitch_rad)) {
      throw std::invalid_argument("four-axis gimbal target must be finite");
    }
    impl_->world_yaw_hold = false;
    impl_->target_yaw = big_yaw_rad;
    impl_->target_roll = roll_rad;
    impl_->target_small_yaw = small_yaw_rad;
    impl_->target_pitch = pitch_rad;
  }
  void RobotControl::gimbalWorldYawHold(double world_yaw_rad, double pitch_rad,
                                        double max_joint_rate_rps) {
    if (!std::isfinite(world_yaw_rad) || !std::isfinite(pitch_rad)
        || !std::isfinite(max_joint_rate_rps) || max_joint_rate_rps <= 0.0) {
      throw std::invalid_argument("world gimbal hold target must be finite");
    }
    impl_->world_yaw_hold = true;
    impl_->world_yaw_target = world_yaw_rad;
    impl_->target_pitch = pitch_rad;
    impl_->target_roll = 0.0;
    impl_->target_small_yaw = 0.0;
    impl_->world_yaw_max_rate = max_joint_rate_rps;
  }
  core::SimulationState RobotControl::truth() const {
    return impl_->state;
  }
  RobotControlState RobotControl::feedback() const {
    return impl_->feedback;
  }
  std::vector<core::ImuSample> RobotControl::imuSamples(
      const std::string& sensor_key) const {
    const std::deque<core::ImuSample>* source = nullptr;
    if (sensor_key == "lidar_imu" || sensor_key == "front_mid360_imu"
        || sensor_key == "lidar") {
      source = &impl_->lidar_imu_samples;
    } else if (sensor_key == "chassis_imu" || sensor_key == "chassis") {
      source = &impl_->chassis_imu_samples;
    } else {
      return {};
    }
    return std::vector<core::ImuSample>(source->begin(), source->end());
  }
  core::Pose3D RobotControl::sensorPose() const {
    return impl_->sensor_pose;
  }
  std::optional<core::Pose3D> RobotControl::sensorPoseAt(double time_s) const {
    return impl_->sensor_history.at(time_s);
  }
  bool RobotControl::ready() const {
    return impl_->bound;
  }
  void RobotControl::PreUpdate(const gz::sim::UpdateInfo& info,
                               gz::sim::EntityComponentManager& ecm) {
    auto& p = *impl_;
    if (!p.bound) {
      p.bind(ecm);
    }
    if (!p.bound || info.paused) {
      return;
    }
    // Only the actual turret joints receive these independent servo commands.
    const double two_pi = 2.0 * std::acos(-1.0);
    double yaw_cmd = 0.0;
    if (p.world_yaw_hold) {
      const auto pose = gz::sim::worldPose(p.chassis, ecm);
      const double chassis_yaw = pose.Rot().Yaw();
      const auto w_world =
          gz::sim::Link(p.chassis).WorldAngularVelocity(ecm).value_or(
              gz::math::Vector3d::Zero);
      const double target_rel = std::remainder(p.world_yaw_target - chassis_yaw,
                                               two_pi);
      const double yaw_error = std::remainder(target_rel - position(p.yaw, ecm),
                                              two_pi);
      yaw_cmd = std::clamp(-w_world.Z() + 12.0 * yaw_error,
                           -p.world_yaw_max_rate, p.world_yaw_max_rate);
    } else {
      const double yaw_error = std::remainder(
          p.target_yaw - position(p.yaw, ecm), two_pi);
      yaw_cmd = std::clamp(8.0 * yaw_error, -3.0, 3.0);
    }
    const double pitch_error = std::clamp(p.target_pitch, p.pitch_min,
                                          p.pitch_max)
                             - position(p.pitch, ecm);
    gz::sim::Joint(p.yaw).SetVelocity(ecm, {yaw_cmd});
    gz::sim::Joint(p.pitch).SetVelocity(
        ecm, {std::clamp(8.0 * pitch_error, -3.0, 3.0)});
    if (p.roll != gz::sim::kNullEntity) {
      const double error = p.target_roll - position(p.roll, ecm);
      gz::sim::Joint(p.roll).SetVelocity(ecm,
                                         {std::clamp(8.0 * error, -3.0, 3.0)});
    }
    if (p.small_yaw != gz::sim::kNullEntity) {
      const double error = p.target_small_yaw - position(p.small_yaw, ecm);
      gz::sim::Joint(p.small_yaw)
          .SetVelocity(ecm, {std::clamp(8.0 * error, -3.0, 3.0)});
    }
    if (!p.commanded) {
      return;
    }
    gz::sim::Link chassis(p.chassis);
    const auto pose = gz::sim::worldPose(p.chassis, ecm);
    const auto v = pose.Rot().RotateVectorReverse(
        chassis.WorldLinearVelocity(ecm).value_or(gz::math::Vector3d::Zero));
    const auto w = pose.Rot().RotateVectorReverse(
        chassis.WorldAngularVelocity(ecm).value_or(gz::math::Vector3d::Zero));
    // Retain the original bounded chassis wrench abstraction. A bounded
    // integral term compensates lateral Coulomb friction: the original P-only
    // y loop leaves about 0.08 m/s steady error with these wheel collisions.
    const double dt = std::chrono::duration<double>(info.dt).count();
    const core::Vec3d error(p.target_linear.x() - v.X(),
                            p.target_linear.y() - v.Y(),
                            p.target_angular.z() - w.Z());
    const core::Vec3d kp(100, 500, 200), ki(100, 2000, 100);
    const core::Vec3d limits(100, 200, 100), integral_limits(50, 100, 20);
    core::Vec3d wrench;
    for (int i = 0; i < 3; ++i) {
      const double candidate = std::clamp(p.integral[i] + ki[i] * error[i] * dt,
                                          -integral_limits[i],
                                          integral_limits[i]);
      const double total = kp[i] * error[i] + candidate;
      if (std::abs(total) <= limits[i] || total * error[i] <= 0) {
        p.integral[i] = candidate;
      }
      wrench[i] = std::clamp(kp[i] * error[i] + p.integral[i], -limits[i],
                             limits[i]);
    }
    const double fx = wrench.x(), fy = wrench.y(), tz = wrench.z();
    p.feedback.chassis_force = {fx, fy, 0};
    p.feedback.chassis_torque_nm = tz;
    chassis.AddWorldWrench(ecm, pose.Rot().RotateVector({fx, fy, 0}),
                           pose.Rot().RotateVector({0, 0, tz}));
  }
  void RobotControl::PostUpdate(const gz::sim::UpdateInfo& info,
                                const gz::sim::EntityComponentManager& ecm) {
    auto& p = *impl_;
    if (!p.bound) {
      return;
    }
    const auto pose = gz::sim::worldPose(p.chassis, ecm);
    p.state.pose = convert(pose);
    p.feedback.frames.clear();
    gz::sim::Model robot(p.model);
    const std::vector<std::pair<std::string, std::string>> frame_links{
        {         "chassis", p.config.chassis_link},
        {          "gimbal",            p.yaw_link},
        {      "gimbal_yaw",            p.yaw_link},
        {     "gimbal_roll",           p.roll_link},
        {"gimbal_small_yaw",      p.small_yaw_link},
        {    "gimbal_pitch",          p.pitch_link},
        {           "lidar",   p.config.lidar_link},
        {             "imu",        "front_mid360"},
        {          "camera",         p.camera_link},
    };
    for (const auto& entry : frame_links) {
      if (entry.second.empty()) {
        continue;
      }
      const auto entity = robot.LinkByName(ecm, entry.second);
      if (entity != gz::sim::kNullEntity) {
        auto frame = convert(gz::sim::worldPose(entity, ecm));
        if (entry.first == "gimbal") {
          // The documented handoff frame is the mount before yaw rotation.
          frame.orientation = frame.orientation
                            * core::Quaterniond(Eigen::AngleAxisd(
                                -position(p.yaw, ecm), core::Vec3d::UnitZ()));
        }
        p.feedback.frames.emplace_back(entry.first, frame);
      }
    }
    const auto footprint =
        NavigationFrames(p.config.base_height_m).basePose(p.state);
    p.feedback.frames.emplace_back("base_footprint", footprint);
    p.state.time_s = std::chrono::duration<double>(info.simTime).count();
    gz::sim::Link chassis(p.chassis);
    const auto v = chassis.WorldLinearVelocity(ecm).value_or(
        gz::math::Vector3d::Zero);
    const auto w = chassis.WorldAngularVelocity(ecm).value_or(
        gz::math::Vector3d::Zero);
    p.state.linear_velocity = {v.X(), v.Y(), v.Z()};
    p.state.angular_velocity = {w.X(), w.Y(), w.Z()};
    p.feedback.gimbal_yaw_rad = position(p.yaw, ecm);
    p.feedback.gimbal_pitch_rad = position(p.pitch, ecm);
    p.feedback.gimbal_yaw_vel_rps = jointVelocity(p.yaw, ecm);
    p.feedback.gimbal_pitch_vel_rps = jointVelocity(p.pitch, ecm);
    if (p.roll != gz::sim::kNullEntity) {
      p.feedback.gimbal_roll_rad = position(p.roll, ecm);
      p.feedback.gimbal_roll_vel_rps = jointVelocity(p.roll, ecm);
    }
    if (p.small_yaw != gz::sim::kNullEntity) {
      p.feedback.gimbal_small_yaw_rad = position(p.small_yaw, ecm);
      p.feedback.gimbal_small_yaw_vel_rps = jointVelocity(p.small_yaw, ecm);
    }
    p.sensor_pose = convert(p.sensor == gz::sim::kNullEntity
                                ? pose * gz::math::Pose3d(0, 0, .35, 0, 0, 0)
                                : gz::sim::worldPose(p.sensor, ecm));
    p.sensor_history.record(p.state.time_s, p.sensor_pose);

    const auto stamp_ns = static_cast<core::Timestamp>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime)
            .count());
    const Eigen::Vector3d gravity_world(0.0, 0.0, -kGravityMps2);

    // 独立底盘 IMU：位于 chassis link，供 MCU 反馈而不是云台雷达 LIO。
    const Eigen::Matrix3d chassis_rotation =
        p.state.pose.orientation.toRotationMatrix();
    const auto chassis_acc = chassis.WorldLinearAcceleration(ecm).value_or(
        gz::math::Vector3d::Zero);
    const auto chassis_alpha = chassis.WorldAngularAcceleration(ecm).value_or(
        gz::math::Vector3d::Zero);
    core::ImuSample chassis_sample;
    chassis_sample.header = {stamp_ns, ++p.imu_sequence, 1, core::Frame::kBase};
    chassis_sample.acceleration = chassis_rotation.transpose()
                                * (convert(chassis_acc) - gravity_world);
    chassis_sample.angular_velocity = chassis_rotation.transpose() * convert(w);
    p.chassis_imu_samples.push_back(chassis_sample);
    p.feedback.chassis_imu_orientation = p.state.pose.orientation;
    p.feedback.chassis_imu_angular_velocity = chassis_sample.angular_velocity;
    (void)chassis_alpha;

    if (p.sensor != gz::sim::kNullEntity) {
      gz::sim::Link sensor_link(p.sensor);
      const auto link_pose = gz::sim::worldPose(p.sensor, ecm);
      const core::Pose3D link_core = convert(link_pose);
      const Eigen::Matrix3d rotation_wl =
          link_core.orientation.toRotationMatrix();
      const Eigen::Matrix3d rotation_li =
          p.lidar_imu_from_link.orientation.toRotationMatrix();
      const Eigen::Matrix3d rotation_wi = rotation_wl * rotation_li;
      const Eigen::Vector3d offset_li = p.lidar_imu_from_link.position;
      const Eigen::Vector3d offset_w = rotation_wl * offset_li;
      const Eigen::Vector3d position_wi = link_core.position + offset_w;
      const auto link_omega = sensor_link.WorldAngularVelocity(ecm).value_or(
          gz::math::Vector3d::Zero);
      const auto link_alpha =
          sensor_link.WorldAngularAcceleration(ecm).value_or(
              gz::math::Vector3d::Zero);
      const auto link_acc = sensor_link.WorldLinearAcceleration(ecm).value_or(
          gz::math::Vector3d::Zero);
      const Eigen::Vector3d omega_w = convert(link_omega);
      const Eigen::Vector3d alpha_w = convert(link_alpha);
      const Eigen::Vector3d acc_w = convert(link_acc) + alpha_w.cross(offset_w)
                                  + omega_w.cross(omega_w.cross(offset_w));
      core::ImuSample sample;
      sample.header = {stamp_ns, ++p.imu_sequence, 1, core::Frame::kBase};
      sample.acceleration = rotation_wi.transpose() * (acc_w - gravity_world);
      sample.angular_velocity = rotation_wi.transpose() * omega_w;
      p.lidar_imu_samples.push_back(sample);
      p.feedback.lidar_imu_pose = {position_wi, core::Quaterniond(rotation_wi)};
      p.feedback.lidar_imu_angular_velocity = omega_w;
      const auto velocity_w = sensor_link.WorldLinearVelocity(
          ecm, gz::math::Vector3d(offset_li.x(), offset_li.y(), offset_li.z()));
      p.feedback.lidar_imu_linear_velocity = velocity_w
                                               ? convert(*velocity_w)
                                               : convert(v)
                                                     + omega_w.cross(offset_w);
      p.feedback.lidar_imu_orientation =
          core::Quaterniond(rotation_wi).normalized();
      p.feedback.has_lidar_imu = true;
    } else {
      p.feedback.has_lidar_imu = false;
    }
    const auto prune = [&](std::deque<core::ImuSample>& samples) {
      while (!samples.empty()
             && (samples.size() > 4000
                 || samples.back().header.stamp_ns
                            - samples.front().header.stamp_ns
                        > 2000000000LL)) {
        samples.pop_front();
      }
    };
    prune(p.chassis_imu_samples);
    prune(p.lidar_imu_samples);
  }
}  // namespace pure::simulation
#endif
