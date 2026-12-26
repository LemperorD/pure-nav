#include "robot_control.hpp"

#include "simulation/bridge/navigation_frames.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <algorithm>
#include <cmath>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/JointAxis.hh>

namespace pure::simulation {
  namespace {
    core::Pose3D convert(const gz::math::Pose3d& p) {
      core::Pose3D result;
      result.position = {p.X(), p.Y(), p.Z()};
      result.orientation = core::Quaterniond(p.Rot().W(), p.Rot().X(),
                                             p.Rot().Y(), p.Rot().Z());
      return result;
    }
    double position(gz::sim::Entity id,
                    const gz::sim::EntityComponentManager& ecm) {
      const auto value = gz::sim::Joint(id).Position(ecm);
      return value && !value->empty() ? value->front() : 0.;
    }
  }  // namespace
  struct RobotControl::Impl {
    explicit Impl(SimulationConfig c) : config(std::move(c)) {
    }
    SimulationConfig config;
    gz::sim::Entity model{gz::sim::kNullEntity}, chassis{gz::sim::kNullEntity};
    gz::sim::Entity yaw{gz::sim::kNullEntity}, pitch{gz::sim::kNullEntity},
        sensor{gz::sim::kNullEntity};
    core::Vec3d target_linear{core::Vec3d::Zero()},
        target_angular{core::Vec3d::Zero()};
    double target_yaw{0}, target_pitch{0}, pitch_min{-.785}, pitch_max{.5652};
    bool world_yaw_hold{false};
    double world_yaw_target{0};
    double world_yaw_max_rate{12.0};
    core::Vec3d integral{core::Vec3d::Zero()};
    bool commanded{false}, bound{false};
    core::SimulationState state;
    RobotControlState feedback;
    core::Pose3D sensor_pose;
    LidarPoseHistory sensor_history;
    void bind(gz::sim::EntityComponentManager& ecm) {
      model = ecm.EntityByComponents(gz::sim::components::Model(),
                                     gz::sim::components::Name(config.model));
      if (model == gz::sim::kNullEntity) {
        return;
      }
      gz::sim::Model robot(model);
      chassis = robot.LinkByName(ecm, config.chassis_link);
      yaw = robot.JointByName(ecm, "gimbal_yaw_joint");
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
      for (auto id : {yaw, pitch}) {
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
      bound = true;
    }
  };
  RobotControl::RobotControl(SimulationConfig config)
      : impl_(std::make_unique<Impl>(std::move(config))) {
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
    impl_->world_yaw_max_rate = max_joint_rate_rps;
  }
  core::SimulationState RobotControl::truth() const {
    return impl_->state;
  }
  RobotControlState RobotControl::feedback() const {
    return impl_->feedback;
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
    for (const auto& entry : std::vector<std::pair<std::string, std::string>>{
             {     "chassis",                   p.config.chassis_link},
             {      "gimbal",                            "gimbal_yaw"},
             {  "gimbal_yaw",                            "gimbal_yaw"},
             {"gimbal_pitch",                          "gimbal_pitch"},
             {       "lidar",                     p.config.lidar_link},
             {         "imu",                          "front_mid360"},
             {      "camera", "front_industrial_camera_optical_frame"}
    }) {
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
    p.sensor_pose = convert(p.sensor == gz::sim::kNullEntity
                                ? pose * gz::math::Pose3d(0, 0, .35, 0, 0, 0)
                                : gz::sim::worldPose(p.sensor, ecm));
    p.sensor_history.record(p.state.time_s, p.sensor_pose);
  }
}  // namespace pure::simulation
#endif
