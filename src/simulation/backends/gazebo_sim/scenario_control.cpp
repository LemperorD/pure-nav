#include "scenario_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <random>
#include <stdexcept>
#include <utility>

#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#endif

namespace pure::simulation {
  namespace {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;

    bool motionValid(ScenarioMotion motion) {
      switch (motion) {
        case ScenarioMotion::kStationary:
        case ScenarioMotion::kLinearPingPong:
        case ScenarioMotion::kSinusoidalCrossing:
        case ScenarioMotion::kRandomPatrol:
        case ScenarioMotion::kCircular:
        case ScenarioMotion::kStopAndGo:
          return true;
      }
      return false;
    }
  }  // namespace

  void validateScenarioConfig(const ScenarioConfig& config) {
    if (config.enabled && config.actors.empty()) {
      throw std::invalid_argument(
          "scenario requires at least one actor when enabled");
    }
    for (std::size_t i = 0; i < config.actors.size(); ++i) {
      const auto& actor = config.actors[i];
      if (actor.model_name.empty() || actor.chassis_link.empty()) {
        throw std::invalid_argument(
            "scenario actor requires model and chassis link");
      }
      if (!motionValid(actor.motion)) {
        throw std::invalid_argument("scenario actor has invalid motion");
      }
      if (actor.model_name == actor.chassis_link) {
        // 不禁止同名本身，但必须确保不同 actor 不复用同一模型实例。
      }
      for (std::size_t j = 0; j < i; ++j) {
        if (config.actors[j].model_name == actor.model_name) {
          throw std::invalid_argument(
              "scenario actors must use distinct model instances");
        }
      }
      if (!actor.center_m.allFinite() || !std::isfinite(actor.amplitude_m)
          || actor.amplitude_m < 0
          || !std::isfinite(actor.angular_frequency_radps)
          || !std::isfinite(actor.phase_rad)
          || !std::isfinite(actor.max_speed_mps) || actor.max_speed_mps <= 0
          || !std::isfinite(actor.heading_rad)
          || !std::isfinite(actor.linear_speed_mps)
          || actor.linear_speed_mps <= 0
          || !std::isfinite(actor.stop_duration_s)
          || actor.stop_duration_s < 0) {
        throw std::invalid_argument("scenario actor contains invalid bounds");
      }
      if (actor.motion != ScenarioMotion::kStationary
          && !(actor.amplitude_m > 0)) {
        throw std::invalid_argument(
            "moving scenario actor requires positive amplitude");
      }
      if ((actor.motion == ScenarioMotion::kSinusoidalCrossing
           || actor.motion == ScenarioMotion::kCircular)
          && !(actor.angular_frequency_radps > 0)) {
        throw std::invalid_argument(
            "sinusoidal/circular motion requires positive angular frequency");
      }
    }
  }

  ScenarioSetpoint evaluateScenarioMotion(const ScenarioActorConfig& config,
                                          double time_s) {
    ScenarioSetpoint setpoint;
    if (!std::isfinite(time_s)) {
      throw std::invalid_argument("scenario evaluation time must be finite");
    }
    const double x0 = config.center_m.x();
    const double y0 = config.center_m.y();
    const double z0 = config.center_m.z();
    const double amplitude = config.amplitude_m;
    setpoint.yaw_rad = config.heading_rad;
    switch (config.motion) {
      case ScenarioMotion::kStationary:
        setpoint.position = {x0, y0, z0};
        return setpoint;
      case ScenarioMotion::kLinearPingPong: {
        const double speed = config.max_speed_mps;
        const double half_period = amplitude / speed;
        const double period = 2.0 * (2.0 * half_period);
        double local = std::fmod(time_s, period);
        if (local < 0) {
          local += period;
        }
        // 从负向端点出发，到达正向端点后折返，周期包含往返各 2A。
        if (local < 2.0 * half_period) {
          setpoint.position.x() = x0 - amplitude + speed * local;
          setpoint.velocity.x() = speed;
        } else {
          setpoint.position.x() = x0 + amplitude
                                - speed * (local - 2.0 * half_period);
          setpoint.velocity.x() = -speed;
        }
        setpoint.position.y() = y0;
        setpoint.position.z() = z0;
        return setpoint;
      }
      case ScenarioMotion::kSinusoidalCrossing: {
        const double theta = config.angular_frequency_radps * time_s
                           + config.phase_rad;
        setpoint.position = {x0, y0 + amplitude * std::sin(theta), z0};
        setpoint.velocity.y() = amplitude * config.angular_frequency_radps
                              * std::cos(theta);
        return setpoint;
      }
      case ScenarioMotion::kRandomPatrol: {
        // 每段仅由相位和段号决定，变更仿真步长或重放不会改变随机航点。
        // smoothstep 的最大导数为 1.5，最长弦为 2R。
        const double period = 3.0 * amplitude / config.max_speed_mps;
        const double segment = std::max(time_s, 0.0) / period;
        const double u = segment - std::floor(segment);
        const auto waypoint = [&](double index) -> Eigen::Vector3d {
          const auto seed = static_cast<unsigned>(
              std::abs(std::remainder(config.phase_rad, kTwoPi)) * 1e8);
          std::minstd_rand rng(seed
                               + static_cast<unsigned>(std::fmod(index, 1e8))
                                     * 2654435761U);
          const double angle = kTwoPi * rng() / rng.max();
          const double radius =
              amplitude * std::sqrt(static_cast<double>(rng()) / rng.max());
          return {radius * std::cos(angle), radius * std::sin(angle), 0.0};
        };
        const auto a = waypoint(std::floor(segment));
        const auto b = waypoint(std::floor(segment) + 1.0);
        setpoint.position = config.center_m + a
                          + u * u * (3.0 - 2.0 * u) * (b - a);
        setpoint.velocity = 6.0 * u * (1.0 - u) / period * (b - a);
        return setpoint;
      }
      case ScenarioMotion::kCircular: {
        const double theta = config.angular_frequency_radps * time_s
                           + config.phase_rad;
        setpoint.position = {x0 + amplitude * std::cos(theta),
                             y0 + amplitude * std::sin(theta), z0};
        setpoint.velocity = {
            -amplitude * config.angular_frequency_radps * std::sin(theta),
            amplitude * config.angular_frequency_radps * std::cos(theta), 0.0};
        setpoint.yaw_rad = config.heading_rad + theta + 0.5 * kPi;
        setpoint.yaw_rate_radps = config.angular_frequency_radps;
        return setpoint;
      }
      case ScenarioMotion::kStopAndGo: {
        const double speed = config.linear_speed_mps;
        const double travel = 2.0 * amplitude / speed;
        const double stop = config.stop_duration_s;
        const double cycle = 2.0 * (travel + stop);
        double local = std::fmod(time_s, cycle);
        if (local < 0) {
          local += cycle;
        }
        setpoint.position.x() = x0;
        setpoint.position.z() = z0;
        if (local < travel) {
          setpoint.position.y() = y0 - amplitude + speed * local;
          setpoint.velocity.y() = speed;
        } else if (local < travel + stop) {
          setpoint.position.y() = y0 + amplitude;
        } else if (local < 2.0 * travel + stop) {
          const double moving = local - travel - stop;
          setpoint.position.y() = y0 + amplitude - speed * moving;
          setpoint.velocity.y() = -speed;
        } else {
          setpoint.position.y() = y0 - amplitude;
        }
        return setpoint;
      }
    }
    return setpoint;
  }

  struct ScenarioControl::Impl
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      final : public gz::sim::System,
              public gz::sim::ISystemPreUpdate,
              public gz::sim::ISystemPostUpdate
#endif
  {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    struct ActorRuntime {
      std::uint64_t id{0};
      ScenarioActorConfig config;
      gz::sim::Entity model{gz::sim::kNullEntity};
      gz::sim::Entity chassis{gz::sim::kNullEntity};
      bool bound{false};
      Eigen::Vector2d force_integral{Eigen::Vector2d::Zero()};
      double torque_integral{0.0};
      ActorTruth truth;
    };
    explicit Impl(ScenarioConfig c) : config(std::move(c)) {
      validateScenarioConfig(config);
      actors.resize(config.actors.size());
      for (std::size_t i = 0; i < config.actors.size(); ++i) {
        actors[i].id = i + 1;
        actors[i].config = config.actors[i];
        actors[i].truth.actor_id = i + 1;
        actors[i].truth.model_name = config.actors[i].model_name;
      }
    }
    ~Impl() = default;

    void bind(ActorRuntime& actor, gz::sim::EntityComponentManager& ecm) {
      actor.model = ecm.EntityByComponents(
          gz::sim::components::Model(),
          gz::sim::components::Name(actor.config.model_name));
      if (actor.model == gz::sim::kNullEntity) {
        return;
      }
      gz::sim::Model model(actor.model);
      actor.chassis = model.LinkByName(ecm, actor.config.chassis_link);
      if (actor.chassis == gz::sim::kNullEntity) {
        throw std::runtime_error("scenario actor chassis link not found: "
                                 + actor.config.model_name + "/"
                                 + actor.config.chassis_link);
      }
      gz::sim::Link(actor.chassis).EnableVelocityChecks(ecm);
      actor.bound = true;
    }

    void reset() {
      std::lock_guard<std::mutex> lock(truth_mutex);
      for (auto& actor : actors) {
        actor.model = gz::sim::kNullEntity;
        actor.chassis = gz::sim::kNullEntity;
        actor.bound = false;
        actor.force_integral.setZero();
        actor.torque_integral = 0.0;
        actor.truth = ActorTruth{};
      }
      truths.clear();
    }

    ScenarioConfig config;
    std::vector<ActorRuntime> actors;
    mutable std::mutex truth_mutex;
    std::vector<ActorTruth> truths;
#else
    explicit Impl(ScenarioConfig c) : config(std::move(c)) {
      validateScenarioConfig(config);
    }
    ~Impl() = default;
    void reset() {
      std::lock_guard<std::mutex> lock(truth_mutex);
      truths.clear();
    }
    ScenarioConfig config;
    mutable std::mutex truth_mutex;
    std::vector<ActorTruth> truths;
#endif

#ifdef PURE_NAV_HAS_GAZEBO_SIM
    void PreUpdate(const gz::sim::UpdateInfo& info,
                   gz::sim::EntityComponentManager& ecm) override {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      if (info.paused) {
        return;
      }
      const double time_s = std::chrono::duration<double>(info.simTime).count();
      const double dt = std::chrono::duration<double>(info.dt).count();
      for (auto& actor : actors) {
        if (!actor.bound) {
          bind(actor, ecm);
        }
        if (!actor.bound) {
          continue;
        }
        const ScenarioSetpoint setpoint = evaluateScenarioMotion(actor.config,
                                                                 time_s);
        gz::sim::Link link(actor.chassis);
        const auto pose = gz::sim::worldPose(actor.chassis, ecm);
        const auto current_velocity = link.WorldLinearVelocity(ecm).value_or(
            gz::math::Vector3d::Zero);
        const auto current_angular = link.WorldAngularVelocity(ecm).value_or(
            gz::math::Vector3d::Zero);

        Eigen::Vector2d desired_xy(setpoint.velocity.x(),
                                   setpoint.velocity.y());
        Eigen::Vector2d error_xy(setpoint.position.x() - pose.Pos().X(),
                                 setpoint.position.y() - pose.Pos().Y());
        desired_xy += 2.0 * error_xy;
        const double desired_limit = 2.0
                                   * std::max(actor.config.max_speed_mps, 0.5);
        const double desired_norm = desired_xy.norm();
        if (desired_norm > desired_limit) {
          desired_xy *= desired_limit / desired_norm;
        }
        const Eigen::Vector2d velocity_error(
            desired_xy.x() - current_velocity.X(),
            desired_xy.y() - current_velocity.Y());
        // 与 RobotControl 相同的力积分速度环；带限幅避免求解器发散。
        const double kp = 200.0;
        const double ki = 1200.0;
        const double force_limit = 200.0;
        const double integral_limit = 60.0;
        Eigen::Vector2d force;
        for (int axis = 0; axis < 2; ++axis) {
          const double candidate = std::clamp(
              actor.force_integral[axis] + ki * velocity_error[axis] * dt,
              -integral_limit, integral_limit);
          const double total = kp * velocity_error[axis] + candidate;
          if (std::abs(total) <= force_limit
              || total * velocity_error[axis] <= 0.0) {
            actor.force_integral[axis] = candidate;
          }
          force[axis] = std::clamp(
              kp * velocity_error[axis] + actor.force_integral[axis],
              -force_limit, force_limit);
        }

        const double yaw_error = std::remainder(
            setpoint.yaw_rad - pose.Rot().Yaw(), kTwoPi);
        const double desired_yaw_rate = setpoint.yaw_rate_radps
                                      + 3.0 * yaw_error;
        const double yaw_rate_error = desired_yaw_rate - current_angular.Z();
        const double kp_torque = 100.0;
        const double ki_torque = 300.0;
        const double torque_limit = 60.0;
        const double integral_limit_torque = 15.0;
        const double candidate_torque = std::clamp(
            actor.torque_integral + ki_torque * yaw_rate_error * dt,
            -integral_limit_torque, integral_limit_torque);
        const double total_torque = kp_torque * yaw_rate_error
                                  + candidate_torque;
        if (std::abs(total_torque) <= torque_limit
            || total_torque * yaw_rate_error <= 0.0) {
          actor.torque_integral = candidate_torque;
        }
        const double torque = std::clamp(
            kp_torque * yaw_rate_error + actor.torque_integral, -torque_limit,
            torque_limit);
        link.AddWorldWrench(ecm, gz::math::Vector3d(force.x(), force.y(), 0.0),
                            gz::math::Vector3d(0.0, 0.0, torque));
      }
#endif
    }
#endif

#ifdef PURE_NAV_HAS_GAZEBO_SIM
    void PostUpdate(const gz::sim::UpdateInfo& info,
                    const gz::sim::EntityComponentManager& ecm) override {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      const double time_s = std::chrono::duration<double>(info.simTime).count();
      const core::Timestamp stamp_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime)
              .count();
      std::lock_guard<std::mutex> lock(truth_mutex);
      if (truths.size() != actors.size()) {
        truths.resize(actors.size());
      }
      for (std::size_t i = 0; i < actors.size(); ++i) {
        auto& actor = actors[i];
        auto& truth = truths[i];
        truth.actor_id = actor.id;
        truth.model_name = actor.config.model_name;
        truth.stamp_ns = stamp_ns;
        truth.simulation_time_s = time_s;
        if (!actor.bound) {
          truth.pose = {};
          truth.linear_velocity = core::Vec3d::Zero();
          truth.angular_velocity = core::Vec3d::Zero();
          continue;
        }
        const auto pose = gz::sim::worldPose(actor.chassis, ecm);
        truth.pose.position = {pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z()};
        truth.pose.orientation = core::Quaterniond(
            pose.Rot().W(), pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z());
        gz::sim::Link link(actor.chassis);
        const auto linear = link.WorldLinearVelocity(ecm).value_or(
            gz::math::Vector3d::Zero);
        const auto angular = link.WorldAngularVelocity(ecm).value_or(
            gz::math::Vector3d::Zero);
        truth.linear_velocity = {linear.X(), linear.Y(), linear.Z()};
        truth.angular_velocity = {angular.X(), angular.Y(), angular.Z()};
      }
#endif
    }
#endif
  };

  ScenarioControl::ScenarioControl(ScenarioConfig config)
      : impl_(std::make_shared<Impl>(std::move(config))) {
  }
  ScenarioControl::~ScenarioControl() = default;

  void ScenarioControl::reset() {
    if (impl_) {
      impl_->reset();
    }
  }

  std::vector<ActorTruth> ScenarioControl::truth() const {
    if (!impl_) {
      return {};
    }
    std::lock_guard<std::mutex> lock(impl_->truth_mutex);
    return impl_->truths;
  }

  std::shared_ptr<void> ScenarioControl::systemHandle() const {
    return std::shared_ptr<void>(impl_, impl_.get());
  }
}  // namespace pure::simulation
