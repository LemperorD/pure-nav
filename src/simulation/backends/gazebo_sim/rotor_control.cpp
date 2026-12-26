#include "rotor_control.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <utility>

#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/Joint.hh>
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
    constexpr double kOutpostSpeed = 0.8 * kPi;  // 0.4 r/s
    constexpr double kRuneSmallSpeed = kPi / 3.0;
    constexpr double kPhaseGain = 8.0;
    constexpr double kMaxPhaseCorrection = 0.5;
    constexpr double kMaxCommandRadps = 8.0;

    bool finite(double value) {
      return std::isfinite(value);
    }

#ifdef PURE_NAV_HAS_GAZEBO_SIM
    core::Pose3D convertPose(const gz::math::Pose3d& pose) {
      core::Pose3D result;
      result.position = {pose.X(), pose.Y(), pose.Z()};
      result.orientation = core::Quaterniond(pose.Rot().W(), pose.Rot().X(),
                                             pose.Rot().Y(), pose.Rot().Z());
      return result;
    }
#endif

  }  // namespace

  void validateRotorSpec(const RotorSpec& spec) {
    if (spec.mode != RotorMode::kOutpost && spec.mode != RotorMode::kRuneSmall
        && spec.mode != RotorMode::kRuneLarge) {
      throw std::invalid_argument("unsupported rotor mode");
    }
    if (spec.model_name.empty() || spec.joint_name.empty()) {
      throw std::invalid_argument("rotor requires model and joint names");
    }
    if (!finite(spec.initial_angle_rad) || !finite(spec.direction)
        || std::abs(std::abs(spec.direction) - 1.0) > 1e-9) {
      throw std::invalid_argument(
          "rotor initial angle must be finite and direction must be +/-1");
    }
    for (double value : {spec.constant_speed_radps, spec.amplitude_radps,
                         spec.frequency_radps, spec.phase_rad}) {
      if (!finite(value)) {
        throw std::invalid_argument("rotor parameters must be finite");
      }
    }
    if (spec.constant_speed_radps < 0.0 || spec.amplitude_radps < 0.0
        || spec.frequency_radps < 0.0) {
      throw std::invalid_argument(
          "rotor speed/amplitude/frequency must be non-negative");
    }
    if (spec.mode == RotorMode::kRuneLarge
        && (spec.frequency_radps <= 0.0 || spec.amplitude_radps <= 0.0)) {
      throw std::invalid_argument(
          "large rune requires positive amplitude and frequency");
    }
  }

  RotorSetpoint evaluateRotor(const RotorSpec& spec, double elapsed_s) {
    validateRotorSpec(spec);
    if (!finite(elapsed_s)) {
      throw std::invalid_argument("rotor evaluation time must be finite");
    }
    const double sign = spec.direction < 0.0 ? -1.0 : 1.0;
    const double t = elapsed_s;
    RotorSetpoint result;
    switch (spec.mode) {
      case RotorMode::kOutpost: {
        const double speed = spec.constant_speed_radps > 0.0
                               ? spec.constant_speed_radps
                               : kOutpostSpeed;
        result.velocity_radps = sign * speed;
        result.angle_rad = spec.initial_angle_rad + result.velocity_radps * t;
        return result;
      }
      case RotorMode::kRuneSmall: {
        const double speed = spec.constant_speed_radps > 0.0
                               ? spec.constant_speed_radps
                               : kRuneSmallSpeed;
        result.velocity_radps = sign * speed;
        result.angle_rad = spec.initial_angle_rad + result.velocity_radps * t;
        return result;
      }
      case RotorMode::kRuneLarge: {
        // omega_l(t) = s * (a sin(k t + phi) + b), b = 2.090 - a.
        // Analytic integral (never omega(t) * t):
        // theta_l(t) = theta0 + s * [b t + a/k (cos(phi) - cos(k t + phi))].
        const double a = spec.amplitude_radps;
        const double k = spec.frequency_radps;
        const double phi = spec.phase_rad;
        const double b = 2.090 - a;
        result.velocity_radps = sign * (a * std::sin(k * t + phi) + b);
        result.angle_rad =
            spec.initial_angle_rad
            + sign
                  * (b * t + (a / k) * (std::cos(phi) - std::cos(k * t + phi)));
        return result;
      }
    }
    throw std::invalid_argument("unsupported rotor mode");
  }

  struct RotorControl::Impl
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      final : public gz::sim::System,
              public gz::sim::ISystemPreUpdate,
              public gz::sim::ISystemPostUpdate
#endif
  {
    struct Runtime {
      RotorSpec spec;
      bool bound{false};
#ifdef PURE_NAV_HAS_GAZEBO_SIM
      gz::sim::Entity model{gz::sim::kNullEntity};
      gz::sim::Entity joint{gz::sim::kNullEntity};
      std::vector<std::pair<std::string, gz::sim::Entity>> links;
#endif
      RotorFeedback feedback;
    };
    explicit Impl(std::vector<RotorSpec> input) {
      if (input.empty()) {
        throw std::invalid_argument(
            "rotor control requires at least one rotor");
      }
      for (const auto& spec : input) {
        validateRotorSpec(spec);
        Runtime runtime;
        runtime.spec = spec;
        runtime.feedback.mode = spec.mode;
        runtime.feedback.model_name = spec.model_name;
        runtime.feedback.joint_name = spec.joint_name;
        runtime.feedback.theoretical_angle_rad = spec.initial_angle_rad;
        rotors.push_back(std::move(runtime));
      }
    }
    std::vector<Runtime> rotors;
    bool initialized{false};
    double origin_time_s{0.0};
    mutable std::mutex mutex;

#ifdef PURE_NAV_HAS_GAZEBO_SIM
    void bind(Runtime& runtime, gz::sim::EntityComponentManager& ecm,
              bool initial_phase) {
      runtime.model = ecm.EntityByComponents(
          gz::sim::components::Model(),
          gz::sim::components::Name(runtime.spec.model_name));
      if (runtime.model == gz::sim::kNullEntity) {
        throw std::runtime_error("rotor model not found: "
                                 + runtime.spec.model_name);
      }
      gz::sim::Model model(runtime.model);
      runtime.joint = model.JointByName(ecm, runtime.spec.joint_name);
      if (runtime.joint == gz::sim::kNullEntity) {
        throw std::runtime_error("rotor joint not found: "
                                 + runtime.spec.model_name + "/"
                                 + runtime.spec.joint_name);
      }
      gz::sim::Joint joint(runtime.joint);
      joint.EnablePositionCheck(ecm);
      joint.EnableVelocityCheck(ecm);
      // Apply the initial phase exactly once; the model SDF leaves the joint
      // at zero so controller and SDF never double-apply initial_angle_rad.
      if (initial_phase) {
        joint.ResetPosition(ecm, {runtime.spec.initial_angle_rad});
        joint.ResetVelocity(ecm, {0.0});
      }
      const bool rune = runtime.spec.mode == RotorMode::kRuneSmall
                     || runtime.spec.mode == RotorMode::kRuneLarge;
      const std::vector<std::string> names =
          rune ? std::vector<std::string>{"rotor",   "blade_0", "blade_1",
                                          "blade_2", "blade_3", "blade_4"}
               : std::vector<std::string>{"rotor", "armor_0", "armor_1",
                                          "armor_2"};
      runtime.links.clear();
      for (const auto& name : names) {
        const auto entity = model.LinkByName(ecm, name);
        if (entity != gz::sim::kNullEntity) {
          runtime.links.emplace_back(name, entity);
        }
      }
      runtime.bound = true;
    }

    double jointPosition(const Runtime& runtime,
                         const gz::sim::EntityComponentManager& ecm) const {
      const auto value = gz::sim::Joint(runtime.joint).Position(ecm);
      return value && !value->empty() ? value->front()
                                      : runtime.spec.initial_angle_rad;
    }

    double jointVelocity(const Runtime& runtime,
                         const gz::sim::EntityComponentManager& ecm) const {
      const auto value = gz::sim::Joint(runtime.joint).Velocity(ecm);
      return value && !value->empty() ? value->front() : 0.0;
    }

    void PreUpdate(const gz::sim::UpdateInfo& info,
                   gz::sim::EntityComponentManager& ecm) override {
      if (info.paused) {
        return;
      }
      const double time_s = std::chrono::duration<double>(info.simTime).count();
      double dt = std::chrono::duration<double>(info.dt).count();
      if (!(dt > 0.0)) {
        dt = 1e-3;
      }
      if (!initialized) {
        origin_time_s = time_s;
        for (auto& runtime : rotors) {
          if (!runtime.bound) {
            bind(runtime, ecm, true);
          }
        }
        initialized = true;
      }
      const double elapsed = time_s - origin_time_s;
      for (auto& runtime : rotors) {
        if (!runtime.bound) {
          bind(runtime, ecm, true);
        }
        const auto setpoint = evaluateRotor(runtime.spec, elapsed);
        const auto next = evaluateRotor(runtime.spec, elapsed + dt);
        const double feedforward = (next.angle_rad - setpoint.angle_rad) / dt;
        const double measured = jointPosition(runtime, ecm);
        double error = std::remainder(setpoint.angle_rad - measured, kTwoPi);
        error = std::clamp(error, -kMaxPhaseCorrection, kMaxPhaseCorrection);
        const double command = std::clamp(feedforward + kPhaseGain * error,
                                          -kMaxCommandRadps, kMaxCommandRadps);
        gz::sim::Joint(runtime.joint).SetVelocity(ecm, {command});
      }
    }

    void PostUpdate(const gz::sim::UpdateInfo& info,
                    const gz::sim::EntityComponentManager& ecm) override {
      if (!initialized) {
        return;
      }
      const double time_s = std::chrono::duration<double>(info.simTime).count();
      const double elapsed = time_s - origin_time_s;
      std::lock_guard<std::mutex> lock(mutex);
      for (auto& runtime : rotors) {
        const auto setpoint = evaluateRotor(runtime.spec, elapsed);
        auto& feedback = runtime.feedback;
        feedback.mode = runtime.spec.mode;
        feedback.model_name = runtime.spec.model_name;
        feedback.joint_name = runtime.spec.joint_name;
        feedback.simulation_time_s = elapsed;
        feedback.theoretical_angle_rad = setpoint.angle_rad;
        feedback.theoretical_velocity_radps = setpoint.velocity_radps;
        feedback.measured_angle_rad = jointPosition(runtime, ecm);
        feedback.measured_velocity_radps = jointVelocity(runtime, ecm);
        feedback.phase_error_rad = std::remainder(
            setpoint.angle_rad - feedback.measured_angle_rad, kTwoPi);
        feedback.links.clear();
        for (const auto& [name, entity] : runtime.links) {
          feedback.links.push_back(
              {name, convertPose(gz::sim::worldPose(entity, ecm))});
        }
      }
    }
#endif

    void reset() {
      initialized = false;
      origin_time_s = 0.0;
      std::lock_guard<std::mutex> lock(mutex);
      for (auto& runtime : rotors) {
        runtime.bound = false;
#ifdef PURE_NAV_HAS_GAZEBO_SIM
        runtime.model = gz::sim::kNullEntity;
        runtime.joint = gz::sim::kNullEntity;
        runtime.links.clear();
#endif
        runtime.feedback = RotorFeedback{};
        runtime.feedback.mode = runtime.spec.mode;
        runtime.feedback.model_name = runtime.spec.model_name;
        runtime.feedback.joint_name = runtime.spec.joint_name;
        runtime.feedback.theoretical_angle_rad = runtime.spec.initial_angle_rad;
      }
    }
  };

  RotorControl::RotorControl(std::vector<RotorSpec> rotors)
      : impl_(std::make_shared<Impl>(std::move(rotors))) {
  }
  RotorControl::~RotorControl() = default;
  void RotorControl::reset() {
    impl_->reset();
  }
  std::vector<RotorFeedback> RotorControl::feedback() const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    std::vector<RotorFeedback> result;
    result.reserve(impl_->rotors.size());
    for (const auto& runtime : impl_->rotors) {
      result.push_back(runtime.feedback);
    }
    return result;
  }
  std::shared_ptr<void> RotorControl::systemHandle() const {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    return impl_;
#else
    return {};
#endif
  }
}  // namespace pure::simulation
