#include "ignition_gazebo.hpp"

#include <chrono>
#include <cmath>
#include <utility>

#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Server.hh>
#include <ignition/gazebo/ServerConfig.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Name.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/Physics.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>

namespace {
  namespace sim = ignition::gazebo;
  class VelocityBridge final : public sim::System,
                               public sim::ISystemPreUpdate,
                               public sim::ISystemPostUpdate {
  public:
    explicit VelocityBridge(pure::simulation::SimulationConfig c)
        : config(std::move(c)) {
    }
    pure::simulation::SimulationConfig config;
    sim::Entity entity{sim::kNullEntity};
    ignition::math::Vector3d linear{0, 0, 0}, angular{0, 0, 0};
    pure::core::SimulationState truth;
    bool ready{false};

    void PreUpdate(const sim::UpdateInfo&,
                   sim::EntityComponentManager& ecm) override {
      if (entity == sim::kNullEntity) {
        const auto model = ecm.EntityByComponents(
            sim::components::Model(), sim::components::Name(config.model));
        if (model == sim::kNullEntity) {
          return;
        }
        entity = sim::Model(model).LinkByName(ecm, config.chassis_link);
        if (entity == sim::kNullEntity) {
          return;
        }
        sim::Link(entity).EnableVelocityChecks(ecm);
      }
      // Fortress Link commands are expressed in the link frame.
      sim::Link(entity).SetLinearVelocity(ecm, linear);
      sim::Link(entity).SetAngularVelocity(ecm, angular);
    }
    void PostUpdate(const sim::UpdateInfo& info,
                    const sim::EntityComponentManager& ecm) override {
      if (entity == sim::kNullEntity) {
        return;
      }
      const sim::Link link(entity);
      const auto pose = link.WorldPose(ecm);
      const auto v = link.WorldLinearVelocity(ecm);
      const auto w = link.WorldAngularVelocity(ecm);
      ready = pose.has_value() && v.has_value() && w.has_value();
      if (!ready) {
        return;
      }
      truth.time_s = std::chrono::duration<double>(info.simTime).count();
      truth.pose.position = {pose->Pos().X(), pose->Pos().Y(), pose->Pos().Z()};
      truth.pose.orientation = {pose->Rot().W(), pose->Rot().X(),
                                pose->Rot().Y(), pose->Rot().Z()};
      truth.linear_velocity = {v->X(), v->Y(), v->Z()};
      truth.angular_velocity = {w->X(), w->Y(), w->Z()};
    }
  };
}  // namespace
#endif

namespace pure::simulation {
  struct IgnitionGazebo::Impl {
    explicit Impl(IgnitionGazeboConfig c) : config(std::move(c)) {
    }
    IgnitionGazeboConfig config;
    bool active{false}, initialized{false};
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    std::shared_ptr<VelocityBridge> bridge;
    // Destroy the server before its system state.
    std::unique_ptr<ignition::gazebo::Server> server;
#endif
  };
  bool ignitionGazeboAvailable() noexcept {
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    return true;
#else
    return false;
#endif
  }
  IgnitionGazebo::IgnitionGazebo(IgnitionGazeboConfig config)
      : impl_(std::make_unique<Impl>(std::move(config))) {
    validateConfig(impl_->config);
    if (impl_->config.chassis_link.empty()) {
      throw std::invalid_argument("Ignition requires an explicit chassis link");
    }
    if (impl_->config.render_sensors) {
      throw std::invalid_argument(
          "Ignition backend does not expose rendering sensors");
    }
  }
  IgnitionGazebo::~IgnitionGazebo() {
    stop();
  }
  void IgnitionGazebo::init() {
    stop();
    impl_->initialized = false;
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    impl_->server.reset();
    impl_->bridge.reset();
    sdf::Root root;
    const auto errors = root.Load(impl_->config.world.string());
    const auto* world = root.WorldByIndex(0);
    if (!errors.empty() || !world || root.WorldCount() != 1) {
      throw std::runtime_error("invalid Ignition SDF: "
                               + (errors.empty()
                                      ? std::string("expected one world")
                                      : errors.front().Message()));
    }
    if (!world->PhysicsByIndex(0)
        || std::abs(world->PhysicsByIndex(0)->MaxStepSize()
                    - impl_->config.step_size_s)
               > 1e-12) {
      throw std::invalid_argument(
          "SDF max_step_size must match simulation config");
    }
    const auto* model = world->ModelByName(impl_->config.model);
    if (!model || !model->LinkByName(impl_->config.chassis_link)) {
      throw std::runtime_error("Ignition model or chassis link not found");
    }
    ignition::gazebo::ServerConfig config;
    config.SetSdfFile(impl_->config.world.string());
    config.SetUpdateRate(1e9);
    impl_->server = std::make_unique<ignition::gazebo::Server>(config);
    impl_->bridge = std::make_shared<VelocityBridge>(impl_->config);
    if (!impl_->server->AddSystem(impl_->bridge).value_or(false)
        || !impl_->server->Run(true, 1, false) || !impl_->bridge->ready) {
      throw std::runtime_error(
          "Ignition initialization failed: no chassis feedback");
    }
    impl_->initialized = true;
#else
    throw std::runtime_error(
        "Ignition Gazebo unavailable; configure "
        "PURE_NAV_WITH_IGNITION_GAZEBO=ON (libignition-gazebo6-dev)");
#endif
  }
  double IgnitionGazebo::getFreq() const noexcept {
    return 1. / impl_->config.step_size_s;
  }
  core::SimulationBackend IgnitionGazebo::backend() const noexcept {
    return core::SimulationBackend::kIgnitionGazebo;
  }
  void IgnitionGazebo::start() {
    (void)state();
    impl_->active = true;
  }
  void IgnitionGazebo::stop() noexcept {
    impl_->active = false;
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    if (impl_->bridge) {
      impl_->bridge->linear.Set(0, 0, 0);
      impl_->bridge->angular.Set(0, 0, 0);
    }
#endif
  }
  bool IgnitionGazebo::running() const noexcept {
    return impl_->active;
  }
  core::SimulationState IgnitionGazebo::state() const {
    if (!impl_->initialized) {
      throw std::logic_error("simulation is not initialized");
    }
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    if (!impl_->bridge->ready) {
      throw std::runtime_error("Ignition chassis feedback unavailable");
    }
    return impl_->bridge->truth;
#else
    return {};
#endif
  }
  core::SimulationState IgnitionGazebo::step() {
    if (!running()) {
      throw std::logic_error("simulation is not running");
    }
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    if (!impl_->server->Run(true, 1, false)) {
      throw std::runtime_error("Ignition step failed");
    }
#endif
    return state();
  }
  void IgnitionGazebo::setVelocity(const core::Vec3d& v, const core::Vec3d& w) {
    if (!v.allFinite() || !w.allFinite()) {
      throw std::invalid_argument("velocity must be finite");
    }
    (void)state();
#ifdef PURE_NAV_HAS_IGNITION_GAZEBO
    impl_->bridge->linear.Set(v.x(), v.y(), v.z());
    impl_->bridge->angular.Set(w.x(), w.y(), w.z());
#endif
  }
}  // namespace pure::simulation
