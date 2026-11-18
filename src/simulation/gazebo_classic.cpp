#include "gazebo_classic.hpp"

#include <atomic>
#include <utility>

#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#endif

namespace pure::simulation {
  namespace {
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    std::atomic_bool server_in_use{false};
#endif
  }  // namespace

  struct GazeboClassic::Impl {
    explicit Impl(GazeboClassicConfig value) : config(std::move(value)) {}
    GazeboClassicConfig config;
    bool active{false};
    bool has_command{false};
    core::Vec3d linear{core::Vec3d::Zero()};
    core::Vec3d angular{core::Vec3d::Zero()};
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    bool owns_server{false};
    gazebo::physics::WorldPtr world;
    gazebo::physics::ModelPtr model;
    ~Impl() {
      model.reset();
      world.reset();
      if (owns_server) {
        gazebo::shutdown();
        server_in_use = false;
      }
    }
#endif
  };

  bool gazeboClassicAvailable() noexcept {
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    return true;
#else
    return false;
#endif
  }

  GazeboClassic::GazeboClassic(GazeboClassicConfig config)
      : impl_(std::make_unique<Impl>(std::move(config))) {
    validateConfig(impl_->config);
  }

  GazeboClassic::~GazeboClassic() { stop(); }

  void GazeboClassic::init() {
    stop();
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    if (impl_->world) {
      impl_->world->Reset();
      return;
    }
    if (server_in_use.exchange(true)) {
      throw std::logic_error(
          "Gazebo Classic server already owned by another product");
    }
    impl_->owns_server = true;
    try {
      if (!gazebo::setupServer()) {
        throw std::runtime_error("Gazebo Classic server setup failed");
      }
      impl_->world = gazebo::loadWorld(impl_->config.world.string());
      if (!impl_->world) {
        throw std::runtime_error("Gazebo Classic could not load world");
      }
      impl_->world->SetPaused(true);
      impl_->world->Physics()->SetMaxStepSize(impl_->config.step_size_s);
      // 调度频率由应用负责，避免世界文件的更新频率再次限速。
      impl_->world->Physics()->SetRealTimeUpdateRate(0);
      impl_->model = impl_->world->ModelByName(impl_->config.model);
      if (!impl_->model) {
        throw std::runtime_error("simulation model not found: " +
                                 impl_->config.model);
      }
    } catch (...) {
      impl_->model.reset();
      impl_->world.reset();
      gazebo::shutdown();
      impl_->owns_server = false;
      server_in_use = false;
      try {
        throw;
      } catch (const gazebo::common::Exception& error) {
        // Classic 的异常不继承 std::exception，转换后交给应用统一报告。
        throw std::runtime_error("Gazebo Classic initialization failed: " +
                                 error.GetErrorStr());
      }
    }
#else
    throw std::runtime_error(
        "Gazebo Classic backend unavailable; install libgazebo-dev and "
        "configure with -DPURE_NAV_WITH_GAZEBO_CLASSIC=ON");
#endif
  }

  double GazeboClassic::getFreq() const noexcept {
    return 1.0 / impl_->config.step_size_s;
  }

  core::SimulationBackend GazeboClassic::backend() const noexcept {
    return core::SimulationBackend::kGazeboClassic;
  }

  void GazeboClassic::start() {
    (void)state();
    impl_->active = true;
  }

  void GazeboClassic::stop() noexcept {
    impl_->active = false;
    impl_->has_command = false;
    impl_->linear.setZero();
    impl_->angular.setZero();
  }

  bool GazeboClassic::running() const noexcept { return impl_->active; }

  void GazeboClassic::setVelocity(const core::Vec3d& linear,
                                  const core::Vec3d& angular) {
    if (!linear.allFinite() || !angular.allFinite()) {
      throw std::invalid_argument("simulation velocity must be finite");
    }
    (void)state();
    impl_->linear = linear;
    impl_->angular = angular;
    impl_->has_command = true;
  }

  core::SimulationState GazeboClassic::step() {
    if (!running()) {
      throw std::logic_error("simulation is not running");
    }
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    if (impl_->has_command) {
      const auto rotation = impl_->model->WorldPose().Rot();
      const auto& v = impl_->linear;
      const auto& w = impl_->angular;
      impl_->model->SetLinearVel(
          rotation.RotateVector(ignition::math::Vector3d(v.x(), v.y(), v.z())));
      impl_->model->SetAngularVel(
          rotation.RotateVector(ignition::math::Vector3d(w.x(), w.y(), w.z())));
    }
    // Step(1) 需要后台 Run 线程；此产品用 RunBlocking 在调用线程推进。
    impl_->world->SetPaused(false);
    gazebo::runWorld(impl_->world, 1);
    impl_->world->SetPaused(true);
#endif
    return state();
  }

  core::SimulationState GazeboClassic::state() const {
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    if (impl_->model) {
      core::SimulationState result;
      result.time_s = impl_->world->SimTime().Double();
      const auto pose = impl_->model->WorldPose();
      result.pose.position = {pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z()};
      result.pose.orientation = core::Quaterniond(
          pose.Rot().W(), pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z());
      const auto linear = impl_->model->WorldLinearVel();
      const auto angular = impl_->model->WorldAngularVel();
      result.linear_velocity = {linear.X(), linear.Y(), linear.Z()};
      result.angular_velocity = {angular.X(), angular.Y(), angular.Z()};
      return result;
    }
#endif
    throw std::logic_error("simulation is not initialized");
  }
}  // namespace pure::simulation
