#include "gazebo_classic.hpp"

#include <atomic>
#include <cmath>
#include <limits>
#include <utility>

#include "simulation/common/volume_truth.hpp"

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
    explicit Impl(GazeboClassicConfig value) : config(std::move(value)) {
    }
    GazeboClassicConfig config;
    bool active{false};
    bool has_command{false};
    core::Vec3d linear{core::Vec3d::Zero()};
    core::Vec3d angular{core::Vec3d::Zero()};
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    bool owns_server{false};
    gazebo::physics::WorldPtr world;
    gazebo::physics::ModelPtr model;
    gazebo::physics::RayShapePtr ray;
    ~Impl() {
      ray.reset();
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

  GazeboClassic::~GazeboClassic() {
    stop();
  }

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
      impl_->ray = boost::dynamic_pointer_cast<gazebo::physics::RayShape>(
          impl_->world->Physics()->CreateShape(
              "ray", gazebo::physics::CollisionPtr()));
      if (!impl_->ray) {
        throw std::runtime_error("physics engine has no ray shape");
      }
      if (!impl_->model) {
        throw std::runtime_error("simulation model not found: "
                                 + impl_->config.model);
      }
    } catch (...) {
      impl_->ray.reset();
      impl_->model.reset();
      impl_->world.reset();
      gazebo::shutdown();
      impl_->owns_server = false;
      server_in_use = false;
      try {
        throw;
      } catch (const gazebo::common::Exception& error) {
        // Classic 的异常不继承 std::exception，转换后交给应用统一报告。
        throw std::runtime_error("Gazebo Classic initialization failed: "
                                 + error.GetErrorStr());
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

  bool GazeboClassic::running() const noexcept {
    return impl_->active;
  }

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

  core::PointCloudMap GazeboClassic::lidar(
      const core::DataHeader& header) const {
    (void)state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation scan requires Map");
    }
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = true;
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    const auto pose = impl_->model->WorldPose();
    const auto origin = pose.Pos() + pose.Rot().RotateVector({0, 0, .35});
    constexpr double range = 20.;
    const double pi = std::acos(-1.);
    for (int row = 0; row < 16; ++row) {
      const double elevation = (-30. + row * 3.) * pi / 180.;
      for (int col = 0; col < 360; ++col) {
        const double angle = col * pi / 180.;
        const auto direction = pose.Rot().RotateVector(ignition::math::Vector3d(
            std::cos(elevation) * std::cos(angle),
            std::cos(elevation) * std::sin(angle), std::sin(elevation)));
        impl_->ray->SetPoints(origin, origin + range * direction);
        double distance = range;
        std::string entity;
        impl_->ray->GetIntersection(distance, entity);
        if (entity.empty() || distance < .4 || distance >= range
            || entity.find(impl_->config.model + "::") == 0) {
          continue;
        }
        const auto point = origin + distance * direction;
        core::LidarPoint p;
        p.position = {static_cast<float>(point.X()),
                      static_cast<float>(point.Y()),
                      static_cast<float>(point.Z())};
        p.intensity = 1;
        scan.points.push_back(p);
      }
    }
#endif
    return scan;
  }

  core::TerrainMap GazeboClassic::terrainTruth(
      const core::DataHeader& header) const {
    [[maybe_unused]] const auto truth = state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation terrain requires Map");
    }
    core::TerrainMap terrain;
    auto& g = terrain.surface;
    g.header = header;
    g.width = 80;
    g.height = 80;
    g.origin = {-8, -8};
    g.resolution_m = .2;
    g.valid_until_ns = header.stamp_ns + 500000000;
    g.cells.resize(g.width * g.height);
#ifdef PURE_NAV_HAS_GAZEBO_CLASSIC
    const double ground = truth.pose.position.z() - impl_->config.base_height_m;
    const auto bbox = impl_->model->BoundingBox();
    for (std::size_t y = 0; y < g.height; ++y) {
      for (std::size_t x = 0; x < g.width; ++x) {
        const double wx = g.origin.x + (x + .5) * g.resolution_m;
        const double wy = g.origin.y + (y + .5) * g.resolution_m;
        auto& cell = g.cells[y * g.width + x];
        impl_->ray->SetPoints({wx, wy, 3}, {wx, wy, -2});
        double distance = 5;
        std::string entity;
        impl_->ray->GetIntersection(distance, entity);
        double top = 3 - distance;
        // Self-returns are not environmental obstacles. Query below the body's
        // lower bound, upward from below, to retain the floor even in contact.
        if (entity.find(impl_->config.model + "::") == 0) {
          const double end = bbox.Min().Z() + .005;
          impl_->ray->SetPoints({wx, wy, -2}, {wx, wy, end});
          impl_->ray->GetIntersection(distance, entity);
          top = -2 + distance;
        }
        if (entity.empty() || !std::isfinite(top)) {
          continue;
        }
        cell.observed_ns = header.stamp_ns;
        cell.ground_z = top;
        cell.normal = {0, 0, 1};
        cell.slope_rad = 0;
        cell.roughness_m = 0;
        cell.step_up_m = 0;
        cell.drop_down_m = 0;
        cell.clearance_m = std::numeric_limits<double>::infinity();
        cell.confidence = 1;
        cell.traversal_cost = 0;
        cell.support = core::GroundSupport::kSupported;
        const bool flat = std::abs(top - ground) <= .08;
        cell.type = flat ? core::TerrainType::kFlat
                         : core::TerrainType::kObstacle;
        cell.traversal = flat ? core::Traversability::kTraversable
                              : core::Traversability::kBlocked;
      }
    }
    // Neighbor slopes reject edges and tilted surfaces instead of assuming a
    // single top hit proves that the full support patch is flat.
    for (std::size_t y = 1; y + 1 < g.height; ++y) {
      for (std::size_t x = 1; x + 1 < g.width; ++x) {
        auto& cell = g.cells[y * g.width + x];
        const double dx = (g.at(x + 1, y).ground_z - g.at(x - 1, y).ground_z)
                        / (.4);
        const double dy = (g.at(x, y + 1).ground_z - g.at(x, y - 1).ground_z)
                        / (.4);
        if (!std::isfinite(dx) || !std::isfinite(dy)) {
          cell.traversal = core::Traversability::kBlocked;
          continue;
        }
        cell.normal = core::Vec3d(-dx, -dy, 1).normalized();
        cell.slope_rad = std::atan(std::hypot(dx, dy));
        if (cell.slope_rad > .15) {
          cell.traversal = core::Traversability::kBlocked;
        }
      }
    }
    terrain.volume = volumeTruth(
        g, truth.pose.position.z() - impl_->config.base_height_m);
    terrain.status = core::DataStatus::kValid;
#endif
    return terrain;
  }
}  // namespace pure::simulation
