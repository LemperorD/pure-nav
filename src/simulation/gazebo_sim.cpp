#include "gazebo_sim.hpp"

#include <cmath>
#include <limits>

#include "scene_ray.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <sdf/Box.hh>
#include <sdf/Collision.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/Physics.hh>
#include <sdf/Plane.hh>
#include <sdf/Root.hh>
#include <sdf/World.hh>
#endif
namespace pure::simulation {
  struct GazeboSim::Impl {
    explicit Impl(GazeboSimConfig c) : config(std::move(c)) {
    }
    GazeboSimConfig config;
    bool active = false, initialized = false, commanded = false;
    core::SimulationState truth;
    core::Vec3d linear = core::Vec3d::Zero(), angular = core::Vec3d::Zero();
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    std::unique_ptr<SceneRay> ray;
    gz::math::Pose3d sensor_pose;
    gz::math::Pose3d pose;
    gz::sim::Entity entity = gz::sim::kNullEntity;
    struct Bridge : gz::sim::System,
                    gz::sim::ISystemPreUpdate,
                    gz::sim::ISystemPostUpdate {
      Impl* p;
      explicit Bridge(Impl* x) : p(x) {
      }
      void PreUpdate(const gz::sim::UpdateInfo&,
                     gz::sim::EntityComponentManager& ecm) override {
        if (p->entity == gz::sim::kNullEntity) {
          p->entity = ecm.EntityByComponents(
              gz::sim::components::Model(),
              gz::sim::components::Name(p->config.model));
        }
        if (p->entity == gz::sim::kNullEntity) {
          return;
        }
        gz::sim::Model model(p->entity);
        gz::sim::Link link(model.CanonicalLink(ecm));
        link.EnableVelocityChecks(ecm);
        if (p->commanded) {
          link.SetLinearVelocity(
              ecm,
              gz::math::Vector3d(p->linear.x(), p->linear.y(), p->linear.z()));
          link.SetAngularVelocity(
              ecm, gz::math::Vector3d(p->angular.x(), p->angular.y(),
                                      p->angular.z()));
        }
      }
      void PostUpdate(const gz::sim::UpdateInfo& info,
                      const gz::sim::EntityComponentManager& ecm) override {
        if (p->entity == gz::sim::kNullEntity) {
          return;
        }
        p->pose = gz::sim::worldPose(p->entity, ecm);
        auto& t = p->truth;
        p->sensor_pose = p->pose * gz::math::Pose3d(0, 0, .35, 0, 0, 0);
        if (!p->config.lidar_link.empty()) {
          const auto sensor = gz::sim::Model(p->entity).LinkByName(
              ecm, p->config.lidar_link);
          if (sensor != gz::sim::kNullEntity) {
            p->sensor_pose = gz::sim::worldPose(sensor, ecm);
          }
        }
        const auto& q = p->pose.Rot();
        const auto& pos = p->pose.Pos();
        t.time_s = std::chrono::duration<double>(info.simTime).count();
        t.pose.position = {pos.X(), pos.Y(), pos.Z()};
        t.pose.orientation = core::Quaterniond(q.W(), q.X(), q.Y(), q.Z());
        gz::sim::Link link(gz::sim::Model(p->entity).CanonicalLink(ecm));
        if (auto v = link.WorldLinearVelocity(ecm)) {
          t.linear_velocity = {v->X(), v->Y(), v->Z()};
        }
        if (auto v = link.WorldAngularVelocity(ecm)) {
          t.angular_velocity = {v->X(), v->Y(), v->Z()};
        }
      }
    };
    std::shared_ptr<Bridge> bridge;
    std::unique_ptr<gz::sim::Server> server;
#endif
  };
  bool gazeboSimAvailable() noexcept {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    return true;
#else
    return false;
#endif
  }
  GazeboSim::GazeboSim(GazeboSimConfig c)
      : impl_(std::make_unique<Impl>(std::move(c))) {
    validateConfig(impl_->config);
  }
  GazeboSim::~GazeboSim() {
    stop();
  }
  void GazeboSim::init() {
    stop();
    impl_->initialized = false;
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    impl_->server.reset();
    impl_->entity = gz::sim::kNullEntity;
    gz::sim::addResourcePaths({PURE_NAV_GUGANAV_MODELS});
    sdf::ParserConfig parser;
    parser.AddURIPath("model://", PURE_NAV_GUGANAV_MODELS);
    parser.SetStoreResolvedURIs(true);
    sdf::Root root;
    auto errors = root.Load(impl_->config.world.string(), parser);
    if (!errors.empty() || !root.WorldByIndex(0)) {
      throw std::runtime_error(
          "invalid Gazebo Sim SDF: "
          + (errors.empty() ? "no world" : errors.front().Message()));
    }
    const auto* world = root.WorldByIndex(0);
    if (!world->PhysicsByIndex(0)
        || std::abs(world->PhysicsByIndex(0)->MaxStepSize()
                    - impl_->config.step_size_s)
               > 1e-12) {
      throw std::invalid_argument(
          "SDF max_step_size must match simulation config");
    }
    impl_->ray = std::make_unique<SceneRay>(*world);
    const auto* model = world->ModelByName(impl_->config.model);
    if (!model
        || (!impl_->config.lidar_link.empty()
            && !model->LinkByName(impl_->config.lidar_link))) {
      throw std::runtime_error("simulation model or lidar link not found");
    }
    gz::sim::ServerConfig cfg;
    cfg.SetSdfFile(impl_->config.world.string());
    cfg.SetUpdateRate(1e9);
    impl_->server = std::make_unique<gz::sim::Server>(cfg);
    impl_->bridge = std::make_shared<Impl::Bridge>(impl_.get());
    if (!impl_->server->AddSystem(impl_->bridge).value_or(false)
        || !impl_->server->Run(true, 1, false)) {
      throw std::runtime_error("Gazebo Sim initialization failed");
    }
    if (impl_->entity == gz::sim::kNullEntity) {
      throw std::runtime_error("simulation model not found");
    }
    impl_->initialized = true;
#else
    throw std::runtime_error(
        "Gazebo Sim unavailable; configure PURE_NAV_WITH_GAZEBO_SIM=ON "
        "(libgz-sim8-dev)");
#endif
  }
  double GazeboSim::getFreq() const noexcept {
    return 1. / impl_->config.step_size_s;
  }
  core::SimulationBackend GazeboSim::backend() const noexcept {
    return core::SimulationBackend::kGazeboSim;
  }
  void GazeboSim::start() {
    (void)state();
    impl_->active = true;
  }
  void GazeboSim::stop() noexcept {
    impl_->active = false;
    impl_->commanded = false;
    impl_->linear.setZero();
    impl_->angular.setZero();
  }
  bool GazeboSim::running() const noexcept {
    return impl_->active;
  }
  void GazeboSim::setVelocity(const core::Vec3d& v, const core::Vec3d& w) {
    (void)state();
    if (!v.allFinite() || !w.allFinite()) {
      throw std::invalid_argument("velocity must be finite");
    }
    impl_->linear = v;
    impl_->angular = w;
    impl_->commanded = true;
  }
  core::SimulationState GazeboSim::state() const {
    if (!impl_->initialized) {
      throw std::logic_error("simulation is not initialized");
    }
    return impl_->truth;
  }
  core::SimulationState GazeboSim::step() {
    if (!running()) {
      throw std::logic_error("simulation is not running");
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    if (!impl_->server->Run(true, 1, false)) {
      throw std::runtime_error("Gazebo Sim step failed");
    }
#endif
    return state();
  }
  core::PointCloudMap GazeboSim::lidar(const core::DataHeader& header) const {
    (void)state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation scan requires Map");
    }
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = true;
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    const auto pose = impl_->sensor_pose;
    const auto origin = pose.Pos();
    constexpr double range = 20.;
    const double pi = std::acos(-1.);
    for (int row = 0; row < 16; ++row) {
      const double elevation = (-30. + row * 3.) * pi / 180.;
      for (int col = 0; col < 360; ++col) {
        const double angle = col * pi / 180.;
        const auto direction = pose.Rot().RotateVector(gz::math::Vector3d(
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

  core::TerrainMap GazeboSim::terrainTruth(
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
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    // Derive coverage from physical collision bounds, including positive-origin
    // RMUC fields. Imported navigation maps are never consulted.
    const auto minimum = impl_->ray->minimum();
    const auto maximum = impl_->ray->maximum();
    g.origin = {std::floor(minimum.X() / .2) * .2,
                std::floor(minimum.Y() / .2) * .2};
    g.width = static_cast<std::size_t>(
        std::ceil((maximum.X() - g.origin.x) / .2));
    g.height = static_cast<std::size_t>(
        std::ceil((maximum.Y() - g.origin.y) / .2));
    if (g.width == 0 || g.height == 0 || g.width > 1024 || g.height > 1024) {
      throw std::runtime_error("static scene exceeds terrain sampling bounds");
    }
#endif
    g.resolution_m = .2;
    g.valid_until_ns = header.stamp_ns + 500000000;
    g.cells.resize(g.width * g.height);
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    const double ground = truth.pose.position.z() - impl_->config.base_height_m;
    const double ray_top = maximum.Z() + 1;
    const double ray_bottom = minimum.Z() - 1;

    for (std::size_t y = 0; y < g.height; ++y) {
      for (std::size_t x = 0; x < g.width; ++x) {
        const double wx = g.origin.x + (x + .5) * g.resolution_m;
        const double wy = g.origin.y + (y + .5) * g.resolution_m;
        auto& cell = g.cells[y * g.width + x];
        impl_->ray->SetPoints({wx, wy, ray_top}, {wx, wy, ray_bottom});
        double distance = ray_top - ray_bottom;
        std::string entity;
        impl_->ray->GetIntersection(distance, entity);
        const double top = ray_top - distance;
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
    // Estimate slope only across continuous support surfaces. Differencing a
    // floor against the top of an adjacent wall invents a slope on the floor
    // and blocks the original spawn points before footprint checking runs.
    for (std::size_t y = 1; y + 1 < g.height; ++y) {
      for (std::size_t x = 1; x + 1 < g.width; ++x) {
        auto& cell = g.cells[y * g.width + x];
        if (cell.traversal != core::Traversability::kTraversable) {
          continue;
        }
        auto derivative = [&](const auto& before, const auto& after) {
          const bool a = std::isfinite(before.ground_z)
                      && std::abs(before.ground_z - cell.ground_z) <= .08;
          const bool b = std::isfinite(after.ground_z)
                      && std::abs(after.ground_z - cell.ground_z) <= .08;
          if (a && b) {
            return (after.ground_z - before.ground_z) / (.4);
          }
          if (a) {
            return (cell.ground_z - before.ground_z) / (.2);
          }
          return b ? (after.ground_z - cell.ground_z) / (.2) : 0.;
        };
        const double dx = derivative(g.at(x - 1, y), g.at(x + 1, y));
        const double dy = derivative(g.at(x, y - 1), g.at(x, y + 1));
        cell.normal = core::Vec3d(-dx, -dy, 1).normalized();
        cell.slope_rad = std::atan(std::hypot(dx, dy));
        if (cell.slope_rad > .15) {
          cell.traversal = core::Traversability::kBlocked;
        }
      }
    }
    terrain.status = core::DataStatus::kValid;
#endif
    return terrain;
  }
}  // namespace pure::simulation
