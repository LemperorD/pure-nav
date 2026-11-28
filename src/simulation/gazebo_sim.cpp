#include "gazebo_sim.hpp"

#include <cmath>
#include <limits>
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
    // Analytical intersections with static collision boxes and horizontal
    // planes. Deliberately truth-assisted; no GPU or asynchronous sensor
    // transport.
    struct Ray {
      struct Shape {
        gz::math::Pose3d pose;
        gz::math::Vector3d half;
        bool plane;
      };
      std::vector<Shape> shapes;
      gz::math::Vector3d a, b;
      void SetPoints(gz::math::Vector3d x, gz::math::Vector3d y) {
        a = x;
        b = y;
      }
      void GetIntersection(double& distance, std::string& entity) {
        distance = (b - a).Length();
        entity.clear();
        for (const auto& s : shapes) {
          auto o = s.pose.Rot().RotateVectorReverse(a - s.pose.Pos());
          auto d = s.pose.Rot().RotateVectorReverse((b - a).Normalized());
          double lo = 0, hi = distance;
          if (s.plane) {
            if (std::abs(d.Z()) < 1e-12) {
              continue;
            }
            lo = -o.Z() / d.Z();
            if (lo < 0 || lo > hi) {
              continue;
            }
          } else {
            bool hit = true;
            for (int i = 0; i < 3; ++i) {
              if (std::abs(d[i]) < 1e-12) {
                if (std::abs(o[i]) > s.half[i]) {
                  hit = false;
                }
                continue;
              }
              double x = (-s.half[i] - o[i]) / d[i],
                     y = (s.half[i] - o[i]) / d[i];
              if (x > y) {
                std::swap(x, y);
              }
              lo = std::max(lo, x);
              hi = std::min(hi, y);
            }
            if (!hit || lo > hi) {
              continue;
            }
          }
          distance = lo;
          entity = "static_collision";
        }
      }
    };
    std::unique_ptr<Ray> ray;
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
    sdf::Root root;
    auto errors = root.Load(impl_->config.world.string());
    if (!errors.empty() || !root.WorldByIndex(0)) {
      throw std::runtime_error("invalid Gazebo Sim SDF");
    }
    const auto* world = root.WorldByIndex(0);
    if (!world->PhysicsByIndex(0)
        || std::abs(world->PhysicsByIndex(0)->MaxStepSize()
                    - impl_->config.step_size_s)
               > 1e-12) {
      throw std::invalid_argument(
          "SDF max_step_size must match simulation config");
    }
    impl_->ray = std::make_unique<Impl::Ray>();
    for (uint64_t i = 0; i < world->ModelCount(); ++i) {
      auto* m = world->ModelByIndex(i);
      if (!m->Static()) {
        continue;
      }
      for (uint64_t j = 0; j < m->LinkCount(); ++j) {
        auto* l = m->LinkByIndex(j);
        for (uint64_t k = 0; k < l->CollisionCount(); ++k) {
          auto* c = l->CollisionByIndex(k);
          auto* g = c->Geom();
          if (!g->BoxShape() && !g->PlaneShape()) {
            throw std::runtime_error(
                "truth rays support only static boxes/planes");
          }
          impl_->ray->shapes.push_back(
              {m->RawPose() * l->RawPose() * c->RawPose(),
               g->BoxShape() ? g->BoxShape()->Size() * .5
                             : gz::math::Vector3d::Zero,
               g->PlaneShape() != nullptr});
        }
      }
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
    const auto pose = impl_->pose;
    const auto origin = pose.Pos() + pose.Rot().RotateVector({0, 0, .35});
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
    g.resolution_m = .2;
    g.valid_until_ns = header.stamp_ns + 500000000;
    g.cells.resize(g.width * g.height);
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    const double ground = truth.pose.position.z() - .15;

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
          const double end = ground + .005;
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
    terrain.status = core::DataStatus::kValid;
#endif
    return terrain;
  }
}  // namespace pure::simulation
