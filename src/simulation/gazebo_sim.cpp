#include "gazebo_sim.hpp"

#include <cmath>
#include <limits>
#include <mutex>

#include "robot_control.hpp"
#include "scene_ray.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/msgs/laserscan.pb.h>

#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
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
    bool active = false, initialized = false;
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    std::unique_ptr<SceneRay> ray;
    std::shared_ptr<RobotControl> bridge;
    std::unique_ptr<gz::sim::Server> server;
    struct ScanInbox {
      std::mutex mutex;
      std::shared_ptr<const gz::msgs::LaserScan> latest;
    };
    std::shared_ptr<ScanInbox> scan_inbox = std::make_shared<ScanInbox>();
    std::unique_ptr<gz::transport::Node> sensor_node;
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
    impl_->sensor_node.reset();
    impl_->server.reset();
    impl_->scan_inbox = std::make_shared<Impl::ScanInbox>();
    gz::sim::addResourcePaths(
        {PURE_NAV_GUGANAV_MODELS, PURE_NAV_SIM_RESOURCES});
    sdf::ParserConfig parser;
    parser.AddURIPath("model://", PURE_NAV_GUGANAV_MODELS);
    parser.AddURIPath("model://", PURE_NAV_SIM_RESOURCES);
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
    if (!model || !model->LinkByName(impl_->config.chassis_link)
        || (!impl_->config.lidar_link.empty()
            && !model->LinkByName(impl_->config.lidar_link))) {
      throw std::runtime_error("simulation model or lidar link not found");
    }
    gz::sim::ServerConfig cfg;
    // Keep sensors in the model even for CPU-only runs. Rendering is optional
    // and controlled explicitly, so CI does not silently create an OpenGL GPU.
    auto runtime_sdf = root.ToElement();
    if (!impl_->config.render_sensors) {
      const auto runtime_world = runtime_sdf->GetElement("world");
      std::vector<sdf::ElementPtr> rendering;
      for (auto plugin = runtime_world->GetElement("plugin"); plugin;
           plugin = plugin->GetNextElement("plugin")) {
        if (plugin->Get<std::string>("name") == "gz::sim::systems::Sensors") {
          rendering.push_back(plugin);
        }
      }
      for (const auto& plugin : rendering) {
        runtime_world->RemoveChild(plugin);
      }
    }
    cfg.SetSdfString(runtime_sdf->ToString(""));
    cfg.SetHeadlessRendering(impl_->config.render_sensors);
    if (impl_->config.render_sensors && !impl_->config.lidar_link.empty()) {
      impl_->sensor_node = std::make_unique<gz::transport::Node>();
      impl_->sensor_node->Subscribe<gz::msgs::LaserScan>(
          "/model/" + impl_->config.model + "/mid360/scan",
          [inbox = impl_->scan_inbox](const gz::msgs::LaserScan& scan) {
            auto message = std::make_shared<gz::msgs::LaserScan>(scan);
            std::lock_guard<std::mutex> lock(inbox->mutex);
            inbox->latest = std::move(message);
          });
    }
    cfg.SetUpdateRate(1e9);
    impl_->server = std::make_unique<gz::sim::Server>(cfg);
    impl_->bridge = std::make_shared<RobotControl>(impl_->config);
    if (!impl_->server->AddSystem(impl_->bridge).value_or(false)
        || !impl_->server->Run(true, 1, false)) {
      throw std::runtime_error("Gazebo Sim initialization failed");
    }
    if (!impl_->bridge->ready()) {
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
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    if (impl_->bridge) {
      impl_->bridge->velocity(core::Vec3d::Zero(), core::Vec3d::Zero());
    }
#endif
  }
  bool GazeboSim::running() const noexcept {
    return impl_->active;
  }
  void GazeboSim::setVelocity(const core::Vec3d& v, const core::Vec3d& w) {
    (void)state();
    if (!v.allFinite() || !w.allFinite()) {
      throw std::invalid_argument("velocity must be finite");
    }
    if (std::abs(v.z()) > 1e-9 || std::abs(w.x()) > 1e-9
        || std::abs(w.y()) > 1e-9) {
      throw std::invalid_argument(
          "chassis control accepts vx, vy and yaw rate only");
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    impl_->bridge->velocity(v, w);
#endif
  }
  void GazeboSim::setGimbal(double yaw_rad, double pitch_rad) {
    (void)state();
    if (!std::isfinite(yaw_rad) || !std::isfinite(pitch_rad)) {
      throw std::invalid_argument("gimbal target must be finite");
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    impl_->bridge->gimbal(yaw_rad, pitch_rad);
#endif
  }
  RobotControlState GazeboSim::controlState() const {
    (void)state();
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    return impl_->bridge->feedback();
#else
    return {};
#endif
  }
  core::SimulationState GazeboSim::state() const {
    if (!impl_->initialized) {
      throw std::logic_error("simulation is not initialized");
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    return impl_->bridge->truth();
#else
    return {};
#endif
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
    if (impl_->config.render_sensors && !impl_->config.lidar_link.empty()) {
      std::shared_ptr<const gz::msgs::LaserScan> message;
      {
        std::lock_guard<std::mutex> lock(impl_->scan_inbox->mutex);
        message = impl_->scan_inbox->latest;
      }
      // Rendering callbacks are asynchronous. Never replace a missing or stale
      // GPU scan with synthetic rays while claiming to use the real MID360.
      scan.complete = false;
      if (!message) {
        return scan;
      }
      const auto& m = *message;
      const double time = m.header().stamp().sec()
                        + m.header().stamp().nsec() * 1e-9;
      const auto count = static_cast<std::uint64_t>(m.count())
                       * m.vertical_count();
      if (count == 0 || count > 1000000
          || count != static_cast<std::uint64_t>(m.ranges_size())
          || time > state().time_s + .01 || state().time_s - time > .3) {
        return scan;
      }
      if (!std::isfinite(m.angle_min()) || !std::isfinite(m.angle_step())
          || !std::isfinite(m.vertical_angle_min())
          || !std::isfinite(m.vertical_angle_step())
          || !std::isfinite(m.range_min()) || !std::isfinite(m.range_max())
          || m.range_min() < 0 || m.range_max() <= m.range_min()) {
        return scan;
      }
      const auto& world = m.world_pose();
      const core::Quaterniond rotation(
          world.orientation().w(), world.orientation().x(),
          world.orientation().y(), world.orientation().z());
      const core::Vec3d origin(world.position().x(), world.position().y(),
                               world.position().z());
      if (!rotation.coeffs().allFinite() || std::abs(rotation.norm() - 1) > 1e-4
          || !origin.allFinite()) {
        return scan;
      }
      scan.points.reserve(count);
      for (uint32_t row = 0; row < m.vertical_count(); ++row) {
        const double elevation = m.vertical_angle_min()
                               + row * m.vertical_angle_step();
        for (uint32_t col = 0; col < m.count(); ++col) {
          const auto index = row * m.count() + col;
          const double range = m.ranges(index);
          if (!std::isfinite(range) || range < m.range_min()
              || range >= m.range_max()) {
            continue;
          }
          const double angle = m.angle_min() + col * m.angle_step();
          const core::Vec3d point =
              origin
              + rotation
                    * core::Vec3d(range * std::cos(elevation) * std::cos(angle),
                                  range * std::cos(elevation) * std::sin(angle),
                                  range * std::sin(elevation));
          core::LidarPoint p;
          p.position = point.cast<float>();
          p.intensity = index < static_cast<uint32_t>(m.intensities_size())
                          ? static_cast<float>(m.intensities(index))
                          : 1.f;
          scan.points.push_back(p);
        }
      }
      scan.complete = true;
      return scan;
    }
    const auto sensor = impl_->bridge->sensorPose();
    const auto& q = sensor.orientation;
    const auto& p = sensor.position;
    const gz::math::Pose3d pose({p.x(), p.y(), p.z()},
                                {q.w(), q.x(), q.y(), q.z()});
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
