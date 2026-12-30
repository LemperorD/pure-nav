#include "gazebo_sim.hpp"

#include <cmath>
#include <limits>
#include <mutex>

#include "robot_control.hpp"
#include "rotor_control.hpp"
#include "scenario_control.hpp"
#include "scene_ray.hpp"
#include "simulation/common/mid360_scan_pattern.hpp"
#include "simulation/common/volume_truth.hpp"
#include "terrain_truth.hpp"
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/msgs/image.pb.h>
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
#include <sdf/Camera.hh>
#include <sdf/Collision.hh>
#include <sdf/Link.hh>
#include <sdf/Model.hh>
#include <sdf/ParserConfig.hh>
#include <sdf/Physics.hh>
#include <sdf/Plane.hh>
#include <sdf/Root.hh>
#include <sdf/Sensor.hh>
#include <sdf/World.hh>
#endif
namespace pure::simulation {
  struct GazeboSim::Impl {
    explicit Impl(GazeboSimConfig c) : config(std::move(c)) {
    }
    GazeboSimConfig config;
    bool active = false, initialized = false;
    double camera_horizontal_fov_rad{1.047};
    core::Pose3D lidar_imu_from_link;
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    std::unique_ptr<SceneRay> ray;
    std::shared_ptr<RobotControl> bridge;
    std::shared_ptr<ScenarioControl> scenario;
    std::shared_ptr<RotorControl> rotors;
    std::unique_ptr<gz::sim::Server> server;
    struct ScanInbox {
      std::mutex mutex;
      std::shared_ptr<const gz::msgs::LaserScan> latest;
      std::uint64_t sequence{0};
    };
    std::shared_ptr<ScanInbox> scan_inbox = std::make_shared<ScanInbox>();
    struct ImageInbox {
      std::mutex mutex;
      std::shared_ptr<const gz::msgs::Image> latest;
      std::uint64_t sequence{0};
    };
    std::shared_ptr<ImageInbox> image_inbox = std::make_shared<ImageInbox>();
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
    impl_->scenario.reset();
    impl_->rotors.reset();
    impl_->server.reset();
    impl_->scan_inbox = std::make_shared<Impl::ScanInbox>();
    impl_->image_inbox = std::make_shared<Impl::ImageInbox>();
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
    impl_->camera_horizontal_fov_rad = 1.047;
    bool found_camera = false;
    for (uint64_t link_index = 0;
         !found_camera && link_index < model->LinkCount(); ++link_index) {
      const auto* link = model->LinkByIndex(link_index);
      if (!link) {
        continue;
      }
      for (uint64_t sensor_index = 0; sensor_index < link->SensorCount();
           ++sensor_index) {
        const auto* sensor = link->SensorByIndex(sensor_index);
        if (sensor && sensor->Type() == sdf::SensorType::CAMERA
            && sensor->CameraSensor()) {
          impl_->camera_horizontal_fov_rad =
              sensor->CameraSensor()->HorizontalFov().Radian();
          found_camera = true;
          break;
        }
      }
    }
    if (!impl_->config.lidar_link.empty()) {
      if (const auto* lidar_link = model->LinkByName(
              impl_->config.lidar_link)) {
        for (uint64_t sensor_index = 0;
             sensor_index < lidar_link->SensorCount(); ++sensor_index) {
          const auto* sensor = lidar_link->SensorByIndex(sensor_index);
          if (!sensor) {
            continue;
          }
          if (sensor->Type() == sdf::SensorType::IMU
              || sensor->Name() == "front_mid360_imu") {
            const auto& pose = sensor->RawPose();
            impl_->lidar_imu_from_link.position = {
                pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z()};
            impl_->lidar_imu_from_link.orientation = core::Quaterniond(
                pose.Rot().W(), pose.Rot().X(), pose.Rot().Y(), pose.Rot().Z());
            break;
          }
        }
      }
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
            ++inbox->sequence;
          });
    }
    if (impl_->config.render_sensors) {
      if (!impl_->sensor_node) {
        impl_->sensor_node = std::make_unique<gz::transport::Node>();
      }
      // Imported worlds retain the standard scoped camera topic. Also accept
      // an explicit model topic for custom camera configurations.
      const auto topic = "/world/" + world->Name() + "/model/"
                       + impl_->config.model
                       + "/link/front_industrial_camera/sensor/"
                         "front_industrial_camera/image";
      auto receive =
          [inbox = impl_->image_inbox](const gz::msgs::Image& image) {
            if (image.data().size() > 32 * 1024 * 1024) {
              return;
            }
            auto message = std::make_shared<gz::msgs::Image>(image);
            std::lock_guard<std::mutex> lock(inbox->mutex);
            inbox->latest = std::move(message);
            ++inbox->sequence;
          };
      impl_->sensor_node->Subscribe<gz::msgs::Image>(topic, receive);
      impl_->sensor_node->Subscribe<gz::msgs::Image>(
          "/model/" + impl_->config.model + "/camera/image", receive);
    }
    cfg.SetUpdateRate(1e9);
    impl_->server = std::make_unique<gz::sim::Server>(cfg);
    impl_->bridge = std::make_shared<RobotControl>(impl_->config,
                                                   impl_->lidar_imu_from_link);
    if (!impl_->server->AddSystem(impl_->bridge).value_or(false)) {
      throw std::runtime_error("Gazebo Sim bridge initialization failed");
    }
    if (impl_->config.scenario.enabled) {
      impl_->scenario = std::make_shared<ScenarioControl>(
          impl_->config.scenario);
      auto system = std::static_pointer_cast<gz::sim::System>(
          impl_->scenario->systemHandle());
      if (!system || !impl_->server->AddSystem(system).value_or(false)) {
        throw std::runtime_error(
            "Gazebo Sim scenario control initialization failed");
      }
    }
    if (!impl_->config.rotors.empty()) {
      impl_->rotors = std::make_shared<RotorControl>(impl_->config.rotors);
      auto system = std::static_pointer_cast<gz::sim::System>(
          impl_->rotors->systemHandle());
      if (!impl_->server->AddSystem(system).value_or(false)) {
        throw std::runtime_error(
            "Gazebo Sim rotor control initialization failed");
      }
    }
    if (!impl_->server->Run(true, 1, false)) {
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
  void GazeboSim::setFourAxisGimbal(double big_yaw_rad, double roll_rad,
                                    double small_yaw_rad, double pitch_rad) {
    (void)state();
    if (!std::isfinite(big_yaw_rad) || !std::isfinite(roll_rad)
        || !std::isfinite(small_yaw_rad) || !std::isfinite(pitch_rad)) {
      throw std::invalid_argument("four-axis gimbal target must be finite");
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    impl_->bridge->gimbalFourAxis(big_yaw_rad, roll_rad, small_yaw_rad,
                                  pitch_rad);
#endif
  }
  void GazeboSim::setGimbalWorldYawHold(double world_yaw_rad, double pitch_rad,
                                        double max_joint_rate_rps) {
    (void)state();
    if (!std::isfinite(world_yaw_rad) || !std::isfinite(pitch_rad)
        || !std::isfinite(max_joint_rate_rps) || max_joint_rate_rps <= 0.0) {
      throw std::invalid_argument("world gimbal hold target must be finite");
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    impl_->bridge->gimbalWorldYawHold(world_yaw_rad, pitch_rad,
                                      max_joint_rate_rps);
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
  std::vector<core::ImuSample> GazeboSim::imuSamples(
      const std::string& sensor_key) const {
    (void)state();
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    return impl_->bridge->imuSamples(sensor_key);
#else
    (void)sensor_key;
    return {};
#endif
  }
  std::vector<ActorTruth> GazeboSim::actorTruth() const {
    (void)state();
    if (!impl_->scenario) {
      return {};
    }
    return impl_->scenario->truth();
  }
  std::vector<RotorFeedback> GazeboSim::rotorFeedback() const {
    (void)state();
    if (!impl_->rotors) {
      return {};
    }
    return impl_->rotors->feedback();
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
  core::PointCloudMap GazeboSim::lidar(const core::DataHeader& header,
                                       core::PointCloudMap* nonstatic_returns,
                                       LidarScanMeta* meta) const {
    (void)state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation scan requires Map");
    }
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = true;
    if (meta) {
      *meta = {};
    }
    if (nonstatic_returns) {
      nonstatic_returns->header = header;
      nonstatic_returns->end_ns = header.stamp_ns;
      nonstatic_returns->points.clear();
      nonstatic_returns->complete = false;
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    if (impl_->config.render_sensors && !impl_->config.lidar_link.empty()) {
      std::shared_ptr<const gz::msgs::LaserScan> message;
      std::uint64_t sequence = 0;
      {
        std::lock_guard<std::mutex> lock(impl_->scan_inbox->mutex);
        message = impl_->scan_inbox->latest;
        sequence = impl_->scan_inbox->sequence;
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
      if (time > state().time_s + .01 || state().time_s - time > .3) {
        return scan;
      }
      // Gazebo's message pose did not include the semantic model/link chain
      // for the imported MID360. Use the physical sensor's world pose at the
      // scan timestamp, including both chassis motion and the fixed mount.
      const auto sensor = impl_->bridge->sensorPoseAt(time);
      if (!sensor) {
        return scan;
      }
      if (meta) {
        meta->from_gpu = true;
        meta->source_time_s = time;
        meta->source_sequence = sequence;
      }
      if (impl_->config.lidar_scan_pattern == "non_repetitive") {
        Mid360ScanConfig pattern_cfg;
        pattern_cfg.samples_per_frame = 20000;
        return projectLidarScanNonRepetitive(m, *sensor, header, time,
                                             pattern_cfg);
      }
      return projectLidarScan(m, *sensor, header);
    }
    const auto sensor = impl_->bridge->sensorPose();
    // The CPU ray backend contains static SDF geometry only (see SceneRay);
    // every hit here is an environment return, not a moving target.
    if (nonstatic_returns) {
      nonstatic_returns->complete = true;
    }
    const auto& q = sensor.orientation;
    const auto& p = sensor.position;
    const gz::math::Pose3d pose({p.x(), p.y(), p.z()},
                                {q.w(), q.x(), q.y(), q.z()});
    const auto origin = pose.Pos();
    if (impl_->config.lidar_scan_pattern == "non_repetitive") {
      constexpr double min_range = 0.1;
      constexpr double max_range = 40.0;
      Mid360ScanConfig cpu_cfg;
      cpu_cfg.samples_per_frame = 5760;
      const double frame_time_s = state().time_s;
      scan.points.reserve(cpu_cfg.samples_per_frame);
      for (std::size_t i = 0; i < cpu_cfg.samples_per_frame; ++i) {
        const Mid360Ray ray = sampleMid360Ray(frame_time_s, i, cpu_cfg);
        const core::Vec3d local_dir = mid360RayDirection(ray);
        const auto direction = pose.Rot().RotateVector(
            gz::math::Vector3d(local_dir.x(), local_dir.y(), local_dir.z()));
        impl_->ray->SetPoints(origin, origin + max_range * direction);
        double distance = max_range;
        std::string entity;
        impl_->ray->GetIntersection(distance, entity);
        if (entity.empty() || distance < min_range || distance >= max_range
            || entity.find(impl_->config.model + "::") == 0) {
          continue;
        }
        const auto point = origin + distance * direction;
        core::LidarPoint pt;
        pt.position = {static_cast<float>(point.X()),
                       static_cast<float>(point.Y()),
                       static_cast<float>(point.Z())};
        pt.intensity = 1.f;
        pt.offset_ns = ray.offset_ns;
        scan.points.push_back(pt);
      }
      return scan;
    }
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

  std::optional<core::LidarScan> GazeboSim::rawScan(
      const core::DataHeader& header, LidarScanMeta* meta) const {
    (void)state();
    if (meta) {
      *meta = {};
    }
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    core::PointCloudMap scan;
    scan.header = header;
    scan.header.frame = core::Frame::kLidar;
    scan.end_ns = header.stamp_ns;
    scan.complete = false;
    if (impl_->config.render_sensors && !impl_->config.lidar_link.empty()) {
      std::shared_ptr<const gz::msgs::LaserScan> message;
      std::uint64_t sequence = 0;
      {
        std::lock_guard<std::mutex> lock(impl_->scan_inbox->mutex);
        message = impl_->scan_inbox->latest;
        sequence = impl_->scan_inbox->sequence;
      }
      if (!message) {
        return std::nullopt;
      }
      const auto& m = *message;
      const double time = m.header().stamp().sec()
                        + m.header().stamp().nsec() * 1e-9;
      if (time > state().time_s + .01 || state().time_s - time > .3) {
        return std::nullopt;
      }
      if (impl_->config.lidar_scan_pattern == "non_repetitive") {
        Mid360ScanConfig pattern_cfg;
        pattern_cfg.samples_per_frame = 20000;
        scan = extractRawLidarScanNonRepetitive(m, header, time, pattern_cfg);
        if (!scan.complete) {
          return std::nullopt;
        }
      } else {
        const auto count = static_cast<std::uint64_t>(m.count())
                         * m.vertical_count();
        if (count == 0 || count > 1000000
            || count != static_cast<std::uint64_t>(m.ranges_size())
            || !std::isfinite(m.angle_min()) || !std::isfinite(m.angle_step())
            || !std::isfinite(m.vertical_angle_min())
            || !std::isfinite(m.vertical_angle_step())
            || !std::isfinite(m.range_min()) || !std::isfinite(m.range_max())
            || m.range_min() < 0 || m.range_max() <= m.range_min()) {
          return std::nullopt;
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
            core::LidarPoint point;
            point.position = {static_cast<float>(range * std::cos(elevation)
                                                 * std::cos(angle)),
                              static_cast<float>(range * std::cos(elevation)
                                                 * std::sin(angle)),
                              static_cast<float>(range * std::sin(elevation))};
            point.intensity = index < static_cast<uint32_t>(
                                  m.intensities_size())
                                ? static_cast<float>(m.intensities(index))
                                : 1.f;
            point.offset_ns = 0;
            scan.points.push_back(point);
          }
        }
        scan.complete = true;
      }
      if (meta) {
        meta->from_gpu = true;
        meta->source_time_s = time;
        meta->source_sequence = sequence;
        meta->instantaneous_scan = true;
        meta->subscan_time_bias_s = 0.0;
        meta->local_frame = true;
      }
      return scan;
    }

    // CPU 回退：只把射线求交距离与雷达局部方向相乘后输出，不将世界位姿或
    // 世界系点坐标写入扫描。
    const auto sensor = impl_->bridge->sensorPose();
    const auto& q = sensor.orientation;
    const auto& p = sensor.position;
    const gz::math::Pose3d pose({p.x(), p.y(), p.z()},
                                {q.w(), q.x(), q.y(), q.z()});
    const auto origin = pose.Pos();
    constexpr double pi = 3.14159265358979323846;
    constexpr double min_range = 0.1;
    constexpr double max_range = 40.0;
    if (impl_->config.lidar_scan_pattern == "non_repetitive") {
      Mid360ScanConfig raw_cfg;
      raw_cfg.samples_per_frame = 10000;
      const double frame_time_s = state().time_s;
      scan.points.reserve(raw_cfg.samples_per_frame);
      for (std::size_t i = 0; i < raw_cfg.samples_per_frame; ++i) {
        const Mid360Ray ray = sampleMid360Ray(frame_time_s, i, raw_cfg);
        const core::Vec3d local_dir = mid360RayDirection(ray);
        const gz::math::Vector3d local_direction(local_dir.x(), local_dir.y(),
                                                 local_dir.z());
        const auto world_direction = pose.Rot().RotateVector(local_direction);
        impl_->ray->SetPoints(origin, origin + max_range * world_direction);
        double distance = max_range;
        std::string entity;
        impl_->ray->GetIntersection(distance, entity);
        if (entity.empty() || distance < min_range || distance >= max_range
            || entity.find(impl_->config.model + "::") == 0) {
          continue;
        }
        core::LidarPoint point;
        point.position = {static_cast<float>(distance * local_direction.X()),
                          static_cast<float>(distance * local_direction.Y()),
                          static_cast<float>(distance * local_direction.Z())};
        point.intensity = 1.f;
        point.offset_ns = 0;
        scan.points.push_back(point);
      }
      scan.complete = true;
      if (meta) {
        meta->from_gpu = false;
        meta->source_time_s = state().time_s;
        meta->source_sequence = 0;
        meta->instantaneous_scan = true;
        meta->subscan_time_bias_s = 0.0;
        meta->local_frame = true;
      }
      return scan;
    }
    constexpr int rows = 32;
    constexpr int cols = 360;
    const double min_elevation = -0.12217304764;
    const double max_elevation = 0.90757121104;
    scan.points.reserve(static_cast<std::size_t>(rows)
                        * static_cast<std::size_t>(cols));
    for (int row = 0; row < rows; ++row) {
      const double elevation =
          min_elevation + (max_elevation - min_elevation) * row / (rows - 1);
      for (int col = 0; col < cols; ++col) {
        const double angle = col * 2.0 * pi / cols;
        const gz::math::Vector3d local_direction(
            std::cos(elevation) * std::cos(angle),
            std::cos(elevation) * std::sin(angle), std::sin(elevation));
        const auto world_direction = pose.Rot().RotateVector(local_direction);
        impl_->ray->SetPoints(origin, origin + max_range * world_direction);
        double distance = max_range;
        std::string entity;
        impl_->ray->GetIntersection(distance, entity);
        if (entity.empty() || distance < min_range || distance >= max_range
            || entity.find(impl_->config.model + "::") == 0) {
          continue;
        }
        core::LidarPoint point;
        point.position = {static_cast<float>(distance * local_direction.X()),
                          static_cast<float>(distance * local_direction.Y()),
                          static_cast<float>(distance * local_direction.Z())};
        point.intensity = 1.f;
        point.offset_ns = 0;
        scan.points.push_back(point);
      }
    }
    scan.complete = true;
    if (meta) {
      meta->from_gpu = false;
      meta->source_time_s = state().time_s;
      meta->source_sequence = 0;
      meta->instantaneous_scan = true;
      meta->subscan_time_bias_s = 0.0;
      meta->local_frame = true;
    }
    return scan;
#else
    (void)header;
    return std::nullopt;
#endif
  }

  bool GazeboSim::rendersSensors() const noexcept {
    return impl_->config.render_sensors;
  }
  const GazeboSimConfig& GazeboSim::config() const noexcept {
    return impl_->config;
  }
  double GazeboSim::cameraHorizontalFovRad() const noexcept {
    return impl_->camera_horizontal_fov_rad;
  }
  std::optional<core::Image> GazeboSim::camera(
      const core::DataHeader& header) const {
#ifdef PURE_NAV_HAS_GAZEBO_SIM
    if (!impl_->initialized || !impl_->config.render_sensors) {
      return {};
    }
    std::lock_guard<std::mutex> lock(impl_->image_inbox->mutex);
    const auto& source = impl_->image_inbox->latest;
    if (!source) {
      return {};
    }
    const double time = source->header().stamp().sec()
                      + source->header().stamp().nsec() * 1e-9;
    const double age = state().time_s - time;
    if (age < -1e-6 || age > .3 || source->width() == 0 || source->height() == 0
        || source->width() > 8192 || source->height() > 8192
        || source->step() < source->width() * 3
        || source->data().size()
               != std::size_t(source->step()) * source->height()
        || source->pixel_format_type() != gz::msgs::PixelFormatType::RGB_INT8) {
      return {};
    }
    core::Image result;
    result.header = header;
    result.header.frame = core::Frame::kCamera;
    result.header.sequence = impl_->image_inbox->sequence;
    result.header.stamp_ns -= static_cast<core::Timestamp>(std::max(0., age)
                                                           * 1e9);
    result.width = source->width();
    result.height = source->height();
    result.stride_bytes = source->step();
    result.format = core::PixelFormat::kRgb8;
    result.pixels.assign(source->data().begin(), source->data().end());
    return result;
#else
    return {};
#endif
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
    g = sampleTerrainTruth(
        *impl_->ray, header,
        truth.pose.position.z() - impl_->config.base_height_m);
    terrain.volume = volumeTruth(
        g, truth.pose.position.z() - impl_->config.base_height_m);
    terrain.status = core::DataStatus::kValid;
#endif
    return terrain;
  }
}  // namespace pure::simulation
