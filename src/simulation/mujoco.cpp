#include "mujoco.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include "volume_truth.hpp"

#ifdef PURE_NAV_HAS_MUJOCO
#include <mujoco/mujoco.h>
#endif

namespace pure::simulation {
  namespace {
#ifdef PURE_NAV_HAS_MUJOCO
    /// @brief 射线 pnt + x*vec (x>=0) 命中最近几何，返回参数 x 或 -1。
    /// @note mj_ray 返回的是沿 vec 的参数距离；命中点为 pnt + x*vec。
    double castRay(const mjModel* m, const mjData* d, const double pnt[3],
                   const double vec[3], int bodyexclude) {
      int geomid = -1;
      const double x = mj_ray(m, d, pnt, vec, /*geomgroup=*/nullptr,
                              /*flg_static=*/1, bodyexclude, &geomid, nullptr);
      return x;
    }
#endif
  }  // namespace

  struct MujocoSim::Impl {
    explicit Impl(MujocoConfig c) : config(std::move(c)) {
    }
    MujocoConfig config;
    bool active{false}, initialized{false}, has_command{false};
    core::Vec3d linear{core::Vec3d::Zero()};
    core::Vec3d angular{core::Vec3d::Zero()};
    core::Vec3d lidar_local{0, 0, .35};
#ifdef PURE_NAV_HAS_MUJOCO
    mjModel* m{nullptr};
    mjData* d{nullptr};
    int chassis{-1};   //< 受控底盘 body id。
    int free_dof{-1};  //< 底盘自由关节在 qvel 中的首个自由度索引。
#endif
    ~Impl() {
#ifdef PURE_NAV_HAS_MUJOCO
      if (d) {
        mj_deleteData(d);
      }
      if (m) {
        mj_deleteModel(m);
      }
#endif
    }
  };

  bool mujocoAvailable() noexcept {
#ifdef PURE_NAV_HAS_MUJOCO
    return true;
#else
    return false;
#endif
  }

  MujocoSim::MujocoSim(MujocoConfig config)
      : impl_(std::make_unique<Impl>(std::move(config))) {
    validateConfig(impl_->config);
    if (impl_->config.render_sensors) {
      throw std::invalid_argument(
          "MuJoCo backend does not expose rendering sensors");
    }
  }

  MujocoSim::~MujocoSim() {
    stop();
  }

  void MujocoSim::init() {
    stop();
    impl_->initialized = false;
#ifdef PURE_NAV_HAS_MUJOCO
    if (impl_->d) {
      mj_deleteData(impl_->d);
      impl_->d = nullptr;
    }
    if (impl_->m) {
      mj_deleteModel(impl_->m);
      impl_->m = nullptr;
    }
    char error[1024] = {0};
    impl_->m = mj_loadXML(impl_->config.world.string().c_str(), nullptr, error,
                          sizeof(error));
    if (!impl_->m) {
      throw std::runtime_error(std::string("invalid MuJoCo MJCF: ")
                               + (error[0] ? error : "load failed"));
    }
    if (std::abs(impl_->m->opt.timestep - impl_->config.step_size_s) > 1e-12) {
      mj_deleteModel(impl_->m);
      impl_->m = nullptr;
      throw std::invalid_argument(
          "MJCF timestep must match simulation config");
    }
    impl_->chassis =
        mj_name2id(impl_->m, mjOBJ_BODY, impl_->config.model.c_str());
    if (impl_->chassis < 0) {
      mj_deleteModel(impl_->m);
      impl_->m = nullptr;
      throw std::runtime_error("MuJoCo body not found: " + impl_->config.model);
    }
    for (int j = 0; j < impl_->m->njnt; ++j) {
      if (impl_->m->jnt_bodyid[j] == impl_->chassis
          && impl_->m->jnt_type[j] == mjJNT_FREE) {
        impl_->free_dof = impl_->m->jnt_dofadr[j];
        break;
      }
    }
    if (impl_->free_dof < 0) {
      mj_deleteModel(impl_->m);
      impl_->m = nullptr;
      throw std::runtime_error("MuJoCo chassis body has no free joint");
    }
    const int site = mj_name2id(impl_->m, mjOBJ_SITE, "lidar");
    if (site >= 0) {
      impl_->lidar_local = {impl_->m->site_pos[site * 3],
                            impl_->m->site_pos[site * 3 + 1],
                            impl_->m->site_pos[site * 3 + 2]};
    }
    impl_->d = mj_makeData(impl_->m);
    mj_resetData(impl_->m, impl_->d);
    mj_forward(impl_->m, impl_->d);
    impl_->initialized = true;
#else
    throw std::runtime_error(
        "MuJoCo backend unavailable; install MuJoCo and configure with "
        "-DPURE_NAV_WITH_MUJOCO=ON");
#endif
  }

  double MujocoSim::getFreq() const noexcept {
    return 1.0 / impl_->config.step_size_s;
  }

  core::SimulationBackend MujocoSim::backend() const noexcept {
    return core::SimulationBackend::kMujoco;
  }

  void MujocoSim::start() {
    (void)state();
    impl_->active = true;
  }

  void MujocoSim::stop() noexcept {
    impl_->active = false;
    impl_->has_command = false;
    impl_->linear.setZero();
    impl_->angular.setZero();
  }

  bool MujocoSim::running() const noexcept {
    return impl_->active;
  }

  void MujocoSim::setVelocity(const core::Vec3d& linear,
                              const core::Vec3d& angular) {
    if (!linear.allFinite() || !angular.allFinite()) {
      throw std::invalid_argument("simulation velocity must be finite");
    }
    (void)state();
    impl_->linear = linear;
    impl_->angular = angular;
    impl_->has_command = true;
  }

  core::SimulationState MujocoSim::step() {
    if (!running()) {
      throw std::logic_error("simulation is not running");
    }
#ifdef PURE_NAV_HAS_MUJOCO
    if (impl_->has_command) {
      // 车体系速度旋转到世界系；自由关节 qvel 的两段均在世界系。
      const auto* quat = impl_->d->xquat + impl_->chassis * 4;
      const core::Quaterniond q(quat[0], quat[1], quat[2], quat[3]);
      const core::Vec3d wv = q * impl_->linear;
      const core::Vec3d ww = q * impl_->angular;
      for (int i = 0; i < 3; ++i) {
        impl_->d->qvel[impl_->free_dof + i] = wv[i];
        impl_->d->qvel[impl_->free_dof + 3 + i] = ww[i];
      }
    }
    mj_step(impl_->m, impl_->d);
#endif
    return state();
  }

  core::SimulationState MujocoSim::state() const {
    if (!impl_->initialized) {
      throw std::logic_error("simulation is not initialized");
    }
#ifdef PURE_NAV_HAS_MUJOCO
    core::SimulationState result;
    result.time_s = impl_->d->time;
    const auto* pos = impl_->d->xpos + impl_->chassis * 3;
    const auto* quat = impl_->d->xquat + impl_->chassis * 4;
    result.pose.position = {pos[0], pos[1], pos[2]};
    result.pose.orientation = core::Quaterniond(quat[0], quat[1], quat[2],
                                                quat[3]);
    result.linear_velocity = {impl_->d->qvel[impl_->free_dof],
                              impl_->d->qvel[impl_->free_dof + 1],
                              impl_->d->qvel[impl_->free_dof + 2]};
    result.angular_velocity = {impl_->d->qvel[impl_->free_dof + 3],
                               impl_->d->qvel[impl_->free_dof + 4],
                               impl_->d->qvel[impl_->free_dof + 5]};
    return result;
#else
    return {};
#endif
  }

  core::PointCloudMap MujocoSim::lidar(const core::DataHeader& header) const {
    [[maybe_unused]] const auto truth = state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation scan requires Map");
    }
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = true;
#ifdef PURE_NAV_HAS_MUJOCO
    const auto* pos = impl_->d->xpos + impl_->chassis * 3;
    const auto* quat = impl_->d->xquat + impl_->chassis * 4;
    const core::Quaterniond q(quat[0], quat[1], quat[2], quat[3]);
    const core::Vec3d base{pos[0], pos[1], pos[2]};
    const core::Vec3d origin = base + q * impl_->lidar_local;
    constexpr double range = 20.;
    const double pi = std::acos(-1.);
    for (int row = 0; row < 16; ++row) {
      const double elevation = (-30. + row * 3.) * pi / 180.;
      for (int col = 0; col < 360; ++col) {
        const double azimuth = col * pi / 180.;
        const core::Vec3d dir = q * core::Vec3d(
                                       std::cos(elevation) * std::cos(azimuth),
                                       std::cos(elevation) * std::sin(azimuth),
                                       std::sin(elevation));
        const core::Vec3d vec = dir * range;
        const double pnt[3] = {origin.x(), origin.y(), origin.z()};
        const double v[3] = {vec.x(), vec.y(), vec.z()};
        const double x = castRay(impl_->m, impl_->d, pnt, v, impl_->chassis);
        if (x < 0) {
          continue;
        }
        const double distance = x * range;
        if (distance < .4 || distance >= range) {
          continue;
        }
        const core::Vec3d point = origin + x * vec;
        core::LidarPoint p;
        p.position = {static_cast<float>(point.x()),
                      static_cast<float>(point.y()),
                      static_cast<float>(point.z())};
        p.intensity = 1;
        scan.points.push_back(p);
      }
    }
#endif
    return scan;
  }

  core::TerrainMap MujocoSim::terrainTruth(
      const core::DataHeader& header) const {
    const auto truth = state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation terrain requires Map");
    }
    core::TerrainMap terrain;
    auto& g = terrain.surface;
    g.header = header;
    g.resolution_m = .2;
    g.valid_until_ns = header.stamp_ns + 500000000;
#ifdef PURE_NAV_HAS_MUJOCO
    // 场地范围用整模型的轴对齐包围盒（stat.center ± stat.extent）确定；过界格
    // 保持未知并阻塞。底盘几何通过 bodyexclude 排除，不影响场地范围。
    const auto* center = impl_->m->stat.center;
    const auto* extent = impl_->m->stat.extent;
    double minx = center[0] - extent[0], maxx = center[0] + extent[0];
    double miny = center[1] - extent[1], maxy = center[1] + extent[1];
    double minz = center[2] - extent[2], maxz = center[2] + extent[2];
    if (!std::isfinite(minx) || !std::isfinite(maxx) || !std::isfinite(miny)
        || !std::isfinite(maxy) || !std::isfinite(minz)
        || !std::isfinite(maxz) || maxx <= minx || maxy <= miny
        || maxz <= minz) {
      minx = miny = -8;
      maxx = maxy = 8;
      minz = -2;
      maxz = 8;
    }
    g.origin = {std::floor(minx / .2) * .2, std::floor(miny / .2) * .2};
    g.width = static_cast<std::size_t>(std::ceil((maxx - g.origin.x) / .2));
    g.height = static_cast<std::size_t>(std::ceil((maxy - g.origin.y) / .2));
    if (!g.width || !g.height || g.width > 1024 || g.height > 1024) {
      throw std::runtime_error("static scene exceeds terrain sampling bounds");
    }
    g.cells.resize(g.width * g.height);
    const double ground =
        truth.pose.position.z() - impl_->config.base_height_m;
    const double top_z = maxz + 1.;
    const double length = maxz - minz + 2.;
    for (std::size_t y = 0; y < g.height; ++y) {
      for (std::size_t x = 0; x < g.width; ++x) {
        auto& cell = g.cells[y * g.width + x];
        const double wx = g.origin.x + (x + .5) * .2;
        const double wy = g.origin.y + (y + .5) * .2;
        const double pnt[3] = {wx, wy, top_z};
        const double vec[3] = {0, 0, -length};
        const double hit = castRay(impl_->m, impl_->d, pnt, vec, impl_->chassis);
        if (hit < 0) {
          continue;
        }
        const double z = top_z - hit * length;
        cell.observed_ns = header.stamp_ns;
        cell.ground_z = z;
        cell.normal = {0, 0, 1};
        cell.slope_rad = 0;
        cell.roughness_m = 0;
        cell.step_up_m = 0;
        cell.drop_down_m = 0;
        cell.clearance_m = std::numeric_limits<double>::infinity();
        cell.confidence = 1;
        cell.traversal_cost = 0;
        cell.support = core::GroundSupport::kSupported;
        const bool flat = std::abs(z - ground) <= .08;
        cell.type = flat ? core::TerrainType::kFlat
                         : core::TerrainType::kObstacle;
        cell.traversal = flat ? core::Traversability::kTraversable
                              : core::Traversability::kBlocked;
      }
    }
    for (std::size_t y = 1; y + 1 < g.height; ++y) {
      for (std::size_t x = 1; x + 1 < g.width; ++x) {
        auto& cell = g.cells[y * g.width + x];
        if (!std::isfinite(cell.ground_z)) {
          continue;
        }
        const double dx =
            (g.at(x + 1, y).ground_z - g.at(x - 1, y).ground_z) / .4;
        const double dy =
            (g.at(x, y + 1).ground_z - g.at(x, y - 1).ground_z) / .4;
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
    terrain.volume = volumeTruth(g, ground);
    terrain.status = core::DataStatus::kValid;
#endif
    return terrain;
  }
}  // namespace pure::simulation
