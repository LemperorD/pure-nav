#include "mujoco.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "simulation/common/mid360_scan_pattern.hpp"
#include "simulation/common/volume_truth.hpp"

#ifdef PURE_NAV_HAS_MUJOCO
#include <mujoco/mujoco.h>
#endif

namespace pure::simulation {
  namespace {
#ifdef PURE_NAV_HAS_MUJOCO
    /// @brief 射线 pnt + x*vec (x>=0) 命中最近几何，返回参数 x 或 -1。
    /// @note mj_ray 返回的是沿 vec 的参数距离；命中点为 pnt + x*vec。
    double castRay(const mjModel* m, const mjData* d, const double pnt[3],
                   const double vec[3], int bodyexclude,
                   double* normal = nullptr, int* hit_geom = nullptr) {
      int geomid = -1;
      const double x = mj_ray(m, d, pnt, vec, /*geomgroup=*/nullptr,
                              /*flg_static=*/1, bodyexclude, &geomid, normal);
      if (hit_geom) {
        *hit_geom = geomid;
      }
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

    // 复用 mj_multiRay 批量射线缓存，避免每帧重复分配内存。
    mutable std::vector<mjtNum> ray_vecs;
    mutable std::vector<mjtNum> ray_dist;
    mutable std::vector<int> ray_geom;
    mutable std::vector<std::uint64_t> ray_offsets;

    // 静态赛场地形真值缓存：静态网格在 init() 之后不变，首次并行采样后复用。
    struct TerrainSample {
      bool hit{false};
      double z{0.0};
      core::Vec3d normal{core::Vec3d::Zero()};
      double slope_rad{0.0};
    };
    mutable std::mutex terrain_mutex;
    mutable bool terrain_samples_ready{false};
    mutable double terrain_origin_x{0.0};
    mutable double terrain_origin_y{0.0};
    mutable std::size_t terrain_width{0};
    mutable std::size_t terrain_height{0};
    mutable std::vector<TerrainSample> terrain_samples;
    mutable bool terrain_map_ready{false};
    mutable double cached_ground_z{std::numeric_limits<double>::quiet_NaN()};
    mutable core::TerrainMap cached_terrain;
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
    {
      std::lock_guard<std::mutex> lock(impl_->terrain_mutex);
      impl_->terrain_samples_ready = false;
      impl_->terrain_map_ready = false;
      impl_->terrain_samples.clear();
      impl_->cached_ground_z = std::numeric_limits<double>::quiet_NaN();
    }
    if (impl_->d) {
      mj_deleteData(impl_->d);
      impl_->d = nullptr;
    }
    if (impl_->m) {
      mj_deleteModel(impl_->m);
      impl_->m = nullptr;
    }
#ifdef PURE_NAV_STL_PLUGIN
    // MuJoCo 3.6 的 wheel 单独提供 STL 解码器，多个仿真实例共享一次注册。
    static std::once_flag stl_decoder;
    std::call_once(stl_decoder,
                   [] { mj_loadPluginLibrary(PURE_NAV_STL_PLUGIN); });
#endif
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
      throw std::invalid_argument("MJCF timestep must match simulation config");
    }
    impl_->chassis = mj_name2id(impl_->m, mjOBJ_BODY,
                                impl_->config.model.c_str());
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
#ifdef PURE_NAV_HAS_MUJOCO
    if (impl_->initialized) {
      mju_zero(impl_->d->qvel + impl_->free_dof, 6);
    }
#endif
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

  core::PointCloudMap MujocoSim::lidar(
      const core::DataHeader& header,
      core::PointCloudMap* nonstatic_returns) const {
    [[maybe_unused]] const auto truth = state();
    if (header.frame != core::Frame::kMap) {
      throw std::invalid_argument("simulation scan requires Map");
    }
    core::PointCloudMap scan;
    scan.header = header;
    scan.end_ns = header.stamp_ns;
    scan.complete = true;
    if (nonstatic_returns) {
      *nonstatic_returns = scan;
    }
#ifdef PURE_NAV_HAS_MUJOCO
    const auto* pos = impl_->d->xpos + impl_->chassis * 3;
    const auto* quat = impl_->d->xquat + impl_->chassis * 4;
    const core::Quaterniond q(quat[0], quat[1], quat[2], quat[3]);
    const core::Vec3d base{pos[0], pos[1], pos[2]};
    const core::Vec3d origin = base + q * impl_->lidar_local;
    const mjtNum pnt[3] = {origin.x(), origin.y(), origin.z()};

    std::size_t nray = 0;
    double min_range = 0.0;
    double max_range = 0.0;
    bool has_offsets = false;

    if (impl_->config.lidar_scan_pattern == "non_repetitive") {
      min_range = 0.1;
      max_range = 40.0;
      has_offsets = true;
      Mid360ScanConfig pattern_cfg;
      pattern_cfg.samples_per_frame = 5760;
      nray = pattern_cfg.samples_per_frame;
      impl_->ray_vecs.resize(nray * 3);
      impl_->ray_offsets.resize(nray);
      for (std::size_t i = 0; i < nray; ++i) {
        const Mid360Ray ray = sampleMid360Ray(truth.time_s, i, pattern_cfg);
        const core::Vec3d dir = (q * mid360RayDirection(ray)).normalized();
        impl_->ray_vecs[i * 3] = dir.x();
        impl_->ray_vecs[i * 3 + 1] = dir.y();
        impl_->ray_vecs[i * 3 + 2] = dir.z();
        impl_->ray_offsets[i] = ray.offset_ns;
      }
    } else {
      min_range = 0.4;
      max_range = 20.0;
      nray = 16 * 360;
      impl_->ray_vecs.resize(nray * 3);
      const double pi = std::acos(-1.);
      std::size_t idx = 0;
      for (int row = 0; row < 16; ++row) {
        const double elevation = (-30. + row * 3.) * pi / 180.;
        const double cos_el = std::cos(elevation);
        const double sin_el = std::sin(elevation);
        for (int col = 0; col < 360; ++col) {
          const double azimuth = col * pi / 180.;
          const core::Vec3d dir = (q
                                   * core::Vec3d(cos_el * std::cos(azimuth),
                                                 cos_el * std::sin(azimuth),
                                                 sin_el))
                                      .normalized();
          impl_->ray_vecs[idx * 3] = dir.x();
          impl_->ray_vecs[idx * 3 + 1] = dir.y();
          impl_->ray_vecs[idx * 3 + 2] = dir.z();
          ++idx;
        }
      }
    }

    // 使用 MuJoCo 原生 mj_multiRay 同原点批量投射，先做一次几何包围球裁剪，
    // 显著降低复杂网格赛场上的单帧射线查询耗时。
    impl_->ray_dist.assign(nray, -1.0);
    impl_->ray_geom.assign(nray, -1);
    mj_multiRay(impl_->m, impl_->d, pnt, impl_->ray_vecs.data(),
                /*geomgroup=*/nullptr, /*flg_static=*/1, impl_->chassis,
                impl_->ray_geom.data(), impl_->ray_dist.data(),
                /*normal=*/nullptr, static_cast<int>(nray), max_range);

    scan.points.reserve(nray);
    for (std::size_t i = 0; i < nray; ++i) {
      const int geom = impl_->ray_geom[i];
      const double distance = impl_->ray_dist[i];
      if (geom < 0 || distance < min_range || distance >= max_range) {
        continue;
      }
      const core::Vec3d dir{impl_->ray_vecs[i * 3], impl_->ray_vecs[i * 3 + 1],
                            impl_->ray_vecs[i * 3 + 2]};
      const core::Vec3d point = origin + distance * dir;
      core::LidarPoint p;
      p.position = {static_cast<float>(point.x()),
                    static_cast<float>(point.y()),
                    static_cast<float>(point.z())};
      p.intensity = 1.f;
      if (has_offsets) {
        p.offset_ns = impl_->ray_offsets[i];
      }
      scan.points.push_back(p);
      if (nonstatic_returns && geom >= 0
          && impl_->m->body_weldid[impl_->m->geom_bodyid[geom]] != 0) {
        nonstatic_returns->points.push_back(p);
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
#ifdef PURE_NAV_HAS_MUJOCO
    std::lock_guard<std::mutex> lock(impl_->terrain_mutex);

    if (!impl_->terrain_samples_ready) {
      const auto* center = impl_->m->stat.center;
      const double radius = impl_->m->stat.extent / 2.;
      double minx = center[0] - radius, maxx = center[0] + radius;
      double miny = center[1] - radius, maxy = center[1] + radius;
      double minz = center[2] - radius, maxz = center[2] + radius;
      if (!std::isfinite(minx) || !std::isfinite(maxx) || !std::isfinite(miny)
          || !std::isfinite(maxy) || !std::isfinite(minz)
          || !std::isfinite(maxz) || maxx <= minx || maxy <= miny
          || maxz <= minz) {
        minx = miny = -8;
        maxx = maxy = 8;
        minz = -2;
        maxz = 8;
      }
      const double origin_x = std::floor(minx / .2) * .2;
      const double origin_y = std::floor(miny / .2) * .2;
      const std::size_t width = static_cast<std::size_t>(
          std::ceil((maxx - origin_x) / .2));
      const std::size_t height = static_cast<std::size_t>(
          std::ceil((maxy - origin_y) / .2));
      if (!width || !height || width > 1024 || height > 1024) {
        throw std::runtime_error(
            "static scene exceeds terrain sampling bounds");
      }

      impl_->terrain_origin_x = origin_x;
      impl_->terrain_origin_y = origin_y;
      impl_->terrain_width = width;
      impl_->terrain_height = height;
      impl_->terrain_samples.assign(width * height, Impl::TerrainSample{});

      const double top_z = maxz + 1.;
      const double length = maxz - minz + 2.;
      const std::size_t hw_threads = std::max<std::size_t>(
          1, std::thread::hardware_concurrency());
      const std::size_t worker_count = std::min<std::size_t>(
          {hw_threads, 16, height});

      // mj_ray 对只读 mjModel/mjData 线程安全；按行分片并行完成一次性静态采样。
      auto sample_rows = [&](std::size_t y_begin, std::size_t y_end) {
        for (std::size_t y = y_begin; y < y_end; ++y) {
          const double wy = origin_y + (y + .5) * .2;
          for (std::size_t x = 0; x < width; ++x) {
            const double wx = origin_x + (x + .5) * .2;
            const double pnt[3] = {wx, wy, top_z};
            const double vec[3] = {0, 0, -length};
            core::Vec3d normal = core::Vec3d::Zero();
            const double hit = castRay(impl_->m, impl_->d, pnt, vec,
                                       impl_->chassis, normal.data());
            if (hit < 0) {
              continue;
            }
            auto& sample = impl_->terrain_samples[y * width + x];
            sample.hit = true;
            sample.z = top_z - hit * length;
            sample.normal = normal.normalized();
            sample.slope_rad = std::acos(
                std::clamp(sample.normal.z(), -1., 1.));
          }
        }
      };

      if (worker_count <= 1) {
        sample_rows(0, height);
      } else {
        std::vector<std::thread> workers;
        workers.reserve(worker_count);
        for (std::size_t w = 0; w < worker_count; ++w) {
          const std::size_t y_begin = (height * w) / worker_count;
          const std::size_t y_end = (height * (w + 1)) / worker_count;
          workers.emplace_back(sample_rows, y_begin, y_end);
        }
        for (auto& worker : workers) {
          worker.join();
        }
      }
      impl_->terrain_samples_ready = true;
    }

    const double ground = truth.pose.position.z() - impl_->config.base_height_m;
    if (!impl_->terrain_map_ready
        || std::abs(ground - impl_->cached_ground_z) > 1e-6) {
      core::TerrainMap rebuilt;
      auto& g = rebuilt.surface;
      g.resolution_m = .2;
      g.origin = {impl_->terrain_origin_x, impl_->terrain_origin_y};
      g.width = impl_->terrain_width;
      g.height = impl_->terrain_height;
      g.cells.resize(g.width * g.height);

      for (std::size_t i = 0; i < impl_->terrain_samples.size(); ++i) {
        const auto& sample = impl_->terrain_samples[i];
        if (!sample.hit) {
          continue;
        }
        auto& cell = g.cells[i];
        cell.ground_z = sample.z;
        cell.normal = sample.normal;
        cell.slope_rad = sample.slope_rad;
        cell.roughness_m = 0;
        cell.step_up_m = 0;
        cell.drop_down_m = 0;
        cell.clearance_m = std::numeric_limits<double>::infinity();
        cell.confidence = 1;
        cell.traversal_cost = 0;
        cell.support = core::GroundSupport::kSupported;
        const bool flat = std::abs(sample.z - ground) <= .08
                       && sample.slope_rad <= .15;
        cell.type = flat ? core::TerrainType::kFlat
                         : core::TerrainType::kObstacle;
        cell.traversal = flat ? core::Traversability::kTraversable
                              : core::Traversability::kBlocked;
      }
      rebuilt.status = core::DataStatus::kValid;
      impl_->cached_terrain = std::move(rebuilt);
      impl_->cached_ground_z = ground;
      impl_->terrain_map_ready = true;
    }

    core::TerrainMap terrain = impl_->cached_terrain;
    terrain.surface.header = header;
    terrain.surface.valid_until_ns = header.stamp_ns + 500000000;
    for (auto& cell : terrain.surface.cells) {
      if (std::isfinite(cell.ground_z)) {
        cell.observed_ns = header.stamp_ns;
      }
    }
    terrain.volume = volumeTruth(terrain.surface, ground);
    return terrain;
#else
    core::TerrainMap terrain;
    terrain.surface.header = header;
    terrain.surface.resolution_m = .2;
    terrain.surface.valid_until_ns = header.stamp_ns + 500000000;
    return terrain;
#endif
  }
}  // namespace pure::simulation
