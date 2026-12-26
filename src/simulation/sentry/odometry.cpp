#include "odometry.hpp"

#include <chrono>

#include "nav_common/slam.hpp"
#include "slam/factory_registry.hpp"

namespace pure::simulation::sentry {
  namespace {
    // 与已知导航栅格同源的静态先验。离开出生点后，估计器只接收 IMU 和雷达。
    // 从固定格点多方向测距，避免直接把不可见的地板内部和坡道底面塞进先验。
    core::PointCloudMap survey(const mjModel* model, mjData* data) {
      core::PointCloudMap prior;
      prior.header.frame = core::Frame::kMap;
      prior.complete = true;
      constexpr mjtByte world[6] = {1, 1, 1, 0, 0, 0};
      constexpr int beams = 128;
      constexpr int count = beams * 10;
      std::array<double, 3 * count> rays;
      std::array<double, count> distances;
      for (int i = 0; i < count; ++i) {
        const double angle = i * 2 * std::acos(-1.) / beams;
        rays[3 * i] = std::cos(angle);
        rays[3 * i + 1] = std::sin(angle);
        rays[3 * i + 2] = -.8 + .12 * (i / beams);
        mju_normalize3(rays.data() + 3 * i);
      }
      for (int x = -13; x < 14; x += 2) {
        for (int y = -6; y <= 6; y += 2) {
          const core::Vec3d origin(x, y, .52);
          mj_multiRay(model, data, origin.data(), rays.data(), world, true, -1,
                      nullptr, distances.data(), nullptr, count, 8.);
          for (int i = 0; i < count; ++i) {
            if (distances[i] > .15 && distances[i] < 8.) {
              core::LidarPoint p;
              p.position =
                  (origin
                   + distances[i]
                         * Eigen::Map<const core::Vec3d>(rays.data() + 3 * i))
                      .cast<float>();
              prior.points.push_back(p);
            }
          }
        }
      }
      return prior;
    }
  }  // namespace
  void Odometry::record(const std::filesystem::path& directory) {
    if (directory.empty()) {
      return;
    }
    common::recording::Options options;
    options.directory = directory;
    options.prefix = "sentry";
    recorder_ = std::make_unique<app::NavigationRecorder>(options);
    recorder_->recordEvent(epoch_, "start", "MuJoCo Point-LIO");
  }
  void Odometry::finish() {
    if (recorder_) {
      recorder_->close();
      auto status = recorder_->status();
      if (status.dropped || !status.error.empty() || !status.files) {
        throw std::runtime_error("MCAP recording incomplete: " + status.error);
      }
      recorder_.reset();
    }
  }
  void Odometry::reset(const mjModel* model, mjData* data, int site) {
    if (model->nsensordata != 6 || model->sensor_type[0] != mjSENS_ACCELEROMETER
        || model->sensor_type[1] != mjSENS_GYRO) {
      throw std::runtime_error("expected collocated accelerometer and gyro");
    }
    auto settings = slam::detail::loadParameters(
        slam::defaultConfigPath("pointlio"));
    auto& cfg = settings.common;
    // 只改本次实例，实机配置含 MID360 内部杆臂，模拟 IMU 则与射线原点重合。
    cfg.mode = core::ISlam::SlamMode::kLocalization;
    cfg.prior_map_path.clear();
    cfg.lidar_in_base = {};
    cfg.gravity_mps2 = -model->opt.gravity[2];
    // 训练场横梁和立柱间距小，独立细化定位索引。实测对照见 SLAM_DEBUGGING。
    cfg.voxel_size_m = .1;
    cfg.index_resolution_m = .25;
    // 出生点固定且没有人为注入的偏置。默认初始协方差在横向起步时
    // 会放大早期匹配误差，仅在这个已知地图的仿真实例中收紧。
    settings.profile["solver"]["initial_covariance"] = .001;
    settings.profile["solver"]["measurement_variance"] = .001;
    cfg.initial_pose.position = Eigen::Map<const core::Vec3d>(data->site_xpos
                                                              + 3 * site);
    cfg.initial_pose.orientation =
        Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
            data->site_xmat + 9 * site);
    product_ =
        slam::detail::pointFactory(cfg, settings.profile)->createTypedProduct();
    auto& slam = dynamic_cast<core::ISlam&>(*product_);
    slam.setPriorMap(survey(model, data));
    epoch_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                 std::chrono::steady_clock::now().time_since_epoch())
                 .count();
    input_ = {};
    sequence_ = 0;
    sample(data);
  }

  void Odometry::sample(const mjData* d) {
    core::ImuSample sample;
    sample.header = {
        epoch_ + std::llround(d->time * 1e9),
        static_cast<std::uint64_t>(std::llround(d->time / .002)) + 1, 1,
        core::Frame::kBase};
    sample.acceleration = Eigen::Map<const core::Vec3d>(d->sensordata);
    sample.angular_velocity = Eigen::Map<const core::Vec3d>(d->sensordata + 3);
    input_.imu.push_back(sample);
  }

  core::NavigationState Odometry::update(std::vector<core::LidarPoint> hits) {
    auto& scan = input_.scan;
    auto start = input_.imu.front().header.stamp_ns;
    scan.header = {start, ++sequence_, 1, core::Frame::kLidar};
    scan.end_ns = input_.imu.back().header.stamp_ns;
    scan.complete = true;
    scan.points = std::move(hits);
    // mj_multiRay 是帧末瞬时扫描，时间戳对应最后一个 IMU 区间的右端。
    for (auto& hit : scan.points) {
      hit.offset_ns = static_cast<std::uint32_t>(scan.end_ns - start);
    }
    auto state = dynamic_cast<core::ISlam&>(*product_).localize(input_);
    state.tracked_frame = core::Frame::kImu;
    if (recorder_) {
      recorder_->recordState(state);
      // Point-LIO 需要两端闭区间和帧内偏移，MCAP 调试点云只记录
      // header 时间。写出时还原瞬时测距时刻，相邻帧公共 IMU 只写一次。
      scan.header.stamp_ns = scan.end_ns;
      if (sequence_ > 1) {
        input_.imu.erase(input_.imu.begin());
      }
      recorder_->recordInput(input_);
    }
    auto boundary = input_.imu.back();
    input_.imu.clear();
    input_.imu.push_back(boundary);
    return state;
  }
}  // namespace pure::simulation::sentry
