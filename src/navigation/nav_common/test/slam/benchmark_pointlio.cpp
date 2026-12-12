// 用同一段有真值的合成轨迹测试不同版本的公开 SLAM 产品。
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "nav_common/slam.hpp"
#include "slam/parameters.hpp"

namespace {
  using namespace pure;
  constexpr int kFrames = 50;
  constexpr int kWarmup = 10;
  constexpr int kPoints = 1200;
  constexpr core::Timestamp kPeriod = 100000000;
  constexpr double kYawRate = .35;
  constexpr double kAcceleration = .08;

  core::Pose3D truth(double t) {
    return {
        {.5 * kAcceleration * t * t, 0., 0.},
        core::Quaterniond(
            Eigen::AngleAxisd(kYawRate * t, core::Vec3d::UnitZ()))
    };
  }

  // 三面互相垂直的墙，每面 20 × 20 个点。按各自时刻的真值反变换，
  // 再给法向添加确定性的毫米级扰动，避免只测到零残差。
  core::Vec3d worldPoint(int i, int frame) {
    const double u = (i / 3 % 20 - 9.5) * .24;
    const double v = (i / 60 - 9.5) * .24;
    const double d = 4. + .001 * std::sin(i + frame * .4);
    if (i % 3 == 0) {
      return {d, u, v};
    }
    if (i % 3 == 1) {
      return {u, d, v};
    }
    return {u, v, d};
  }

  core::LocalizationInput makeScan(const slam::Config& config, int frame,
                                   int group_size, double shift) {
    core::LocalizationInput input;
    const auto start = kPeriod * frame;
    auto& scan = input.scan;
    scan.header = {start, static_cast<std::uint64_t>(frame + 1), 1,
                   core::Frame::kLidar};
    scan.complete = true;
    scan.end_ns = start + kPeriod;
    for (auto stamp = start; stamp <= scan.end_ns; stamp += 5000000) {
      core::ImuSample m;
      m.header.frame = core::Frame::kBase;
      m.header.stamp_ns = stamp;
      m.angular_velocity.z() = kYawRate;
      m.acceleration = truth(stamp * 1e-9).orientation.conjugate()
                     * core::Vec3d(kAcceleration, 0, config.gravity_mps2);
      input.imu.push_back(m);
    }

    const auto& mount = config.lidar_in_base;
    scan.points.reserve(kPoints);
    for (int i = 0; i < kPoints; ++i) {
      core::LidarPoint point;
      point.offset_ns = kPeriod * (i / group_size) / (kPoints / group_size);
      const auto pose = truth((start + point.offset_ns) * 1e-9);
      const core::Vec3d world = worldPoint(i, frame)
                              + core::Vec3d::Constant(shift);
      const core::Vec3d body = pose.orientation.conjugate()
                             * (world - pose.position);
      point.position = (mount.orientation.conjugate() * (body - mount.position))
                           .cast<float>();
      scan.points.push_back(point);
    }
    return input;
  }

  void run(const std::filesystem::path& path, int group_size, double shift) {
    const auto settings = slam::detail::loadParameters(path);
    if (settings.algorithm != "pointlio"
        || !settings.common.prior_map_path.empty()
        || settings.common.mode != core::ISlam::SlamMode::kMapping) {
      throw std::invalid_argument(
          "expected Point-LIO mapping config without a prior");
    }
    const auto& initial = settings.common.initial_pose;
    if (!initial.position.isZero()
        || initial.orientation.angularDistance(core::Quaterniond::Identity())
               > 1e-12) {
      throw std::invalid_argument(
          "synthetic trajectory requires identity initial pose");
    }
    auto product = slam::makeFactory(path)->createTypedProduct();
    auto& lio = dynamic_cast<core::ISlam&>(*product);
    lio.init();

    using Clock = std::chrono::steady_clock;
    std::vector<double> times;
    double sum_squared = 0.;
    for (int frame = 0; frame < kFrames; ++frame) {
      const auto input = makeScan(settings.common, frame, group_size, shift);
      const auto begin = Clock::now();
      const auto state = lio.localize(input);
      const double ms = std::chrono::duration<double, std::milli>(Clock::now()
                                                                  - begin)
                            .count();
      const auto expected = truth(input.scan.end_ns * 1e-9);
      const auto& pose = state.pose;
      const double error = (pose.position - expected.position).norm();
      const double angle = pose.orientation.angularDistance(
          expected.orientation);
      if (!std::isfinite(error) || !std::isfinite(angle)
          || state.state
                 != (frame == 0 ? core::LocalizationState::kInitializing
                                : core::LocalizationState::kTracking)) {
        throw std::runtime_error("tracking failed at frame "
                                 + std::to_string(frame));
      }
      if (frame >= kWarmup) {
        times.push_back(ms);
        sum_squared += error * error;
      }
      std::cout << shift << ',' << group_size << ',' << frame << ',' << ms
                << ',' << error << ',' << angle;
      for (double x : pose.position) {
        std::cout << ',' << x;
      }
      for (double x : pose.orientation.coeffs()) {
        std::cout << ',' << x;
      }
      std::cout << ',' << lio.map(input).points.size() << '\n';
    }
    std::sort(times.begin(), times.end());
    const auto middle = times.size() / 2;
    const auto p95 = static_cast<std::size_t>(std::ceil(.95 * times.size()))
                   - 1;
    std::cerr << "shift_m=" << shift << " group=" << group_size
              << " median_ms=" << (times[middle - 1] + times[middle]) / 2.
              << " p95_ms=" << times[p95]
              << " position_rmse_m=" << std::sqrt(sum_squared / times.size())
              << '\n';
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc > 2) {
      throw std::invalid_argument("usage: benchmark_pointlio [pointlio.yaml]");
    }
    const auto path = argc == 2 ? std::filesystem::path(argv[1])
                                : pure::slam::defaultConfigPath("pointlio");
    std::cout << std::setprecision(17)
              << "shift_m,group,frame,ms,error_m,error_rad,x,y,z,qx,qy,qz,qw,"
                 "map_points\n";
    // 4 m 正好位于默认地图的体素边界。平移两厘米再测一遍，
    // 将体素取整的敏感性与连续位姿的数值误差分开观察。
    for (double shift : {.02, 0.}) {
      for (int group_size : {1, 12, kPoints}) {
        run(path, group_size, shift);
      }
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
