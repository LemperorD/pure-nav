#include "IMU_Processing.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fastlio {
  namespace {
    constexpr std::size_t kInitialSamples = 10;
    constexpr double kMilliseconds = 1000.0;
    constexpr double kTimeTolerance = 1e-6;

    V3D acceleration(const FastLioImu& sample) {
#ifdef FASTLIO_USE_ROS1
      const auto& a = sample.linear_acceleration;
      return {a.x, a.y, a.z};
#else
      return sample.linear_acceleration;
#endif
    }

    V3D angularRate(const FastLioImu& sample) {
#ifdef FASTLIO_USE_ROS1
      const auto& w = sample.angular_velocity;
      return {w.x, w.y, w.z};
#else
      return sample.angular_velocity;
#endif
    }
  }  // namespace

  bool ImuProcess::Process(const MeasureGroup& meas, Filter& filter,
                           PointCloudXYZI& output) {
    const double start = meas.lidar_beg_time;
    const double end = meas.lidar_end_time;
    if (!meas.lidar || meas.lidar->empty() || meas.imu.empty()
        || meas.lidar.get() == &output || !std::isfinite(start)
        || !std::isfinite(end) || end < start
        || (last_imu_
            && (start < last_end_ - kTimeTolerance || end <= last_end_))) {
      throw std::invalid_argument("同步包为空、输出别名或扫描时间不连续");
    }
    // 检查完整帧以后再改变滤波器，避免半帧积分后才发现时间倒退。
    for (const auto& point : *meas.lidar) {
      if (!point.getVector3fMap().allFinite() || !std::isfinite(point.curvature)
          || point.curvature < 0
          || point.curvature / kMilliseconds > end - start + kTimeTolerance) {
        throw std::invalid_argument("点坐标或帧内偏移无效");
      }
    }
    auto previous = last_imu_;
    for (const auto& sample : meas.imu) {
      if (!sample || !std::isfinite(imuTime(*sample))
          || (previous && imuTime(*sample) < imuTime(*previous))
          || !acceleration(*sample).allFinite()
          || !angularRate(*sample).allFinite()) {
        throw std::invalid_argument("IMU 时间或读数无效");
      }
      previous = sample;
    }
    output.clear();
    const bool initialized = count_ >= kInitialSamples;
    if (!initialized) {
      IMU_init(meas, filter);
    } else {
      UndistortPcl(meas, filter, output);
    }
    last_end_ = end;
    return initialized;
  }

  void ImuProcess::IMU_init(const MeasureGroup& meas, Filter& filter) {
    for (const auto& sample : meas.imu) {
      if (imuTime(*sample) > meas.lidar_end_time) {
        break;
      }
      if (last_imu_ && imuTime(*sample) <= imuTime(*last_imu_)) {
        continue;
      }
      ++count_;
      mean_acc_ += (acceleration(*sample) - mean_acc_) / double(count_);
      mean_gyro_ += (angularRate(*sample) - mean_gyro_) / double(count_);
      last_imu_ = sample;
    }
    if (count_ < kInitialSamples) {
      return;
    }
    if (mean_acc_.norm() < 1e-6) {
      count_ = 0;
      throw std::invalid_argument("静止比力接近零，无法确定重力方向");
    }
    auto state = filter.get_x();
    // 初始 IMU 系与世界系重合。S2 构造函数会按固定半径归一化。
    state.grav = S2(V3D(-mean_acc_));
    state.bg = mean_gyro_;
    state.offset_R_L_I = rotation_;
    state.offset_T_L_I = translation_;
    filter.change_x(state);

    // 沿用原版各块先验。这里按误差下标分块，所以重力只占两行。
    Filter::cov prior = Filter::cov::Identity();
    prior.diagonal().segment<6>(6).setConstant(1e-5);
    prior.diagonal().segment<3>(15).setConstant(1e-4);
    prior.diagonal().segment<3>(18).setConstant(1e-3);
    prior.diagonal().tail<2>().setConstant(1e-5);
    filter.change_P(prior);
  }

  void ImuProcess::UndistortPcl(const MeasureGroup& meas, Filter& filter,
                                PointCloudXYZI& output) {
    output = *meas.lidar;
    std::sort(output.begin(), output.end(),
              [](const PointType& a, const PointType& b) {
                return a.curvature < b.curvature;
              });
    poses_.clear();
    double cursor = last_end_;
    const auto& initial = filter.get_x();
    // 用真实偏移保留帧间空隙。此时刻之前的积分已完成，不能再次积分。
    poses_.push_back(set_pose6d(cursor - meas.lidar_beg_time, Zero3d, Zero3d,
                                initial.vel, initial.pos,
                                initial.rot.toRotationMatrix()));
    const double scale = initial.grav.vec.norm() / mean_acc_.norm();
    auto advance = [&](double until, const FastLioImu& left,
                       const FastLioImu& right) {
      double dt = until - cursor;
      if (dt <= 0) {
        return;
      }
      // 对跨越扫描边界的区间仅取被覆盖部分的中点，不能把下一帧也积分进来。
      const double span = imuTime(right) - imuTime(left);
      const double w = span > 0 ? (cursor - imuTime(left) + 0.5 * dt) / span
                                : 0;
      input_ikfom input;
      input.gyro = (1 - w) * angularRate(left) + w * angularRate(right);
      input.acc = scale
                * ((1 - w) * acceleration(left) + w * acceleration(right));
      filter.predict(dt, noise_, input);
      const auto& state = filter.get_x();
      const V3D rate = input.gyro - state.bg;
      const V3D acc = state.rot * (input.acc - state.ba) + state.grav.vec;
      poses_.push_back(set_pose6d(until - meas.lidar_beg_time, acc, rate,
                                  state.vel, state.pos,
                                  state.rot.toRotationMatrix()));
      cursor = until;
    };
    for (const auto& sample : meas.imu) {
      const double time = imuTime(*sample);
      advance(std::min(time, meas.lidar_end_time), *last_imu_, *sample);
      if (time > meas.lidar_end_time) {
        break;
      }
      last_imu_ = sample;
    }
    // 直接输入的同步包若缺少末端右样本，最后一小段保持末次读数。
    advance(meas.lidar_end_time, *last_imu_, *last_imu_);
    compensate(filter.get_x(), output);
  }

  void ImuProcess::compensate(const state_ikfom& end,
                              PointCloudXYZI& cloud) const {
    std::size_t segment = poses_.size() - 1;
    for (auto it = cloud.points.rbegin(); it != cloud.points.rend(); ++it) {
      const double t = it->curvature / kMilliseconds;
      // 帧末点已经在目标坐标系，避免二阶位置插值引入额外位移。
      if (t >= poses_.back().offset_time - 1e-9) {
        continue;
      }
      while (segment > 1 && t < poses_[segment - 1].offset_time) {
        --segment;
      }
      const auto& head = poses_[segment - 1];
      const auto& tail = poses_[segment];
      const double dt = std::max(0.0, t - head.offset_time);
      // set_pose6d 按行写入矩阵，直接按 Eigen 默认列主序读取会得到转置。
      const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
          rotation(head.rot.data());
      const V3D rate = Eigen::Map<const V3D>(tail.gyr.data());
      const M3D at_point = rotation * Exp(rate, dt);
      const V3D translation =
          Eigen::Map<const V3D>(head.pos.data())
          + Eigen::Map<const V3D>(head.vel.data()) * dt
          + 0.5 * Eigen::Map<const V3D>(tail.acc.data()) * dt * dt - end.pos;

      // 采样雷达系 → 采样 IMU 系 → 世界系 → 帧末 IMU 系 → 帧末雷达系。
      const V3D local = end.offset_R_L_I * it->getVector3fMap().cast<double>()
                      + end.offset_T_L_I;
      const V3D body_end = end.rot.conjugate()
                         * (at_point * local + translation);
      const V3D result = end.offset_R_L_I.conjugate()
                       * (body_end - end.offset_T_L_I);
      it->getVector3fMap() = result.cast<float>();
    }
  }
}  // namespace fastlio
