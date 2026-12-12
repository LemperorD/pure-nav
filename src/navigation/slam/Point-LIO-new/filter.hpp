#pragma once

#include <memory>

#include "slam/filter.hpp"

namespace pure::slam::pointlio_new {
  /// @brief 30 维 IMU 输出模型的量程、量测噪声与过程噪声。
  struct OutputOptions {
    double gyro_saturation_rps = 35.;
    double acceleration_saturation_mps2 = 3. * 9.80665;
    double gyro_measurement_variance = 0.1;          ///< (rad/s)²。
    double acceleration_measurement_variance = 0.1;  ///< (m/s²)²。

    // 离散传播时统一乘以 dt²。
    double velocity_random_walk_variance = 20.;
    double gyro_random_walk_variance = 1000.;
    double acceleration_random_walk_variance = 500.;
  };

  /// @brief 创建以去偏 IMU 读数驱动传播的 24 维滤波器。
  std::unique_ptr<detail::Filter> makeInputFilter();

  /// @brief 创建按真实 IMU 时间戳校正角速度和比力的 30 维滤波器。
  std::unique_ptr<detail::Filter> makeOutputFilter(OutputOptions options);
}  // namespace pure::slam::pointlio_new
