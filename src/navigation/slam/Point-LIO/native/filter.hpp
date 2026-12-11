#pragma once
#include "slam/filter.hpp"
namespace pure::slam::pointlio {
  std::unique_ptr<detail::Filter> makeFilter();

  /// @brief Point-LIO 输出模型使用经 SI 标定的 IMU 量测与饱和上限。
  struct OutputOptions {
    double gyro_saturation_rps{35};
    double acceleration_saturation_mps2{3 * 9.80665};
    double gyro_measurement_variance{.1};
    double acceleration_measurement_variance{.1};
    double velocity_random_walk_variance{20};
    double gyro_random_walk_variance{1000};
    double acceleration_random_walk_variance{500};
  };

  /// @brief 创建逐轴拒绝饱和读数的 30 维输出状态滤波器。
  std::unique_ptr<detail::Filter> makeOutputFilter(OutputOptions options);
}  // namespace pure::slam::pointlio
