#pragma once

#include <functional>

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /// @brief 工厂校验后的 MPPI 采样参数。
  struct MppiConfig {
    int samples;           ///< 每轮轨迹数，含无扰动序列。
    int iterations;        ///< 每帧优化次数。
    double temperature;    ///< 指数权重温度，正数。
    double noise_std_mps;  ///< XY 各轴速度扰动标准差，m/s。
  };

  /**
   * @brief 以局部引导线初始化全向 MPPI，优化参考系 XY 分段速度。
   * @param[in] guide 从实测位置开始的已检查引导线（m）。
   * @param[in] velocity 实测参考系速度（m/s）。
   * @param[in] speed 平移速率上限（m/s）。
   * @param[in] config 已校验的采样参数。
   * @param[in] obstacleCost 参考系 XY（m）的贴障代价，禁止通行时为正无穷。
   * @return 20 段速度及积分位置，失败为空。
   * @note 调用方须复核整段扫掠并补全地形和朝向。
   */
  std::vector<core::TrajectoryPoint> sampleMppi(
      const std::vector<core::Vec3d>& guide, const core::Vec3d& velocity,
      double speed, const MppiConfig& config,
      const std::function<double(double, double)>& obstacleCost);
}  // namespace pure::planner::detail
