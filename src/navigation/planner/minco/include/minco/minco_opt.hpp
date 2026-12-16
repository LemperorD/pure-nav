#pragma once

#include <vector>

#include "data/nav_ds.hpp"

namespace pure::planner::detail {
  /**
   * @brief MINCO 避障代价查询使用的局部二维有符号距离场。
   * @note `distance_m` 按行存储，正值表示自由格中心到最近障碍格中心的
   *       距离，负值表示障碍格内部；`origin` 是格子 (0, 0) 的中心。
   */
  struct MincoDistanceField {
    int width{0};                   ///< 列数。
    int height{0};                  ///< 行数。
    double resolution_m{0};         ///< 格子边长，m，必须为正。
    core::Point2D origin;           ///< 格子 (0, 0) 中心位置，m。
    std::vector<float> distance_m;  ///< 行主序有符号距离，m。
    /// @brief 检查尺寸、分辨率、原点与距离数组是否一致。
    bool valid() const noexcept;
  };

  /**
   * @brief MINCO 轨迹联合优化的参数；时间单位 s，加速度单位 m/s²。
   * @note 权重沿用 HERO 2026 MINCO smoother 的两阶段默认取值；
   *       速度和加速度使用软惩罚，调用方仍需独立复核约束。
   */
  struct MincoOptConfig {
    double max_acceleration_mps2{2.0};  ///< 加速度上限，m/s²，必须为正。
    double safe_distance_m{0.2};        ///< 距障碍格中心的安全距离，m。
    int shape_iterations{400};          ///< 形状阶段 L-BFGS 迭代上限。
    int refine_iterations{200};         ///< 动力学与避障阶段迭代上限。
    int integral_samples{8};            ///< 每段代价积分的采样间隔数。
    double time_resolution_s{0.25};     ///< 路点重采样时间间隔，s。
    int max_waypoints{25};              ///< 优化路点数量上限，含首尾。
    double obstacle_weight{100.0};      ///< 第二阶段 ESDF 避障权重。
    double feasibility_weight{100.0};   ///< 第二阶段速度与加速度权重。
    double time_weight{10.0};           ///< 总时间正则化权重。
  };

  /**
   * @brief 用 ESDF 软约束联合优化引导路线的中间路点位置与分段时间。
   * @param[in] guide 非空引导点（m），仅使用 XY。
   * @param[in] velocity 起点实测平面速度（m/s）。
   * @param[in] speed 规划巡航速度上限（m/s），必须为正。
   * @param[in] horizon 最长输出时间（s），必须为正。
   * @param[in] step 相邻输出的最大弧长（m），必须为正。
   * @param[in] config 优化器参数。
   * @param[in] distance 可选局部距离场；为空时只优化平滑与动力学。
   * @return 从引导起点开始、至多覆盖 horizon 的轨迹采样；求解或校验失败时为空。
   * @note 终点速度和加速度固定为零。函数只生成参考轨迹，不检查动态障碍。
   */
  std::vector<core::TrajectoryPoint> sampleMincoOptimized(
      const std::vector<core::Vec3d>& guide, const core::Vec3d& velocity,
      double speed, double horizon, double step, const MincoOptConfig& config,
      const MincoDistanceField* distance);
}  // namespace pure::planner::detail
