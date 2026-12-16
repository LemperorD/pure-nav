#pragma once

#include <Eigen/Core>
#include <vector>

namespace pure::autoaim::gimbal {
  /// @brief 某时刻在发射参考系中的目标位置样本。
  struct BallisticSample {
    double time_s{0};  ///< 相对解算起点的时刻，s。
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 目标位置，m。
  };

  /// @brief 无空气阻力弹道模型参数。
  struct BallisticOptions {
    double initial_speed_mps{25.0};  ///< 弹丸离开枪口时的速度，m/s。
    double gravity_mps2{9.80665};    ///< 重力加速度，m/s²。
    double launch_latency_s{0.0};    ///< 解算时刻到实际发射的延迟，s。
    double max_flight_time_s{1.0};   ///< 最大允许飞行时间，s。
    double search_step_s{0.002};     ///< 飞行时间扫描步长，s。
  };

  /// @brief 弹道拦截结果；角度约定与 gimbal::solve 一致。
  struct BallisticSolution {
    bool valid{false};                ///< 是否求到有效低弹道解。
    double yaw_rad{0}, pitch_rad{0};  ///< 发射方向，rad。
    double flight_time_s{0};          ///< 发射到命中的飞行时间，s。
    Eigen::Vector3d aim_position{Eigen::Vector3d::Zero()};
    ///< 命中时刻目标相对枪口的位置，m。
  };

  /**
   * @brief 求无阻力弹道的低弧拦截解。
   * @param[in] samples 按时间递增的目标位置样本；位置在包含重力的同一参考系。
   * @param[in] gravity 该参考系中的重力加速度向量，m/s²。
   * @param[in] options 初速、延迟、扫描范围。
   * @return 求到首个满足 p_target(t_launch+T) = 0.5 g T² + v₀ T d 的 T。
   * @note 目标样本必须覆盖 t_launch 到 t_launch+T；不外推缺失样本。无解、
   *       目标样本不足、枪口与目标重合或方向退化时 valid=false。
   */
  BallisticSolution solve(const std::vector<BallisticSample>& samples,
                          const Eigen::Vector3d& gravity,
                          const BallisticOptions& options);
}  // namespace pure::autoaim::gimbal
