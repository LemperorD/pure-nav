#pragma once

#include "data/nav_ds.hpp"
#include "minco/minco_opt.hpp"
#include "mppi/mppi.hpp"
#include "neupan/solver.hpp"

namespace pure::planner::detail {
  /// @brief 局部避障引导路径的轨迹生成方法。
  enum class LocalTrajectory { kEgo, kMinco, kMincoOpt, kNeuPan, kMppi };

  /**
   * @brief 地面车辆局部重规划，复用三维占据和动态预测生成避障引导路径。
   * @param[in] input 当前状态、目标和地形快照。
   * @param[in] route 已验证身份与时效的全局路线。
   * @param[in] max_age 占据证据的最大年龄（ns）。
   * @param[in] speed 巡航速度上限（m/s）。
   * @param[in] method 局部轨迹生成方法。
   * @param[in] solver 仅 NeuPAN 使用，由规划器独占。
   * @param[in] mppi 仅 MPPI 使用的采样参数。
   * @param[in] mincoOpt 仅 MINCO 优化后端使用的联合优化参数。
   * @return 复核通过的局部轨迹，或无法安全通行的状态。
   */
  core::Trajectory gridLocalPlan(const core::PlanningInput& input,
                                 const core::Trajectory& route,
                                 core::Timestamp max_age, double speed,
                                 LocalTrajectory method, NeuPanSolver* solver,
                                 const MppiConfig& mppi,
                                 const MincoOptConfig& mincoOpt);
}  // namespace pure::planner::detail
