#pragma once

#include "data/nav_ds.hpp"
#include "data/simulation_ds.hpp"

namespace pure::simulation {
  /**
   * @brief 用已知世界出生位姿初始化仿真里程计，固定 Map = Odom = World。
   * @note 不进行重定位或漂移校正。初始化时 odom 中的车辆位姿保留出生点的
   *       平移和姿态，不能清零；扫描、地形及目标继续使用世界坐标。
   *       单仿真线程使用；重启物理世界后必须重新 initialize。
   */
  class NavigationFrames {
  public:
    /// @brief 配置 chassis 到导航足底参考点的世界竖直高度差，单位 m。
    explicit NavigationFrames(double base_height_m);
    /// @brief 物理落地后，用世界真值同时初始化 Map 和 Odom 的车辆位姿。
    void initialize(const core::SimulationState& truth);
    /// @brief 从同一世界真值生成 Odom 足底状态；未初始化时抛 logic_error。
    core::NavigationState odometry(const core::SimulationState& truth,
                                   const core::DataHeader& header) const;
    /// @brief 将本实例的 Odom 状态转为 Map 状态；拒绝非 Odom 输入。
    core::NavigationState mapState(const core::NavigationState& odom) const;
    /// @brief Odom 原点在 Map 中的位姿，未初始化时抛 logic_error。
    core::Pose3D mapFromOdom() const;
    /// @brief 保留完整底盘姿态，将世界 chassis 真值投影到导航足底参考点。
    core::Pose3D basePose(const core::SimulationState& truth) const;

  private:
    double base_height_m_;
    bool initialized_{false};
    core::Pose3D initial_base_;
  };
}  // namespace pure::simulation
