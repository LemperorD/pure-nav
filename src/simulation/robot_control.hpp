#pragma once
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/System.hh>

#include "gazebo_sim.hpp"
#include "lidar_projection.hpp"

namespace pure::simulation {
  /**
   * @brief 原生 C++ 底盘速度环与独立云台伺服，无 ROS 或异步命令转发。
   * @note 全部调用在仿真线程；底盘力环参考原 MecanumDrive2 的控制分工。
   */
  class RobotControl final : public gz::sim::System,
                             public gz::sim::ISystemPreUpdate,
                             public gz::sim::ISystemPostUpdate {
  public:
    /// @brief 保存配置，实体名称在第一步解析。
    explicit RobotControl(SimulationConfig config);
    ~RobotControl() override;
    /// @brief 设置底盘坐标系平面速度，单位 m/s、rad/s。
    void velocity(const core::Vec3d& linear, const core::Vec3d& angular);
    /// @brief 设置相对底盘的云台角度，单位 rad。
    void gimbal(double yaw_rad, double pitch_rad);
    /// @brief 物理底盘真值，原点在 chassis link。
    core::SimulationState truth() const;
    /// @brief 独立云台与施力反馈。
    RobotControlState feedback() const;
    /// @brief 扫描挂载的世界位姿。
    core::Pose3D sensorPose() const;
    /// @brief 按仿真时间（s）查询雷达世界位姿，不外推异步扫描。
    std::optional<core::Pose3D> sensorPoseAt(double time_s) const;
    /// @brief 模型、底盘和云台实体是否已绑定。
    bool ready() const;
    /// @brief 物理步之前更新底盘力和云台速度伺服。
    void PreUpdate(const gz::sim::UpdateInfo& info,
                   gz::sim::EntityComponentManager& ecm) override;
    /// @brief 物理步之后读取底盘和云台反馈。
    void PostUpdate(const gz::sim::UpdateInfo& info,
                    const gz::sim::EntityComponentManager& ecm) override;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::simulation
#endif
