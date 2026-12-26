#pragma once
#ifdef PURE_NAV_HAS_GAZEBO_SIM
#include <gz/sim/System.hh>
#include <string>
#include <vector>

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
    /// @param[in] config 仿真配置。
    /// @param[in] lidar_imu_from_link 雷达刚体 IMU 相对 lidar link 的固定位姿。
    explicit RobotControl(SimulationConfig config,
                          const core::Pose3D& lidar_imu_from_link = {});
    ~RobotControl() override;
    /// @brief 设置底盘坐标系平面速度，单位 m/s、rad/s。
    void velocity(const core::Vec3d& linear, const core::Vec3d& angular);
    /// @brief 设置相对底盘的云台角度，单位 rad（退出世界航向保持模式）。
    void gimbal(double yaw_rad, double pitch_rad);
    /// @brief 设置四轴夹具四个关节目标角，rad；不存在的轴忽略。
    void gimbalFourAxis(double big_yaw_rad, double roll_rad,
                        double small_yaw_rad, double pitch_rad);
    /**
     * @brief 开启云台世界系航向保持（小陀螺时以 1 kHz 前馈反旋稳像）。
     * @param[in] world_yaw_rad 期望云台在世界系中的绝对 yaw，rad。
     * @param[in] pitch_rad 期望云台 pitch 关节角，rad。
     * @param[in] max_joint_rate_rps 云台 yaw 关节角速度上限，rad/s。
     */
    void gimbalWorldYawHold(double world_yaw_rad, double pitch_rad,
                            double max_joint_rate_rps = 12.0);
    /// @brief 物理底盘真值，原点在 chassis link。
    core::SimulationState truth() const;
    /// @brief 独立云台与施力反馈。
    RobotControlState feedback() const;
    /// @brief 读取最近约 2 s 的仿真 IMU 样本；未知 sensor_key 返回空。
    std::vector<core::ImuSample> imuSamples(
        const std::string& sensor_key) const;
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
