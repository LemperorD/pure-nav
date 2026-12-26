#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::simulation {
  /// @brief 动态目标物理驱动轨迹类型。
  enum class ScenarioMotion : std::uint8_t {
    kStationary,          ///< 静止在中心点。
    kLinearPingPong,      ///< 沿 X 轴等速往返。
    kSinusoidalCrossing,  ///< 沿 Y 轴正弦横穿。
    kRandomPatrol,        ///< 在给定半径内随机选点，按相位种子可复现。
    kCircular,            ///< XY 平面圆周运动且车头沿切线。
    kStopAndGo            ///< 沿 Y 轴低速往返，端点停车。
  };

  /// @brief 单个动态目标模型的物理闭环控制与真值记录配置。
  struct ScenarioActorConfig {
    std::string model_name{"lidar_chassis_robot"};     ///< 世界中的模型名。
    std::string chassis_link{"chassis"};                 ///< 受控底盘 link 名。
    ScenarioMotion motion{ScenarioMotion::kStationary};  ///< 目标轨迹。
    Eigen::Vector3d center_m{5.0, 0.0, 0.0};  ///< 轨迹中心世界坐标，m。
    double amplitude_m{2.8};                  ///< 轨迹半幅/半径，m。
    double angular_frequency_radps{0.5};      ///< 正弦/圆周角频率，rad/s。
    double phase_rad{0.0};                    ///< 初始相位角，rad。
    double max_speed_mps{1.0};     ///< 控制器速度上限与往返速度，m/s。
    double heading_rad{0.0};       ///< 固定车头朝向；圆周轨迹叠加切线角。
    double linear_speed_mps{0.2};  ///< 启停轨迹移动速度，m/s。
    double stop_duration_s{3.0};   ///< 启停轨迹端点停车时长，s。
  };

  /// @brief 动态目标场景配置。
  struct ScenarioConfig {
    bool enabled{false};                      ///< 是否启用 ScenarioControl。
    std::vector<ScenarioActorConfig> actors;  ///< 动态目标列表。
  };

  /// @brief PostUpdate 记录的真实 link 物理真值。
  struct ActorTruth {
    std::uint64_t actor_id{0};      ///< 配置顺序编号，从 1 开始。
    std::string model_name;         ///< 模型实例名。
    core::Timestamp stamp_ns{0};    ///< 仿真时刻，ns。
    double simulation_time_s{0.0};  ///< 仿真世界时间，s。
    core::Pose3D pose;              ///< 实际底盘 link 世界位姿。
    core::Vec3d linear_velocity{core::Vec3d::Zero()};  ///< 世界系线速度，m/s。
    core::Vec3d angular_velocity{
        core::Vec3d::Zero()};  ///< 世界系角速度，rad/s。
  };

  /// @brief 轨迹在给定仿真时刻的期望位置、速度与朝向。
  struct ScenarioSetpoint {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 期望世界位置，m。
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};  ///< 期望世界速度，m/s。
    double yaw_rad{0.0};                                ///< 期望世界 yaw，rad。
    double yaw_rate_radps{0.0};  ///< 期望 yaw 角速度，rad/s。
  };

  /**
   * @brief 校验动态目标配置；非法字段、重复模型或边界错误抛 invalid_argument。
   * @param[in] config 待校验场景配置。
   */
  void validateScenarioConfig(const ScenarioConfig& config);

  /**
   * @brief 按解析轨迹公式计算仿真时刻的目标位姿与速度设定值。
   * @param[in] config 已校验的目标配置。
   * @param[in] time_s 仿真世界时间，s，可为负但按周期公式解析。
   * @return 期望位置/速度与朝向；不修改物理状态。
   * @note 该函数是纯运动学参考；真实执行由 ScenarioControl 的物理速度闭环
   *       完成，真值始终读取物理更新后的 link 状态。
   */
  ScenarioSetpoint evaluateScenarioMotion(const ScenarioActorConfig& config,
                                          double time_s);

  /**
   * @brief Gazebo System：通过底盘物理速度闭环驱动真实目标机器人。
   * @note PreUpdate 对目标底盘 link 施加世界力/力矩；PostUpdate 记录实际
   *       link 位姿与线/角速度真值。禁止逐帧设置模型位姿。真值读取线程安全。
   *       实体在首次 PreUpdate 按模型名绑定，配置重置后重新绑定。
   */
  class ScenarioControl {
  public:
    /// @brief 保存已校验配置；非法配置抛 invalid_argument。
    explicit ScenarioControl(ScenarioConfig config);
    ~ScenarioControl();
    ScenarioControl(const ScenarioControl&) = delete;
    ScenarioControl& operator=(const ScenarioControl&) = delete;

    /// @brief 清空绑定与积分状态，下一步重新绑定；保留配置。
    void reset();

    /// @brief 返回所有目标最近一次 PostUpdate 记录的物理真值副本。
    std::vector<ActorTruth> truth() const;

    /// @brief 返回可加入 Gazebo Sim Server 的内部 System 不透明句柄。
    /// @note 仅 GazeboSim 和测试使用；由调用方转换为 gz::sim::System。
    std::shared_ptr<void> systemHandle() const;

  private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
  };
}  // namespace pure::simulation
