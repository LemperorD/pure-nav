#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "data/nav_ds.hpp"

namespace pure::simulation {
  /// @brief 旋转目标运动类型。
  enum class RotorMode : std::uint8_t {
    kOutpost,    ///< 三装甲板前哨站，匀速旋转。
    kRuneSmall,  ///< 小能量机关，匀速旋转。
    kRuneLarge,  ///< 大能量机关，正弦变速旋转（解析积分位置）。
  };

  /// @brief 单个旋转关节的配置快照；所有角度单位为 rad、时间单位为 s。
  struct RotorSpec {
    RotorMode mode{RotorMode::kOutpost};   ///< 运动模型。
    std::string model_name;                ///< 世界中的模型实例名。
    std::string joint_name{"spin_joint"};  ///< revolute 关节名。
    double initial_angle_rad{0.0};         ///< t=0 时的转子角度，rad。
    double direction{1.0};                 ///< 旋转方向，+1 或 -1。
    double constant_speed_radps{0.0};      ///< 匀速模式角速度，rad/s。
    double amplitude_radps{0.0};           ///< 大符正弦角速度幅值 a，rad/s。
    double frequency_radps{0.0};           ///< 大符角频率 k，rad/s。
    double phase_rad{0.0};                 ///< 大符初相 phi，rad。
  };

  /// @brief 给定时刻的期望转子角度与角速度。
  struct RotorSetpoint {
    double angle_rad{0.0};       ///< 理论连续角度 theta(t)，rad。
    double velocity_radps{0.0};  ///< 理论瞬时角速度 omega(t)，rad/s。
  };

  /// @brief 一个旋转子链路的世界位姿快照。
  struct RotorLinkPose {
    std::string name;   ///< 子链路名称（如 armor_0 / blade_3）。
    core::Pose3D pose;  ///< 物理更新后的世界位姿。
  };

  /// @brief 理论/实测运动学与子链路位姿诊断。
  struct RotorFeedback {
    RotorMode mode{RotorMode::kOutpost};     ///< 对应配置运动类型。
    std::string model_name;                  ///< 模型实例名。
    std::string joint_name;                  ///< 关节名。
    double simulation_time_s{0.0};           ///< 自控制起始的仿真时间，s。
    double theoretical_angle_rad{0.0};       ///< 理论角度 theta(t)，rad。
    double measured_angle_rad{0.0};          ///< 实测关节角度，rad。
    double theoretical_velocity_radps{0.0};  ///< 理论角速度，rad/s。
    double measured_velocity_radps{0.0};     ///< 实测角速度，rad/s。
    double phase_error_rad{0.0};             ///< 有界相位误差，rad。
    std::vector<RotorLinkPose> links;        ///< 装甲板/符叶等子链路世界位姿。
  };

  /**
   * @brief 校验单个转子配置；非法模式/方向/非有限值抛 invalid_argument。
   * @param[in] spec 待校验的转子配置。
   */
  void validateRotorSpec(const RotorSpec& spec);

  /**
   * @brief 按解析运动公式求理论角度与角速度。
   * @param[in] spec 已配置的转子参数。
   * @param[in] elapsed_s 自控制起始的仿真时间，s，必须为有限值。
   * @return theta(t) 与 omega(t)；大符按
   *         theta = theta0 + s * [b*t + a/k*(cos(phi)-cos(k*t+phi))] 积分。
   * @throws std::invalid_argument 非有限时间或大符参数非法。
   */
  RotorSetpoint evaluateRotor(const RotorSpec& spec, double elapsed_s);

  /**
   * @brief Gazebo System：按速度前馈 + 有界相位比例闭环驱动旋转关节。
   * @note 只在首次绑定时初始化一次相位，避免 SDF 初始姿态与控制器重复施加
   *       相位。PreUpdate 写关节速度命令，PostUpdate 记录理论/实测角度速度
   *       及每个装甲板/符叶的实际世界位姿；全部调用在仿真线程。
   */
  class RotorControl {
  public:
    /// @brief 保存并校验配置；非法配置抛 invalid_argument。
    explicit RotorControl(std::vector<RotorSpec> rotors);
    ~RotorControl();
    RotorControl(const RotorControl&) = delete;
    RotorControl& operator=(const RotorControl&) = delete;
    /// @brief 清空绑定与积分状态，下一步重新绑定；保留配置。
    void reset();
    /// @brief 返回最近一次 PostUpdate 记录的理论/实测反馈副本。
    std::vector<RotorFeedback> feedback() const;
    /// @brief 返回可加入 Gazebo Sim Server 的内部 System 不透明句柄。
    /// @note 仅 GazeboSim 使用；调用方转换为 gz::sim::System。
    std::shared_ptr<void> systemHandle() const;

  private:
    struct Impl;
    std::shared_ptr<Impl> impl_;
  };
}  // namespace pure::simulation
