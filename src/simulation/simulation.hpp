#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "backends/gazebo_sim/rotor_control.hpp"
#include "backends/gazebo_sim/scenario_control.hpp"
#include "factory/simulation_factory.hpp"

namespace pure::simulation {
  /// @brief Gazebo 后端共用的同步仿真配置。
  struct SimulationConfig {
    std::filesystem::path world;  ///< 解析后的世界 SDF 文件路径。
    std::string model{"robot"};   ///< 被控制的模型名称。
    double step_size_s{0.001};    ///< 物理步长，单位秒。
    std::string backend{
        "gazebo_classic"};      ///< gazebo_classic、gazebosim 或 ignition。
    double base_height_m{.15};  ///< 模型原点到足底的垂直距离，单位 m。
    std::string chassis_link{
        "chassis"};              ///< 受控底盘 link 名，不隐式选取云台。
    bool render_sensors{false};  ///< 启用 GPU 雷达/相机，需要 Ogre2 渲染环境。
    std::string lidar_link;  ///< Gazebo Sim 扫描原点 link；空时使用虚拟挂载。
    std::string lidar_mount{"chassis"};  ///< 雷达物理挂载：chassis | gimbal。
    std::string lidar_scan_pattern{
        "non_repetitive"};  ///< Mid-360 扫描模式：non_repetitive | repetitive。
    std::filesystem::path
        vehicle_frames;  ///< 可选 SDF 一致的整车标定 YAML 路径。
    double length_m{.5};
    double width_m{.4};
    double height_m{.3};
    double max_yaw_rate_rps{
        8.0};                 ///< 仿真底盘最大角速度上限（含小陀螺），rad/s。
    ScenarioConfig scenario;  ///< 可选动态目标场景；默认关闭兼容旧配置。
    std::vector<RotorSpec> rotors;  ///< 可选物理关节旋转目标（前哨/能量机关）。
  };

  using GazeboClassicConfig = SimulationConfig;
  using GazeboSimConfig = SimulationConfig;
  using IgnitionGazeboConfig = SimulationConfig;
  using MujocoConfig = SimulationConfig;

  /// @brief 默认原场地 Gazebo Sim 配置的绝对路径。
  std::filesystem::path defaultConfigPath();
  /// @brief 严格校验配置及世界文件路径，不初始化 Gazebo。
  GazeboClassicConfig loadConfig(
      const std::filesystem::path& path = defaultConfigPath());
  /// @brief 校验世界文件、模型名、步长和足底偏移；不加载物理世界。
  void validateConfig(const GazeboClassicConfig& config);
  /// @brief 当前构建是否包含 Gazebo Sim SDK。
  bool gazeboSimAvailable() noexcept;
  /// @brief 当前构建是否包含 Ignition Gazebo 6 (Fortress) SDK。
  bool ignitionGazeboAvailable() noexcept;
  bool gazeboClassicAvailable() noexcept;
  /// @brief 当前构建是否包含 MuJoCo SDK。
  bool mujocoAvailable() noexcept;
  /// @brief 从已校验的配置快照创建原生仿真工厂。
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const SimulationConfig& config);
  std::unique_ptr<core::ISimulationFactory> makeFactory(
      const std::filesystem::path& path = defaultConfigPath());
}  // namespace pure::simulation
