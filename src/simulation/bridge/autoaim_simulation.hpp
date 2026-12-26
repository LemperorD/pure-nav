#pragma once

#include <filesystem>
#include <memory>
#include <string>

#include "data/autoaim_ds.hpp"
#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"

namespace pure::simulation {
  struct AutoAimSimulationConfig {
    core::Vec3d target_offset_m{3, .3, .2};
    double lateral_amplitude_m{.6}, vertical_amplitude_m{.1}, period_s{8};
    double dropout_start_s{0}, dropout_duration_s{0};
    double target_width_m{.135}, target_height_m{.055};
    bool lidar_assist{false};         ///< 虚拟相机模式下馈送模拟雷达动态航迹。
    double lidar_noise_m{0.0};        ///< 模拟雷达点簇位置噪声标准差，m。
    double lidar_delay_s{0.0};        ///< 模拟雷达跟踪延迟，s。
    bool vision_enabled{false};       ///< 启用 vision_rendered 真实视觉管线。
    std::string source{"synthetic"};  ///< rendered / synthetic。
    std::string detector{
        "color_detector"};        ///< armor_network / color_detector。
    std::string mode{"vehicle"};  ///< vehicle/outpost/rune_small/rune_large。
    std::string enemy_team{"blue"};        ///< red / blue。
    bool publish_raw_image{true};          ///< 无检测仍发布原始相机图像。
    bool publish_overlay{true};            ///< 发布叠加诊断。
    double max_frame_age_ms{150.0};        ///< 相机帧最大年龄，ms。
    double startup_timeout_s{10.0};        ///< 首帧墙钟超时，s。
    bool allow_synthetic_fallback{false};  ///< 禁止自动合成降级。
    std::filesystem::path diagnostic_log;  ///< 可选逐帧 JSONL 诊断日志。
  };
  // 仅加载场景参数，不初始化物理或算法。
  AutoAimSimulationConfig loadAutoAimSimulationConfig(
      const std::filesystem::path& path);

  // 理想针孔相机 + 现有算法 + 真实物理关节；所有调用在仿真线程。
  class AutoAimSimulation {
  public:
    AutoAimSimulation(AutoAimSimulationConfig config, GazeboSim& sim,
                      std::filesystem::path snapshot);
    ~AutoAimSimulation();
    void update(const core::DataHeader& header);
    void stop(const core::DataHeader& header);
    std::size_t validSolutions() const;
    double angularError() const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
}  // namespace pure::simulation
