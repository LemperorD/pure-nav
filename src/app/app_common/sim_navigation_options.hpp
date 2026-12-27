#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>

#include "data/nav_ds.hpp"
#include "perception/terrain/dynamic_pipeline.hpp"
#include "recording/auto_recorder.hpp"
#include "simulation/bridge/motion_schedule.hpp"
#include "simulation/simulation.hpp"

namespace pure::app {
  /** @brief 仿真导航应用的完整运行配置，优先来自 YAML，再叠加可选命令行覆盖。
   */
  struct SimNavigationOptions {
    std::filesystem::path config_path;
    std::filesystem::path snapshot;
    std::filesystem::path autoaim_config;
    std::filesystem::path autoaim_snapshot;
    std::filesystem::path autoaim_log;
    std::filesystem::path log_dir;
    simulation::SimulationConfig sim_config;
    common::recording::Options record_options;
    std::string planner_name{"grid_esdf_ego"};
    std::string controller_name{"mpc"};
    std::string tracker_input{"full"};
    std::string spin_schedule_spec;
    simulation::MotionSchedule motion_schedule;
    std::string capture_directory;
    std::string capture_label{"capture"};
    std::string ego_pattern{"none"};
    std::string dynamic_config_path;
    std::string dynamic_mode{"cluster_tracker"};
    std::string localization_mode{"truth"};
    std::string mcu_profile{"si_contract"};
    std::string mount_log_path;
    std::string gimbal_mode{"hold"};
    double mcu_delay_ms{0.0};
    double mcu_jitter_ms{0.0};
    double mcu_drop_rate{0.0};
    double mcu_reorder_rate{0.0};
    double mcu_zero_bias_deg{0.0};
    double mcu_disconnect_at_s{-1.0};
    double mcu_uncertainty_ms{5.0};
    double mount_switch_at_s{-1.0};
    double ego_stop_at_s{-1.0};
    double lio_scan_period_ms{50.0};
    double lio_imu_history_ms{500.0};
    double scan_time_bias_ms{0.0};
    int lio_point_stride{1};
    double gimbal_sweep_amplitude_rad{0.6};
    double gimbal_sweep_frequency_hz{0.25};
    double lidar_noise_m{0.0};
    std::uint64_t seed{20261226};
    bool drive_from_mcu{false};
    double ego_speed{0.08};
    double capture_warmup_s{0.0};
    double ego_radius_m{1.2};
    std::optional<double> max_yaw_rate_override;
    core::ChassisMotion motion;
    double duration{0.0};
    bool trace{false};
    bool trace_poses{false};
    bool render_sensors{false};
    bool camera_smoke{false};
    int settle_steps{1000};
    bool fast{false};
    bool check{false};
    bool require_arrival{false};
    bool has_goal{false};
    bool profile{false};
    bool help{false};
    core::Vec3d target{core::Vec3d::Zero()};
  };

  /**
   * @brief 加载仿真配置 YAML（含可选 runtime 段）并应用命令行覆盖与参数校验。
   * @param[in] argc 命令行参数个数。
   * @param[in] argv 命令行参数数组。
   * @param[in] default_config 默认仿真场景配置文件路径。
   * @param[in] default_snapshot 默认调试快照输出路径。
   * @return 校验后的完整运行选项；若请求 --help 则 help=true。
   */
  SimNavigationOptions loadSimNavigationOptions(
      int argc, char** argv, const std::filesystem::path& default_config,
      const std::filesystem::path& default_snapshot);

  /** @brief 将字符串动态障碍模式转换为管线分割枚举。 */
  perception::MotionSegmentationMode parseDynamicMode(const std::string& mode);
}  // namespace pure::app
