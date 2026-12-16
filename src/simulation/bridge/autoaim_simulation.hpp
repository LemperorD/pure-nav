#pragma once

#include <filesystem>
#include <memory>

#include "data/autoaim_ds.hpp"
#include "simulation/backends/gazebo_sim/gazebo_sim.hpp"

namespace pure::simulation {
  struct AutoAimSimulationConfig {
    core::Vec3d target_offset_m{3, .3, .2};
    double lateral_amplitude_m{.6}, vertical_amplitude_m{.1}, period_s{8};
    double dropout_start_s{0}, dropout_duration_s{0};
    double target_width_m{.135}, target_height_m{.055};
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
