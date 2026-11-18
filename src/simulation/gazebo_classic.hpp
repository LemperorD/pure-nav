#pragma once

#include "simulation.hpp"

namespace pure::simulation {
  /// @brief 进程内无 GUI Gazebo Classic 11 产品；每进程仅能初始化一个实例。
  /// @note 直接施加模型速度，适合运动学验证，不模拟电机/轮胎控制器。
  class GazeboClassic final : public core::ISimulation {
   public:
    explicit GazeboClassic(GazeboClassicConfig config);
    ~GazeboClassic() override;
    void init() override;
    double getFreq() const noexcept override;
    core::SimulationBackend backend() const noexcept override;
    void start() override;
    void stop() noexcept override;
    bool running() const noexcept override;
    core::SimulationState step() override;
    core::SimulationState state() const override;
    void setVelocity(const core::Vec3d& linear,
                     const core::Vec3d& angular) override;

   private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  using GazeboClassicFactory = core::SimulationFactory<GazeboClassic>;
}  // namespace pure::simulation
