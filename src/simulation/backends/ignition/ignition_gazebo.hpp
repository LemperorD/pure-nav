#pragma once

#include "simulation/simulation.hpp"

namespace pure::simulation {
  /// @brief 进程内 Ignition Gazebo 6 / Fortress 同步仿真。
  /// @note 同一线程串行调用；直接设置 chassis link 的车体系速度，适合运动学
  /// 验证，不包含轮胎/电机控制、雷达、地形或云台扩展接口。
  class IgnitionGazebo final : public core::ISimulation {
  public:
    explicit IgnitionGazebo(IgnitionGazeboConfig config);
    ~IgnitionGazebo() override;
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
  using IgnitionGazeboFactory = core::SimulationFactory<IgnitionGazebo>;
}  // namespace pure::simulation
