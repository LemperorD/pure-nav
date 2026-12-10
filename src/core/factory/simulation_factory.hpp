#pragma once

#include "data/simulation_ds.hpp"
#include "factory/abstract.hpp"

namespace pure::core {
  /// @brief 同步仿真产品的物理引擎后端。
  enum class SimulationBackend : std::uint8_t {
    kGazeboClassic, kGazeboSim, kIgnitionGazebo, kMujoco
  };

  /// @brief 同步仿真产品，所有方法由同一装配/调度线程串行调用。
  class ISimulation : public IProduct {
  public:
    virtual SimulationBackend backend() const noexcept = 0;
    /// @brief init 加载并重置世界；start 允许推进，重复调用保持运行。
    virtual void start() = 0;
    /// @brief 暂停推进并清除速度命令；可重复调用。
    virtual void stop() noexcept = 0;
    virtual bool running() const noexcept = 0;
    /// @brief 推进一个物理步并返回真值；未运行时抛 logic_error。
    virtual SimulationState step() = 0;
    /// @brief 读取真值；init 之前抛 logic_error。
    virtual SimulationState state() const = 0;
    /// @brief 设置持续的车体系线/角速度目标；stop/init 清除，数值须有限。
    virtual void setVelocity(const Vec3d& linear, const Vec3d& angular) = 0;
  };

  class ISimulationFactory : public ITypedFactory<ISimulation> {};

  template <typename Product>
  using SimulationFactory = ConcreteFactory<Product, ISimulationFactory>;
}  // namespace pure::core
