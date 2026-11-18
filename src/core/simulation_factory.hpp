#pragma once

#include "abstract.hpp"
#include "type_alias.hpp"

namespace pure::core {
  enum class SimulationBackend : std::uint8_t { kGazeboClassic };

  /// @brief 仿真真值，时间独立于主机时钟，不可直接作导航消息时间戳。
  struct SimulationState {
    double time_s{0};  ///< 仿真世界时间，s。
    Pose3D pose;       ///< 模型在世界系中的位姿。
    Vec3d linear_velocity{Vec3d::Zero()};   ///< 世界系速度，m/s。
    Vec3d angular_velocity{Vec3d::Zero()};  ///< 世界系角速度，rad/s。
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
