#pragma once

#include "data/nav_ds.hpp"
#include "simulation.hpp"

namespace pure::simulation {
  /**
   * @brief 进程内 Gazebo Sim 8 同步仿真产品，所有方法由同一线程串行调用。
   * @note
   * 直接施加模型速度，不模拟电机/轮胎控制器；感知支持静态网格、盒体和平面。
   */
  class GazeboSim final : public core::ISimulation {
  public:
    /// @brief 保存并校验配置，init 前不加载世界。
    explicit GazeboSim(GazeboSimConfig config);
    ~GazeboSim() override;
    /// @brief 加载或重置世界，推进一步创建实体；缺少 SDK 或不支持的几何抛异常。
    void init() override;
    /// @brief 物理推进频率，单位 Hz。
    double getFreq() const noexcept override;
    /// @brief 返回 Gazebo Sim 后端类型。
    core::SimulationBackend backend() const noexcept override;
    /// @brief 允许同步推进；须先 init。
    void start() override;
    /// @brief 停止推进并清除速度目标，可重复调用。
    void stop() noexcept override;
    /// @brief 是否允许调用 step。
    bool running() const noexcept override;
    /// @brief 推进一步并读取真值；未启动时抛 logic_error。
    core::SimulationState step() override;
    /// @brief 读取最近真值；未初始化时抛 logic_error。
    core::SimulationState state() const override;
    /// @brief 设置车体系速度目标，单位 m/s、rad/s；拒绝非有限值。
    void setVelocity(const core::Vec3d& linear,
                     const core::Vec3d& angular) override;

    /**
     * @brief 用静态 SDF 碰撞几何射线生成瞬时三维雷达扫描，坐标为世界 Map 系。
     * @param header 主机单调时间和会话，frame 必须为 Map。
     * @note 360 方位 × 16 俯仰通道，0.4–20 m；优先使用配置 lidar_link
     * 的物理位姿，未指定时挂载在 base 上方 0.35 m。
     *       无滚动扫描畸变或随机噪声，仅仿真线程调用。
     */
    core::PointCloudMap lidar(const core::DataHeader& header) const;
    /**
     * @brief 在场地碰撞包围盒内用竖直射线查询 0.2 m 地形真值。
     * @param header 主机时间、会话和 Map 参考系。
     * @note 覆盖范围由物理几何确定，单轴最多 1024 格；高差 >0.08 m、坡度 >0.15
     * rad 或未知均阻塞。 明确属于仿真真值适配，不能替代实车地形估计。
     */
    core::TerrainMap terrainTruth(const core::DataHeader& header) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  /// @brief 为每次创建提供独立 Gazebo Sim 产品的类型化工厂。
  using GazeboSimFactory = core::SimulationFactory<GazeboSim>;
}  // namespace pure::simulation
