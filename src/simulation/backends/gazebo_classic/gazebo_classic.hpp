#pragma once

#include "data/nav_ds.hpp"
#include "simulation/simulation.hpp"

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

    /**
     * @brief 用 Classic 物理射线生成瞬时三维雷达扫描，坐标为世界 Map 系。
     * @param header 主机单调时间和会话，frame 必须为 Map。
     * @note 360 方位 × 16 俯仰通道，0.4–20 m；挂载在 base 上方 0.35 m。
     *       无滚动扫描畸变或随机噪声，仅仿真线程调用。
     */
    core::PointCloudMap lidar(const core::DataHeader& header) const;
    /**
     * @brief 在固定 [-8,8)² 区域用竖直物理射线查询 0.2 m 地形真值。
     * @param header 主机时间、会话和 Map 参考系。
     * @note 面向平地测试场；高差 >0.08 m、坡度 >0.15 rad 或未知均阻塞。
     *       明确属于仿真真值适配，不能替代实车地形估计。
     */
    core::TerrainMap terrainTruth(const core::DataHeader& header) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  using GazeboClassicFactory = core::SimulationFactory<GazeboClassic>;
}  // namespace pure::simulation
