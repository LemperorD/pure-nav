#pragma once

#include "data/nav_ds.hpp"
#include "simulation/simulation.hpp"

namespace pure::simulation {
  /**
   * @brief 进程内 MuJoCo 同步仿真产品，所有方法由同一线程串行调用。
   * @note
   * 底盘是带自由关节的刚体，setVelocity 直接注入车体系线/角速度（运动学验证），
   * 不模拟轮胎/电机或地面接触。lidar 与 terrainTruth 使用 mj_ray 对静态场地
   * 网格做 CPU 射线查询；机器人自身几何通过 bodyexclude 排除，不产生自回波。
   */
  class MujocoSim final : public core::ISimulation {
  public:
    /// @brief 保存并校验配置，init 前不加载 MJCF。
    explicit MujocoSim(MujocoConfig config);
    ~MujocoSim() override;
    /// @brief 加载或重置 MJCF 世界并推进首步建立反馈；失败抛异常。
    void init() override;
    /// @brief 物理推进频率，单位 Hz，等于 1 / step_size_s。
    double getFreq() const noexcept override;
    /// @brief 返回 MuJoCo 后端类型。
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
    /// @brief 设置车体系线/角速度目标，单位 m/s、rad/s；拒绝非有限值。
    void setVelocity(const core::Vec3d& linear,
                     const core::Vec3d& angular) override;

    /**
     * @brief 用 mj_ray 生成瞬时三维雷达扫描，坐标为世界 Map 系。
     * @param header 主机单调时间和会话，frame 必须为 Map。
     * @note 360 方位 × 16 俯仰通道，0.4–20 m；扫描原点为 MJCF 中 lidar site
     *       在底盘系的位置（缺省 0,0,0.35），方向在底盘系中表达。
     *       无滚动扫描畸变或随机噪声，仅仿真线程调用。
     */
    core::PointCloudMap lidar(
        const core::DataHeader& header,
        core::PointCloudMap* nonstatic_returns = nullptr) const;
    /**
     * @brief 在场地碰撞包围盒内用竖直 mj_ray 查询 0.2 m 地形真值。
     * @param header 主机时间、会话和 Map 参考系。
     * @note 覆盖范围由静态网格包围盒确定，单轴最多 1024 格；坡度 >0.15 rad
     *       阻塞。明确属于仿真真值适配，不能替代实车地形估计。
     */
    core::TerrainMap terrainTruth(const core::DataHeader& header) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  /// @brief 为每次创建提供独立 MuJoCo 产品的类型化工厂。
  using MujocoFactory = core::SimulationFactory<MujocoSim>;
}  // namespace pure::simulation
