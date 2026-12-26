#pragma once

#include <optional>

#include "data/autoaim_ds.hpp"
#include "data/nav_ds.hpp"
#include "simulation/simulation.hpp"

namespace pure::simulation {
  /// @brief 单次雷达扫描的来源信息，用于识别重复 GPU 帧。
  struct LidarScanMeta {
    bool from_gpu{false};              ///< 是否来自渲染 GPU 雷达。
    double source_time_s{0.0};         ///< 原始 Gazebo 消息时间戳，s。
    std::uint64_t source_sequence{0};  ///< 接收回调递增序号，0 表示无。
    bool instantaneous_scan{true};     ///< 是否为瞬时快照扫描。
    double subscan_time_bias_s{0.0};   ///< 子扫描合成时间偏置，s；瞬时为 0。
    bool local_frame{false};           ///< 输出点云是否位于雷达局部坐标系。
  };

  /// @brief 独立于导航状态的底盘/云台物理反馈，用于控制诊断。
  struct RobotControlState {
    std::vector<std::pair<std::string, core::Pose3D>>
        frames;                    ///< 实际物理坐标及投影/参考坐标的世界位姿。
    std::string chassis_link;      ///< 实际受控 link 名。
    std::string canonical_link;    ///< 模型 canonical link 名，仅用于诊断。
    double gimbal_yaw_rad{0};      ///< 云台相对底盘的 yaw 关节角，rad。
    double gimbal_pitch_rad{0};    ///< 云台 pitch 关节角，rad。
    double gimbal_yaw_vel_rps{0};  ///< 大 Yaw 关节角速度，rad/s。
    double gimbal_pitch_vel_rps{0};      ///< Pitch 关节角速度，rad/s。
    double gimbal_roll_rad{0};           ///< Roll 关节角，rad（四轴夹具）。
    double gimbal_roll_vel_rps{0};       ///< Roll 关节角速度，rad/s。
    double gimbal_small_yaw_rad{0};      ///< 小 Yaw 关节角，rad（四轴夹具）。
    double gimbal_small_yaw_vel_rps{0};  ///< 小 Yaw 关节角速度，rad/s。
    bool has_roll{false};                ///< 模型存在 Roll 关节。
    bool has_small_yaw{false};           ///< 模型存在小 Yaw 关节。
    core::Pose3D lidar_imu_pose;  ///< front_mid360_imu 世界位姿（含安装偏移）。
    core::Vec3d lidar_imu_linear_velocity{
        core::Vec3d::Zero()};  ///< 雷达 IMU 原点世界线速度，m/s。
    core::Vec3d lidar_imu_angular_velocity{
        core::Vec3d::Zero()};  ///< 雷达 IMU 世界角速度，rad/s。
    core::Quaterniond lidar_imu_orientation{
        core::Quaterniond::Identity()};  ///< 雷达刚体 IMU 世界姿态。
    core::Quaterniond chassis_imu_orientation{
        core::Quaterniond::Identity()};  ///< 底盘 IMU 世界姿态。
    core::Vec3d chassis_imu_angular_velocity{
        core::Vec3d::Zero()};   ///< 底盘 IMU 角速度（IMU 系），rad/s。
    bool has_lidar_imu{false};  ///< 存在可用的 front_mid360 刚体 IMU。
    core::Vec3d chassis_force{core::Vec3d::Zero()};  ///< 底盘坐标系驱动力，N。
    double chassis_torque_nm{0};  ///< 底盘 yaw 驱动力矩，N·m。
  };
  /**
   * @brief 进程内 Gazebo Sim 8 同步仿真产品，所有方法由同一线程串行调用。
   * @note
   * 底盘速度环对指定 chassis link 施力，云台独立关节伺服。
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

    /// @brief 设置独立云台相对角度目标，单位 rad；pitch 限制为模型关节范围。
    void setGimbal(double yaw_rad, double pitch_rad);
    /// @brief 开启云台世界系航向保持（小陀螺时以 1 kHz 前馈反旋稳像）。
    void setGimbalWorldYawHold(double world_yaw_rad, double pitch_rad,
                               double max_joint_rate_rps = 12.0);
    /// @brief 返回底盘/云台最近物理反馈；初始化前抛 logic_error。
    RobotControlState controlState() const;
    /// @brief 按传感器键读取仿真 IMU
    /// 样本（lidar_imu/chassis_imu），按时间递增。
    /// @param[in] sensor_key "lidar_imu"（别名 front_mid360_imu）或
    /// "chassis_imu"。
    /// @return 最近约 2 s 的 IMU 样本副本；未知键返回空。
    std::vector<core::ImuSample> imuSamples(
        const std::string& sensor_key = "lidar_imu") const;
    /**
     * @brief 输出雷达局部坐标系原始扫描，不使用世界真值投影点云。
     * @param[in] header 应用层采样时间与会话；输出 header.frame 固定为 kLidar。
     * @param[out] meta 可选扫描来源与瞬时/局部系诊断。
     * @return 完整本地扫描；GPU 帧缺失/过期或参数非法时返回空。
     * @note GPU 路径直接把 LaserScan 球坐标转为雷达局部笛卡尔点；CPU 回退
     *       通过静态 SDF
     * 射线求交后在雷达局部系按方向×距离输出，不泄露世界位姿。
     */
    std::optional<core::LidarScan> rawScan(const core::DataHeader& header,
                                           LidarScanMeta* meta = nullptr) const;
    /// @brief 设置四轴测试夹具四关节目标角，rad；不存在的轴忽略。
    void setFourAxisGimbal(double big_yaw_rad, double roll_rad,
                           double small_yaw_rad, double pitch_rad);
    /// @brief 返回 ScenarioControl 记录的目标物理真值；未配置时为空。
    std::vector<ActorTruth> actorTruth() const;
    /// @brief 返回物理旋转关节的理论/实测角度、速度及子链路位姿。
    std::vector<RotorFeedback> rotorFeedback() const;

    /** @brief 最近的真实 Gazebo 相机帧；无渲染、无帧或超过 0.3 s 返回空。
     * @param header 主机时间和会话；输出采用 Camera 系并保留传感器帧序号。
     */
    std::optional<core::Image> camera(const core::DataHeader& header) const;
    /// @brief 当前是否启用了真实渲染传感器。
    bool rendersSensors() const noexcept;
    /// @brief 返回构造时校验过的配置快照，用于诊断输出。
    const GazeboSimConfig& config() const noexcept;
    /// @brief 返回世界模型中首个相机传感器的水平视场角，rad。
    double cameraHorizontalFovRad() const noexcept;
    /**
     * @brief 用静态 SDF 碰撞几何射线生成瞬时三维雷达扫描，坐标为世界 Map 系。
     * @param header 主机单调时间和会话，frame 必须为 Map。
     * @param nonstatic_returns 可选动态回波输出；CPU 静态 SDF 射线不产生动态
     *        回波，因此成功路径返回 complete 空集；渲染传感器路径无法区分
     *        静态与动态回波，返回的 complete 为 false。
     * @note 360 方位 × 16 俯仰通道，0.4–20 m；优先使用配置 lidar_link
     * 的物理位姿，未指定时挂载在 base 上方 0.35 m。
     *       无滚动扫描畸变或随机噪声，仅仿真线程调用。
     */
    core::PointCloudMap lidar(const core::DataHeader& header,
                              core::PointCloudMap* nonstatic_returns = nullptr,
                              LidarScanMeta* meta = nullptr) const;
    /**
     * @brief 在场地碰撞包围盒内用竖直射线查询 0.2 m 地形真值。
     * @param header 主机时间、会话和 Map 参考系。
     * @note 覆盖范围由物理几何确定，单轴最多 1024 格；法向识别连续坡面，坡度
     * >0.15 rad、未知和洞口均不直接放行。
     * 明确属于仿真真值适配，不能替代实车地形估计。
     */
    core::TerrainMap terrainTruth(const core::DataHeader& header) const;

  private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
  };
  /// @brief 为每次创建提供独立 Gazebo Sim 产品的类型化工厂。
  using GazeboSimFactory = core::SimulationFactory<GazeboSim>;
}  // namespace pure::simulation
