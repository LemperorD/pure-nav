#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

#include "geometry/vehicle_frame_state.hpp"
#include "nav_common/runtime/navigation_backend.hpp"
#include "sentry_protocol.hpp"

namespace pure::app {
  /// @brief 标定版本/设备匹配标识，用于切换时的安全校验。
  using CalibrationId = std::uint64_t;

  /**
   * @brief 从 YAML 加载并严格校验整车标定。
   * @param[in] path vehicle_frames.yaml 路径。
   * @return 通过 validateVehicleCalibration 校验的标定。
   * @throws std::invalid_argument 配置缺失、键非法、数值非法或校验失败。
   */
  common::VehicleCalibration loadVehicleCalibration(
      const std::filesystem::path& path);

  /**
   * @brief 将 LIO 的 IMU 跟踪位姿与速度恢复到底盘系。
   * @param[in,out] state 输入为 T_WI、v_WI^W、omega_WI^I；成功时原地变换为
   *                      T_WB、v_WB^W、omega_WB^B 并设置 tracked_frame=kBase。
   * @param[in] transform 同一时刻的 T_IB、r_dot^I、omega_IB^I 与有效期。
   * @return 变换有效且应用成功返回 true；否则置 kLost、截断有效期并返回 false。
   * @note 公式：
   *       v_WB^W = v_WI^W + R_WI (omega_WI^I x r + r_dot^I)
   *       omega_WB^B = R_IB^T (omega_WI^I + omega_IB^I)
   */
  bool applyTrackingFromBase(core::NavigationState& state,
                             const TrackingFromBase& transform);

  /**
   * @brief 由 VehicleFrameState 生成 TrackingFromBase 并封装底盘命令。
   * @note 定位线程按精确时间戳采样，支持可选等待下一条反馈；控制线程使用
   *       最近新鲜反馈并检查 monitor_only、超时与角度误差预算。
   */
  class VehicleAdapter {
  public:
    /**
     * @brief 使用共享帧状态与独立命令标定构造适配器。
     * @param[in] frames 整车帧状态维护器，调用方保证生命周期。
     * @param[in] calibration 命令标定与默认构型。
     */
    VehicleAdapter(std::shared_ptr<common::VehicleFrameState> frames,
                   common::VehicleCalibration calibration);
    /// @brief 使用帧状态内置标定构造适配器。
    explicit VehicleAdapter(std::shared_ptr<common::VehicleFrameState> frames);

    /**
     * @brief 生成指定时刻与挂载构型的 TrackingFromBase。
     * @param[in] stamp_ns 目标时刻，ns。
     * @param[in] mount 雷达挂载构型。
     * @return 有效变换；样本缺失/超时/等待失败时返回无效变换（有效期为
     *         stamp_ns - 1 且位置非有限）。
     */
    TrackingFromBase trackingFromBase(core::Timestamp stamp_ns,
                                      LidarMount mount) const;

    /**
     * @brief 检查安全条件并填充 77 字节下行包底盘速度字段。
     * @param[in] command 控制器输出的底盘 FLU 速度命令。
     * @param[in] now_ns 当前控制时刻，ns。
     * @param[in,out] packet 目标下行包；失败时速度字段全部清零。
     * @return 命令被允许发送并已填充时返回 true；monitor_only、反馈不新鲜、
     *         角度误差超预算或命令无效时返回 false。
     */
    bool fillChassisCommand(const core::ChassisCommand& command,
                            core::Timestamp now_ns,
                            driver::SentrySendPacket& packet) const;

    /// @brief 设置默认挂载构型（用于命令变换的实时大 Yaw 角）。
    void setMount(LidarMount mount) noexcept;
    /// @brief 返回当前默认挂载构型。
    LidarMount mount() const noexcept;

  private:
    std::shared_ptr<common::VehicleFrameState> frames_;
    common::VehicleCalibration calibration_;
    LidarMount mount_{LidarMount::kChassis};
  };

  /// @brief 运行时挂载安全切换状态机的状态。
  enum class MountSwitchState : std::uint8_t {
    kReady,               ///< 当前挂载有效且可运动。
    kStopping,            ///< 已请求切换，等待静止。
    kValidating,          ///< 静止满足，校验标定与设备匹配。
    kReinitializing,      ///< 递增会话、重置历史并重建定位。
    kWaitingForTracking,  ///< 等待新会话定位有效。
    kFailed,              ///< 切换失败，需显式恢复请求。
  };

  /// @brief 挂载切换安全阈值。
  struct MountSwitchConfig {
    double max_linear_speed_mps{0.02};             ///< 平移静止阈值，m/s。
    double max_angular_speed_rps{0.05};            ///< 角速度静止阈值，rad/s。
    double stillness_s{0.5};                       ///< 连续静止要求，s。
    std::int64_t tracking_timeout_ns{1000000000};  ///< 等定位超时，ns。
  };

  /// @brief 单次 request/update 的状态机结果与副作用提示。
  struct MountSwitchResult {
    bool accepted{false};        ///< 本次请求或推进被接受。
    bool changed{false};         ///< 切换已完成并进入 kReady。
    bool cancel_command{false};  ///< 下一控制周期必须输出零速。
    bool reset_history{false};   ///< 必须重置 TransformHistory/帧状态与 LIO。
    std::uint64_t session{0};    ///< 新会话编号（完成/重建时）。
    MountSwitchState state{MountSwitchState::kReady};  ///< 更新后状态。
    std::string reason;                                ///< 拒绝或失败原因。
  };

  /**
   * @brief 运行时静态安全切换状态机。
   * @note 只有在平移 < 0.02 m/s、角速度 < 0.05 rad/s 连续静止 >= 0.5 s
   *       且标定匹配后才允许切换；重建时递增 session 并要求调用方重置反馈历史。
   */
  class MountCoordinator {
  public:
    /// @brief 构造状态机，默认初始构型为 chassis。
    explicit MountCoordinator(
        MountSwitchConfig config = {},
        std::optional<LidarMount> initial_mount = std::nullopt);

    /**
     * @brief 请求切换到目标挂载构型。
     * @param[in] mount 目标挂载。
     * @param[in] calibration_id 目标标定/设备标识。
     * @return 请求结果；非 kReady/kFailed 状态或目标与当前相同时拒绝。
     */
    MountSwitchResult request(LidarMount mount, CalibrationId calibration_id);

    /**
     * @brief 推进切换状态机。
     * @param[in] now_ns 当前时刻，ns。
     * @param[in] linear_speed_mps 当前底盘平移速度范数，m/s。
     * @param[in] angular_speed_rps 当前底盘角速度范数，rad/s。
     * @param[in] calibration_matches 标定/设备是否匹配。
     * @param[in] tracking_valid 新会话定位是否有效。
     * @return 状态推进结果及需执行的副作用标志。
     */
    MountSwitchResult update(core::Timestamp now_ns, double linear_speed_mps,
                             double angular_speed_rps, bool calibration_matches,
                             bool tracking_valid);

    /// @brief 返回当前状态。
    MountSwitchState state() const noexcept {
      return state_;
    }
    /// @brief 返回当前生效挂载。
    LidarMount activeMount() const noexcept {
      return active_mount_;
    }
    /// @brief 返回待切换挂载；无待切换时返回空。
    std::optional<LidarMount> pendingMount() const noexcept {
      return pending_mount_;
    }
    /// @brief 返回当前会话编号。
    std::uint64_t session() const noexcept {
      return session_;
    }
    /// @brief 返回当前生效标定标识。
    CalibrationId activeCalibration() const noexcept {
      return active_calibration_;
    }
    /// @brief 重置状态机到初始挂载和零会话。
    void reset();

  private:
    MountSwitchConfig config_;
    MountSwitchState state_{MountSwitchState::kReady};
    LidarMount active_mount_{LidarMount::kChassis};
    std::optional<LidarMount> pending_mount_;
    CalibrationId active_calibration_{0};
    CalibrationId pending_calibration_{0};
    std::uint64_t session_{0};
    core::Timestamp stillness_start_ns_{0};
    core::Timestamp waiting_start_ns_{0};
    bool stillness_started_{false};
  };
}  // namespace pure::app
