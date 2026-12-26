#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <random>
#include <string>

#include "geometry/vehicle_frame_state.hpp"
#include "sentry_feedback.hpp"
#include "sentry_protocol.hpp"

namespace pure::simulation {
  /// @brief 仿真侧 Gazebo 关节实际读数（位置与速度）。
  struct JointReadback {
    common::JointSample yaw_big;  ///< gimbal_yaw / gimbal_big_yaw 关节。
    common::JointSample roll;     ///< gimbal_roll 关节；双轴模型固定为 0。
    common::JointSample
        yaw_small;              ///< gimbal_small_yaw 关节；双轴模型固定为 0。
    common::JointSample pitch;  ///< gimbal_pitch 关节。
  };

  /// @brief 仿真侧独立底盘 IMU 读数（不是雷达刚体 IMU）。
  struct ImuReadback {
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};
  };

  /// @brief SimMcu 下行解码命令与固件画像诊断字段。
  struct DecodedSimMcuCommand {
    core::Vec3d linear{core::Vec3d::Zero()};  ///< 底盘 FLU 线速度，m/s。
    double yaw_rate_rps{0.0};                 ///< 底盘 FLU yaw 角速度，rad/s。
    bool valid{false};                        ///< 帧合法且解码成功。
    bool crc_ok{false};  ///< 77 字节帧头/长度/CRC 校验通过。
    /// 以下字段用于回归比较 si_contract 与 firmware_snapshot 断点。
    bool board1_auto_aim_flag{false};          ///< Board1 0x11F AutoAimFlag。
    bool board1_total_or_partial_flag{false};  ///< Board1 0x11F 完全/部分标志。
    bool board2_full_auto_branch{false};       ///< Board2 是否进入全自动分支。
    bool fallback_branch_used{false};          ///< 是否走旧 `-vw/300` 分支。
    bool tdf_online{false};                ///< Board2 TDF 遥控接收机是否在线。
    bool full_auto_coordinate_zero{true};  ///< big_yaw_coordinate_* 恒为 0。
    double linear_scale_applied{1.0};      ///< 实际物理线速度=解码值/该系数。
    double yaw_rate_scale_applied{1.0};    ///< 实际物理 yaw=解码值/该系数。
    double board1_x_velocity{0.0};         ///< Board1 发往 CAN 的 x 速度。
    double board1_y_velocity{0.0};         ///< Board1 发往 CAN 的 y 速度。
    double board1_z_rotation{0.0};         ///< Board1 发往 CAN 的 yaw 速度。
  };

  /// @brief SimMcu 配置，支持延迟、抖动、丢包、乱序与双固件画像。
  struct SimMcuConfig {
    double feedback_rate_hz{500.0};      ///< 243B 上行帧频率，Hz。
    double delay_ms{0.0};                ///< 固定传输延迟，ms。
    double jitter_ms{0.0};               ///< 延迟均匀抖动幅度 ±jitter_ms。
    double drop_probability{0.0};        ///< 单帧丢弃概率 [0,1]。
    double reorder_probability{0.0};     ///< 单帧乱序概率 [0,1]。
    std::string profile{"si_contract"};  ///< si_contract | firmware_snapshot。
    bool four_axis{
        false};  ///< true 读取全部四轴；false 显式固定 roll/yaw_small=0。
    bool tdf_online{false};             ///< firmware_snapshot 是否启用 TDF
                                        ///< 分支（默认关闭以走旧分支）。
    double yaw_big_zero_bias_deg{0.0};  ///< 注入大 Yaw 编码器零位误差，deg。
    std::uint64_t seed{1};              ///< 丢包/抖动/乱序确定性随机种子。
  };

  /// @brief SimMcu 运行统计。
  struct SimMcuStats {
    std::uint64_t uplink_frames{0};        ///< 生成的上行帧总数。
    std::uint64_t dropped_frames{0};       ///< 按概率丢弃的上行帧数。
    std::uint64_t reordered_frames{0};     ///< 被延迟乱序的上行帧数。
    std::uint64_t delivered_frames{0};     ///< 已交付给上位机的帧数。
    std::uint64_t downlink_accepted{0};    ///< 合法下行帧数。
    std::uint64_t downlink_crc_errors{0};  ///< 下行非法帧数。
  };

  /**
   * @brief 仿真与实车同构的统一电控 MCU 模型。
   * @note 上行由 Gazebo 关节实际读数与 chassis_imu 打包标准 243B v5 上行帧 +
   *       DJI CRC8，经延迟/抖动/丢包/乱序队列输出 SerialMessage；下行校验
   *       77B 帧头/长度/CRC8 并按 profile 转换为底盘 FLU 速度。
   */
  class SimMcu {
  public:
    /// @brief 构造并校验配置。
    explicit SimMcu(SimMcuConfig config = {});

    /**
     * @brief 记录一次物理步进的实际关节与底盘 IMU 读数。
     * @param[in] joints 关节实际位置/速度。
     * @param[in] chassis_imu 独立底盘 IMU 读数。
     * @param[in] simulation_ns 当前仿真时刻，ns。
     */
    void observe(const JointReadback& joints, const ImuReadback& chassis_imu,
                 std::int64_t simulation_ns);

    /**
     * @brief 取出当前仿真时刻已到期的第一条上行 SerialMessage。
     * @return 到期帧；无到期帧时为空。
     * @note 返回帧的 timestampNs 为估计的上位机接收时刻；对应采样时刻可通过
     *       lastUplinkSampleNs() 读取，用于构造 ReceiveMeta。
     */
    std::optional<driver::SerialMessage> nextUplink();

    /**
     * @brief 接收一帧上位机 77B 下行数据并更新底盘目标速度。
     * @param[in] downlink 下行串口消息。
     * @param[in] now_ns 当前仿真/控制时刻，ns。
     * @return 帧合法且解码成功返回 true；否则 false 并保留旧命令。
     */
    bool accept(const driver::SerialMessage& downlink, std::int64_t now_ns);

    /// @brief 清空队列、统计与连接状态。
    void reset();
    /// @brief 设置上行是否连接；断开后停止生成新帧。
    void setConnected(bool connected) noexcept;
    /// @brief 是否处于连接状态。
    bool connected() const noexcept {
      return connected_;
    }
    /// @brief 返回最近一次成功下行解码结果。
    const DecodedSimMcuCommand& lastCommand() const noexcept {
      return last_command_;
    }
    /// @brief 返回刚才 nextUplink 交付帧的 MCU 采样时刻，ns；无交付时为 -1。
    std::int64_t lastUplinkSampleNs() const noexcept {
      return last_uplink_sample_ns_;
    }
    /// @brief 返回运行统计。
    const SimMcuStats& stats() const noexcept {
      return stats_;
    }
    /// @brief 返回构造配置副本。
    const SimMcuConfig& config() const noexcept {
      return config_;
    }

  private:
    struct Pending {
      std::int64_t deliver_ns{0};
      std::int64_t sample_ns{0};
      std::uint64_t order{0};
      driver::SerialMessage message;
    };

    driver::SentryReceivePacket buildPacket(const JointReadback& joints,
                                            const ImuReadback& imu);
    DecodedSimMcuCommand decodeDownlink(const driver::SentrySendPacket& packet,
                                        std::int64_t now_ns) const;

    SimMcuConfig config_;
    std::mt19937_64 rng_;
    bool has_observation_{false};
    bool connected_{true};
    std::int64_t now_ns_{0};
    std::int64_t next_emit_ns_{0};
    JointReadback latest_joints_;
    ImuReadback latest_imu_;
    std::uint8_t mark_{0};
    std::deque<Pending> pending_;
    std::uint64_t order_{0};
    std::int64_t last_uplink_sample_ns_{-1};
    DecodedSimMcuCommand last_command_;
    SimMcuStats stats_;
  };
}  // namespace pure::simulation
