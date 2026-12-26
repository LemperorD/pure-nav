#pragma once

#include <cstdint>
#include <optional>

#include "geometry/vehicle_frame_state.hpp"
#include "sentry_protocol.hpp"

namespace pure::driver {
  /// @brief 接收侧时间与身份元数据，用于恢复 MCU 采样时刻。
  struct ReceiveMeta {
    std::int64_t receive_ns{0};          ///< 上位机接收完成时刻，ns。
    std::int64_t transport_delay_ns{0};  ///< 估计的传输延迟，ns。
    std::int64_t uncertainty_ns{0};      ///< 采样时刻不确定度上界，ns。
    std::uint64_t session{0};            ///< 设备/编码器重启会话编号。
    std::uint64_t sequence{0};           ///< 解码层递增序号。
  };

  /// @brief decodeFeedback 的累计统计，用于丢帧与非法帧诊断。
  struct FeedbackDecodeStats {
    bool has_previous_mark{false};     ///< 是否已有上一帧 mark。
    std::uint8_t previous_mark{0};     ///< 上一有效帧 mark。
    std::uint64_t packets{0};          ///< 成功解码帧数。
    std::uint64_t dropped_frames{0};   ///< 由 mark 模 256 跳号估计的丢帧数。
    std::uint64_t mark_gap_events{0};  ///< 发生 mark 跳号的事件次数。
    std::uint64_t duplicate_marks{0};  ///< mark 未递增的重复事件数。
    std::uint64_t invalid_packets{0};  ///< 因非法参数/非有限值被拒收的帧数。
  };

  /**
   * @brief 将 MCU v5 上行包解码为通用 McuFeedback。
   * @param[in] packet 已解析的 243 字节上行协议包。
   * @param[in] meta 接收时间、传输延迟与会话元数据。
   * @param[in] calibration 协议轴符号与零位标定；每个 sign 必须为 ±1。
   * @param[in,out] stats 可选累计统计；非空时更新 mark 跳号与非法帧计数。
   * @return 解码成功返回反馈；协议头错误、关节/标量非有限或标定非法返回空。
   * @note 所有关节统一执行 q = s (q_raw - q0)、q_dot = s q_dot_raw；
   *       大 Yaw 保持连续多圈值，不做 [-pi, pi) 卷绕。底盘 IMU 四元数非有限
   *       或全零时清除 kChassisImuValid，不替换为单位四元数，编码器位仍可有效。
   */
  std::optional<common::McuFeedback> decodeFeedback(
      const SentryReceivePacket& packet, const ReceiveMeta& meta,
      const SentryFrameCalibration& calibration,
      FeedbackDecodeStats* stats = nullptr);

  /**
   * @brief 将上行包填充帧头、版本、长度与 DJI CRC8 编码为 SerialMessage。
   * @param[in] packet 待编码的上行数据包；帧头、长度和 CRC8 由本函数覆盖。
   * @param[in] timestamp_ns 提交到串口接收环的时间，ns。
   * @return 固定的 243 字节 SerialMessage（帧头 0x42 0x52 0x05 0xEE）。
   */
  SerialMessage encodeSentryUplink(const SentryReceivePacket& packet,
                                   std::uint64_t timestamp_ns = 0) noexcept;
}  // namespace pure::driver
