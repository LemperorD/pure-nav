#include "sentry_feedback.hpp"

#include <cmath>
#include <cstring>

namespace pure::driver {
  namespace {
    bool validSign(double sign) noexcept {
      return std::isfinite(sign) && (sign == 1.0 || sign == -1.0);
    }

    bool validAxisCalibration(double sign, double zero) noexcept {
      return validSign(sign) && std::isfinite(zero);
    }

    template <class Stats>
    void rejectPacket(Stats* stats) noexcept {
      if (stats) {
        ++stats->invalid_packets;
      }
    }

    void updateMarkStats(std::uint8_t mark, FeedbackDecodeStats* stats) {
      if (!stats) {
        return;
      }
      if (stats->has_previous_mark) {
        const std::uint8_t expected = static_cast<std::uint8_t>(
            stats->previous_mark + 1u);
        if (mark == stats->previous_mark) {
          ++stats->duplicate_marks;
        } else if (mark != expected) {
          const std::uint8_t gap = static_cast<std::uint8_t>(mark - expected);
          stats->dropped_frames += gap;
          ++stats->mark_gap_events;
        }
      }
      stats->has_previous_mark = true;
      stats->previous_mark = mark;
    }
  }  // namespace

  std::optional<common::McuFeedback> decodeFeedback(
      const SentryReceivePacket& packet, const ReceiveMeta& meta,
      const SentryFrameCalibration& calibration, FeedbackDecodeStats* stats) {
    if (packet.frame_header1 != kSentryFrameHeader1
        || packet.frame_header2 != kSentryFrameHeader2
        || packet.protocol_version != kSentryProtocolVersion
        || packet.data_size != kSentryUplinkDataSize) {
      rejectPacket(stats);
      return std::nullopt;
    }
    if (!validAxisCalibration(calibration.yaw_big_sign,
                              calibration.yaw_big_zero_rad)
        || !validAxisCalibration(calibration.roll_sign,
                                 calibration.roll_zero_rad)
        || !validAxisCalibration(calibration.yaw_small_sign,
                                 calibration.yaw_small_zero_rad)
        || !validAxisCalibration(calibration.pitch_sign,
                                 calibration.pitch_zero_rad)) {
      rejectPacket(stats);
      return std::nullopt;
    }

    const double raw_yaw_big = packet.yaw_big_position;
    const double raw_yaw_big_vel = packet.yaw_big_velocity;
    const double raw_roll = packet.roll_position;
    const double raw_roll_vel = packet.roll_velocity;
    const double raw_small = packet.yaw_small_position;
    const double raw_small_vel = packet.yaw_small_velocity;
    const double raw_pitch = packet.pitch_position;
    const double raw_pitch_vel = packet.pitch_velocity;
    if (!std::isfinite(raw_yaw_big) || !std::isfinite(raw_yaw_big_vel)
        || !std::isfinite(raw_roll) || !std::isfinite(raw_roll_vel)
        || !std::isfinite(raw_small) || !std::isfinite(raw_small_vel)
        || !std::isfinite(raw_pitch) || !std::isfinite(raw_pitch_vel)
        || !std::isfinite(static_cast<double>(packet.bullet_velocity))
        || !std::isfinite(static_cast<double>(packet.yaw_big_torque))
        || !std::isfinite(static_cast<double>(packet.roll_torque))
        || !std::isfinite(static_cast<double>(packet.yaw_small_torque))
        || !std::isfinite(static_cast<double>(packet.pitch_torque))) {
      rejectPacket(stats);
      return std::nullopt;
    }

    common::McuFeedback feedback;
    feedback.receive_ns = meta.receive_ns;
    feedback.sample_ns = meta.receive_ns - meta.transport_delay_ns;
    feedback.uncertainty_ns = meta.uncertainty_ns;
    feedback.session = meta.session;
    feedback.sequence = meta.sequence;
    feedback.yaw_big = {
        calibration.yaw_big_sign * (raw_yaw_big - calibration.yaw_big_zero_rad),
        calibration.yaw_big_sign * raw_yaw_big_vel};
    feedback.roll = {
        calibration.roll_sign * (raw_roll - calibration.roll_zero_rad),
        calibration.roll_sign * raw_roll_vel};
    feedback.yaw_small = {calibration.yaw_small_sign
                              * (raw_small - calibration.yaw_small_zero_rad),
                          calibration.yaw_small_sign * raw_small_vel};
    feedback.pitch = {
        calibration.pitch_sign * (raw_pitch - calibration.pitch_zero_rad),
        calibration.pitch_sign * raw_pitch_vel};
    feedback.valid_mask = common::kBigYawValid | common::kRollValid
                        | common::kSmallYawValid | common::kPitchValid;
    if (std::isfinite(meta.receive_ns) && meta.receive_ns >= 0
        && meta.transport_delay_ns >= 0 && meta.uncertainty_ns >= 0
        && feedback.sample_ns >= 0) {
      feedback.valid_mask |= common::kTimestampValid;
    }

    feedback.mark = packet.mark;
    feedback.color = packet.color;
    feedback.auto_aim_switch = packet.auto_aim_switch;
    feedback.gimbal_controllable = packet.gimbal_controllable;

    const Eigen::Vector4d quaternion(
        packet.chassis_imu_quaternion_w, packet.chassis_imu_quaternion_x,
        packet.chassis_imu_quaternion_y, packet.chassis_imu_quaternion_z);
    const Eigen::Vector3d gyro(packet.chassis_imu_omega_x,
                               packet.chassis_imu_omega_y,
                               packet.chassis_imu_omega_z);
    const double gyro_norm = gyro.norm();
    const double quat_norm = quaternion.norm();
    const bool imu_valid = quaternion.allFinite() && gyro.allFinite()
                        && std::isfinite(gyro_norm) && std::isfinite(quat_norm)
                        && std::isfinite(packet.chassis_imu_yaw)
                        && std::isfinite(packet.chassis_imu_omega)
                        && quat_norm > 1e-6 && std::abs(quat_norm - 1.0) < 1e-2;
    if (imu_valid) {
      feedback.chassis_orientation = Eigen::Quaterniond(
          quaternion.w() / quat_norm, quaternion.x() / quat_norm,
          quaternion.y() / quat_norm, quaternion.z() / quat_norm);
      feedback.chassis_gyro = gyro;
      feedback.valid_mask |= common::kChassisImuValid;
    } else {
      // 不使用单位四元数掩盖无效 IMU，保持零值并清除有效位。
      feedback.chassis_orientation = Eigen::Quaterniond(0.0, 0.0, 0.0, 0.0);
      feedback.chassis_gyro = Eigen::Vector3d::Zero();
    }

    if (stats) {
      ++stats->packets;
      updateMarkStats(packet.mark, stats);
    }
    return feedback;
  }

  SerialMessage encodeSentryUplink(const SentryReceivePacket& packet,
                                   std::uint64_t timestamp_ns) noexcept {
    SentryReceivePacket wire = packet;
    wire.frame_header1 = kSentryFrameHeader1;
    wire.frame_header2 = kSentryFrameHeader2;
    wire.protocol_version = kSentryProtocolVersion;
    wire.data_size = kSentryUplinkDataSize;
    wire.crc8 = sentryCrc8(reinterpret_cast<const std::uint8_t*>(&wire),
                           kSentryUplinkFrameSize - 1u);
    SerialMessage message{};
    message.timestampNs = timestamp_ns;
    message.size = static_cast<std::uint32_t>(kSentryUplinkFrameSize);
    std::memcpy(message.bytes.data(), &wire, kSentryUplinkFrameSize);
    return message;
  }
}  // namespace pure::driver
