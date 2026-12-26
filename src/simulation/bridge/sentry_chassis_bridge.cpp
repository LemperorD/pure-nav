#include "sentry_chassis_bridge.hpp"

#include <cmath>
#include <cstring>

namespace pure::simulation {
  SentryChassisBridge::SentryChassisBridge(
      driver::SentryFrameCalibration calibration) noexcept
      : calibration_(calibration) {
  }

  DecodedSentryChassisCommand SentryChassisBridge::roundTrip(
      const core::ChassisCommand& command, core::Timestamp now_ns,
      double big_yaw_ccw_rad,
      driver::SentryChassisControl chassis_control) noexcept {
    driver::SentrySendPacket packet{};
    driver::fillSentryChassisVelocity(command, now_ns, big_yaw_ccw_rad,
                                      calibration_, packet, chassis_control);
    const auto wire = driver::encodeSentryDownlink(
        packet, static_cast<std::uint64_t>(now_ns));
    auto decoded = decodeDownlink(wire, big_yaw_ccw_rad);
    const bool cmd_valid = command.status == core::DataStatus::kValid
                        && command.valid_until_ns > now_ns;
    decoded.valid = decoded.crc_ok && cmd_valid;
    if (!decoded.valid) {
      decoded.linear.setZero();
      decoded.angular.setZero();
    }
    return decoded;
  }

  DecodedSentryChassisCommand SentryChassisBridge::decodeDownlink(
      const driver::SerialMessage& wire, double big_yaw_ccw_rad) noexcept {
    DecodedSentryChassisCommand out{};
    if (wire.size != driver::kSentryDownlinkFrameSize
        || !driver::verifySentryCrc8(wire.bytes.data(), wire.size)) {
      ++crc_errors_;
      return out;
    }

    driver::SentrySendPacket packet{};
    std::memcpy(&packet, wire.bytes.data(), driver::kSentryDownlinkFrameSize);
    if (packet.frame_header1 != driver::kSentryFrameHeader1
        || packet.frame_header2 != driver::kSentryFrameHeader2
        || packet.protocol_version != driver::kSentryProtocolVersion
        || packet.data_size != driver::kSentryDownlinkDataSize) {
      ++crc_errors_;
      return out;
    }
    if (packet.chassis_controllable
            != static_cast<std::uint8_t>(
                driver::SentryChassisControl::kMcuLocked)
        && packet.chassis_controllable
               != static_cast<std::uint8_t>(
                   driver::SentryChassisControl::kUpperControl)) {
      ++crc_errors_;
      return out;
    }

    const double vx_raw = packet.displacement_target_velocity_x;
    const double vy_raw = packet.displacement_target_velocity_y;
    const double wz_raw = packet.displacement_target_velocity_yaw;
    if (!std::isfinite(vx_raw) || !std::isfinite(vy_raw)
        || !std::isfinite(wz_raw) || !std::isfinite(big_yaw_ccw_rad)
        || calibration_.linear_velocity_scale == 0.0
        || calibration_.yaw_rate_scale == 0.0 || calibration_.vx_sign == 0.0
        || calibration_.vy_sign == 0.0 || calibration_.wz_sign == 0.0) {
      ++crc_errors_;
      return out;
    }

    out.crc_ok = true;
    out.chassis_control = static_cast<driver::SentryChassisControl>(
        packet.chassis_controllable);
    ++frames_;

    const double vx_cloud =
        vx_raw / (calibration_.vx_sign * calibration_.linear_velocity_scale);
    const double vy_cloud =
        vy_raw / (calibration_.vy_sign * calibration_.linear_velocity_scale);
    const double wz_base = wz_raw
                         / (calibration_.wz_sign * calibration_.yaw_rate_scale);

    double vx_base = vx_cloud;
    double vy_base = vy_cloud;
    if (calibration_.rotate_chassis_to_cloud) {
      // Board 2 等效逆旋转：将云台（大 Yaw）FLU 线速度转回底盘 FLU。
      const double c = std::cos(big_yaw_ccw_rad);
      const double s = std::sin(big_yaw_ccw_rad);
      vx_base = c * vx_cloud - s * vy_cloud;
      vy_base = s * vx_cloud + c * vy_cloud;
    }

    if (out.chassis_control == driver::SentryChassisControl::kMcuLocked) {
      vx_base = 0.0;
      vy_base = 0.0;
    }

    out.linear = {vx_base, vy_base, 0.0};
    out.angular = {0.0, 0.0, wz_base};
    out.valid = true;
    return out;
  }
}  // namespace pure::simulation
