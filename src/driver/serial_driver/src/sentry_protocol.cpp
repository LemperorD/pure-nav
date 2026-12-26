#include "sentry_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace pure::driver {
  namespace {
    constexpr std::array<std::uint8_t, 256> makeCrc8Table() noexcept {
      std::array<std::uint8_t, 256> table{};
      for (std::size_t i = 0; i < table.size(); ++i) {
        std::uint8_t crc = static_cast<std::uint8_t>(i);
        for (int bit = 0; bit < 8; ++bit) {
          crc = (crc & 0x01u) ? static_cast<std::uint8_t>((crc >> 1u) ^ 0x8Cu)
                              : static_cast<std::uint8_t>(crc >> 1u);
        }
        table[i] = crc;
      }
      return table;
    }

    constexpr auto kCrc8Table = makeCrc8Table();
    static_assert(kCrc8Table[1] == 0x5Eu && kCrc8Table[2] == 0xBCu,
                  "DJI CRC8 table mismatch");

    constexpr std::size_t kMaxBufferBytes = 4096;

    bool isFinite3(const core::Vec3d& v) noexcept {
      return std::isfinite(v.x()) && std::isfinite(v.y())
          && std::isfinite(v.z());
    }
  }  // namespace

  std::uint8_t sentryCrc8(const std::uint8_t* data, std::size_t size) noexcept {
    std::uint8_t crc = 0xFFu;
    if (!data) {
      return crc;
    }
    for (std::size_t i = 0; i < size; ++i) {
      crc = kCrc8Table[crc ^ data[i]];
    }
    return crc;
  }

  const std::array<std::uint8_t, 256>& sentryCrc8Table() noexcept {
    return kCrc8Table;
  }

  bool verifySentryCrc8(const std::uint8_t* frame, std::size_t size) noexcept {
    if (!frame || size < 2u) {
      return false;
    }
    return sentryCrc8(frame, size - 1u) == frame[size - 1u];
  }

  SerialMessage encodeSentryDownlink(const SentrySendPacket& packet,
                                     std::uint64_t timestamp_ns) noexcept {
    SentrySendPacket wire = packet;
    wire.frame_header1 = kSentryFrameHeader1;
    wire.frame_header2 = kSentryFrameHeader2;
    wire.protocol_version = kSentryProtocolVersion;
    wire.data_size = kSentryDownlinkDataSize;
    wire.crc8 = sentryCrc8(reinterpret_cast<const std::uint8_t*>(&wire),
                           kSentryDownlinkFrameSize - 1u);

    SerialMessage message{};
    message.timestampNs = timestamp_ns;
    message.size = static_cast<std::uint32_t>(kSentryDownlinkFrameSize);
    std::memcpy(message.bytes.data(), &wire, kSentryDownlinkFrameSize);
    return message;
  }

  void fillSentryChassisVelocity(
      const core::ChassisCommand& command, core::Timestamp now_ns,
      double big_yaw_ccw_rad, const SentryFrameCalibration& calibration,
      SentrySendPacket& packet, SentryChassisControl chassis_control) noexcept {
    packet.chassis_controllable = static_cast<std::uint8_t>(chassis_control);

    const bool valid = command.status == core::DataStatus::kValid
                    && command.valid_until_ns > now_ns
                    && isFinite3(command.linear_velocity)
                    && std::isfinite(command.yaw_rate_rps)
                    && std::isfinite(big_yaw_ccw_rad);
    if (!valid) {
      packet.displacement_target_velocity_x = 0.0f;
      packet.displacement_target_velocity_y = 0.0f;
      packet.displacement_target_velocity_yaw = 0.0f;
      return;
    }

    // pure-nav 的 ChassisCommand 位于底盘 FLU（+x 前、+y 左、+z 逆时针）。
    // 电控 Board 2 在 v_cloud_convertto_chassis() 中会把上位机下发的速度从
    // 云台（大 Yaw）FLU 旋转到底盘 FRD，因此此处先将底盘 FLU 逆旋转到大 Yaw
    // FLU。
    double vx_cloud = command.linear_velocity.x();
    double vy_cloud = command.linear_velocity.y();
    if (calibration.rotate_chassis_to_cloud) {
      const double c = std::cos(big_yaw_ccw_rad);
      const double s = std::sin(big_yaw_ccw_rad);
      vx_cloud = command.linear_velocity.x() * c
               + command.linear_velocity.y() * s;
      vy_cloud = -command.linear_velocity.x() * s
               + command.linear_velocity.y() * c;
    }

    if (chassis_control == SentryChassisControl::kMcuLocked) {
      // 过洞锁：锁死平移，小陀螺角速度仍允许按协议透传。
      packet.displacement_target_velocity_x = 0.0f;
      packet.displacement_target_velocity_y = 0.0f;
    } else {
      packet.displacement_target_velocity_x = static_cast<float>(
          vx_cloud * calibration.vx_sign * calibration.linear_velocity_scale);
      packet.displacement_target_velocity_y = static_cast<float>(
          vy_cloud * calibration.vy_sign * calibration.linear_velocity_scale);
    }

    packet.displacement_target_velocity_yaw = static_cast<float>(
        command.yaw_rate_rps * calibration.wz_sign
        * calibration.yaw_rate_scale);
  }

  double extractBigYawCcwRad(
      const SentryReceivePacket& packet,
      const SentryFrameCalibration& calibration) noexcept {
    return calibration.yaw_big_sign
         * (packet.yaw_big_position - calibration.yaw_big_zero_rad);
  }

  core::GimbalState decodeSentryGimbalState(
      const SentryReceivePacket& packet, const core::DataHeader& header,
      const SentryFrameCalibration& calibration) noexcept {
    core::GimbalState state{};
    state.header = header;

    const double yaw_big = extractBigYawCcwRad(packet, calibration);
    const double yaw_small = calibration.yaw_small_sign
                           * (static_cast<double>(packet.yaw_small_position)
                              - calibration.yaw_small_zero_rad);
    const double pitch = calibration.pitch_sign
                       * (static_cast<double>(packet.pitch_position)
                          - calibration.pitch_zero_rad);
    const double roll = calibration.roll_sign
                      * (static_cast<double>(packet.roll_position)
                         - calibration.roll_zero_rad);
    const double yaw_rate =
        calibration.yaw_big_sign * static_cast<double>(packet.yaw_big_velocity)
        + calibration.yaw_small_sign
              * static_cast<double>(packet.yaw_small_velocity);
    const double pitch_rate = calibration.pitch_sign
                            * static_cast<double>(packet.pitch_velocity);

    if (!std::isfinite(yaw_big) || !std::isfinite(yaw_small)
        || !std::isfinite(pitch) || !std::isfinite(roll)
        || !std::isfinite(yaw_rate) || !std::isfinite(pitch_rate)) {
      state.status = core::DataStatus::kInvalid;
      return state;
    }

    state.yaw = yaw_big + yaw_small;
    state.pitch = pitch;
    state.roll = roll;
    state.yaw_rate_rps = yaw_rate;
    state.pitch_rate_rps = pitch_rate;
    state.status = core::DataStatus::kValid;
    return state;
  }

  void fillSentryAimSolution(const core::AimSolution& solution,
                             core::Timestamp now_ns,
                             const SentryFrameCalibration& calibration,
                             SentrySendPacket& packet) noexcept {
    const bool valid = solution.status == core::DataStatus::kValid
                    && solution.valid_until_ns > now_ns
                    && std::isfinite(solution.yaw_rad)
                    && std::isfinite(solution.pitch_rad)
                    && std::isfinite(solution.yaw_rate_rps)
                    && std::isfinite(solution.pitch_rate_rps);
    if (!valid) {
      packet.fire = 0u;
      packet.yaw_small_mode = static_cast<std::uint8_t>(
          SentryAxisMode::kTorqueOnly);
      packet.yaw_small_torque = 0.0f;
      packet.pitch_mode = static_cast<std::uint8_t>(
          SentryAxisMode::kTorqueOnly);
      packet.pitch_torque = 0.0f;
      return;
    }

    packet.fire = solution.fire_authorized ? 1u : 0u;
    packet.yaw_small_mode = static_cast<std::uint8_t>(
        SentryAxisMode::kTorquePlusPid);
    packet.pitch_mode = static_cast<std::uint8_t>(
        SentryAxisMode::kTorquePlusPid);

    packet.yaw_small_target_position = static_cast<float>(
        calibration.yaw_small_zero_rad
        + calibration.yaw_small_sign * solution.yaw_rad);
    packet.yaw_small_target_velocity = static_cast<float>(
        calibration.yaw_small_sign * solution.yaw_rate_rps);
    packet.yaw_small_torque = 0.0f;

    packet.pitch_target_position = static_cast<float>(
        calibration.pitch_zero_rad
        + calibration.pitch_sign * solution.pitch_rad);
    packet.pitch_target_velocity = static_cast<float>(
        calibration.pitch_sign * solution.pitch_rate_rps);
    packet.pitch_torque = 0.0f;
  }

  std::size_t SentryFrameParser::feed(
      const std::uint8_t* data, std::size_t size,
      std::vector<SentryReceivePacket>& packets) {
    if (!data || size == 0u) {
      return 0u;
    }
    buffer_.insert(buffer_.end(), data, data + size);
    if (buffer_.size() > kMaxBufferBytes) {
      buffer_.erase(
          buffer_.begin(),
          buffer_.end() - static_cast<std::ptrdiff_t>(kMaxBufferBytes));
    }

    std::size_t extracted = 0u;
    constexpr std::array<std::uint8_t, 4> kHeader = {
        kSentryFrameHeader1, kSentryFrameHeader2, kSentryProtocolVersion,
        kSentryUplinkDataSize};

    while (buffer_.size() >= kHeader.size()) {
      const auto it = std::search(buffer_.begin(), buffer_.end(),
                                  kHeader.begin(), kHeader.end());
      if (it == buffer_.end()) {
        // 保留最后 3 字节，防止 4 字节帧头被拆在相邻两次 USB 读之间。
        if (buffer_.size() > 3u) {
          buffer_.erase(buffer_.begin(), buffer_.end() - 3);
        }
        break;
      }
      if (it != buffer_.begin()) {
        buffer_.erase(buffer_.begin(), it);
      }
      if (buffer_.size() < kSentryUplinkFrameSize) {
        break;
      }
      if (!verifySentryCrc8(buffer_.data(), kSentryUplinkFrameSize)) {
        ++crc_errors_;
        // 假帧头：丢弃首字节继续向后同步。
        buffer_.erase(buffer_.begin());
        continue;
      }

      SentryReceivePacket packet{};
      std::memcpy(&packet, buffer_.data(), kSentryUplinkFrameSize);
      packets.push_back(packet);
      buffer_.erase(buffer_.begin(),
                    buffer_.begin()
                        + static_cast<std::ptrdiff_t>(kSentryUplinkFrameSize));
      ++decoded_frames_;
      ++extracted;
    }

    return extracted;
  }

  std::size_t SentryFrameParser::feed(
      const SerialMessage& message, std::vector<SentryReceivePacket>& packets) {
    const std::size_t count = std::min<std::size_t>(message.size,
                                                    message.bytes.size());
    return feed(message.bytes.data(), count, packets);
  }

  void SentryFrameParser::reset() noexcept {
    buffer_.clear();
    decoded_frames_ = 0u;
    crc_errors_ = 0u;
  }

  std::uint64_t SentryFrameParser::decodedFrames() const noexcept {
    return decoded_frames_;
  }

  std::uint64_t SentryFrameParser::crcErrors() const noexcept {
    return crc_errors_;
  }

  std::size_t SentryFrameParser::bufferedBytes() const noexcept {
    return buffer_.size();
  }
}  // namespace pure::driver
