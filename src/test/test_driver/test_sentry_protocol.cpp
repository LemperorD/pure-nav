#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "sentry_protocol.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::driver;

  constexpr double kPi = 3.14159265358979323846;

  bool near(double a, double b, double eps = 1e-5) {
    return std::abs(a - b) <= eps;
  }

  // 复刻底盘板 Omni_Chassis.c::v_cloud_convertto_chassis()，
  // 验证上位机下发的云台 FLU 速度经底盘板逆变换后能精确还原底盘 FRD 速度。
  void board2CloudToChassisFrd(double vx_cloud, double vy_cloud,
                               double wz_cloud, double angle_cw_deg,
                               double& vx_frd, double& vy_frd, double& wz_frd) {
    const double rad = angle_cw_deg * kPi / 180.0;
    vx_frd = vx_cloud * std::cos(rad) + vy_cloud * std::sin(rad);
    vy_frd = vx_cloud * std::sin(rad) - vy_cloud * std::cos(rad);
    wz_frd = -wz_cloud;
  }

  void testCrcAndDownlinkEncoding() {
    SentrySendPacket send{};
    send.friction_wheel_enable = 1;
    send.fire = 1;
    send.deform_control = static_cast<std::uint8_t>(SentryDeformControl::kFold);
    send.chassis_controllable =
        static_cast<std::uint8_t>(SentryChassisControl::kUpperControl);
    send.displacement_target_velocity_x = 0.5f;
    send.displacement_target_velocity_y = -0.25f;
    send.displacement_target_velocity_yaw = 1.5f;
    send.yaw_big_mode =
        static_cast<std::uint8_t>(SentryAxisMode::kTorquePlusPid);
    send.yaw_big_target_position = 1.25;

    const SerialMessage msg = encodeSentryDownlink(send, 123456789ull);
    CHECK(msg.timestampNs == 123456789ull);
    CHECK(msg.size == kSentryDownlinkFrameSize);
    CHECK(msg.bytes[0] == kSentryFrameHeader1);
    CHECK(msg.bytes[1] == kSentryFrameHeader2);
    CHECK(msg.bytes[2] == kSentryProtocolVersion);
    CHECK(msg.bytes[3] == kSentryDownlinkDataSize);
    CHECK(verifySentryCrc8(msg.bytes.data(), msg.size));

    SerialMessage corrupted = msg;
    corrupted.bytes[10] ^= 0x01u;
    CHECK(!verifySentryCrc8(corrupted.bytes.data(), corrupted.size));
  }

  void testChassisFrameTransformAgainstBoard2() {
    SentryFrameCalibration cal{};
    pure::core::ChassisCommand cmd{};
    cmd.status = pure::core::DataStatus::kValid;
    cmd.valid_until_ns = 2000;
    cmd.linear_velocity = {0.8, 0.3, 0.0};  // 底盘 FLU: +x 前, +y 左
    cmd.yaw_rate_rps = 2.0;                 // 底盘 FLU: +z 逆时针

    const double angles_ccw_rad[] = {0.0, kPi / 2.0, -kPi / 2.0, kPi, 0.73};
    for (double theta_ccw : angles_ccw_rad) {
      SentrySendPacket pkt{};
      fillSentryChassisVelocity(cmd, 1000, theta_ccw, cal, pkt);

      // Board 2 的 Angle_ChassisToCloud 定义为云台相对底盘顺时针角度（度）。
      const double angle_cw_deg = -theta_ccw * 180.0 / kPi;
      double vx_frd = 0.0, vy_frd = 0.0, wz_frd = 0.0;
      board2CloudToChassisFrd(pkt.displacement_target_velocity_x,
                              pkt.displacement_target_velocity_y,
                              pkt.displacement_target_velocity_yaw,
                              angle_cw_deg, vx_frd, vy_frd, wz_frd);

      // 底盘 FRD 与底盘 FLU 的关系：vx_frd == +vx_flu, vy_frd == -vy_flu, wz_frd == -wz_flu。
      CHECK(near(vx_frd, cmd.linear_velocity.x(), 1e-4));
      CHECK(near(vy_frd, -cmd.linear_velocity.y(), 1e-4));
      CHECK(near(wz_frd, -cmd.yaw_rate_rps, 1e-4));
    }

    // 过洞锁：平移清零，小陀螺角速度保留。
    SentrySendPacket locked{};
    fillSentryChassisVelocity(cmd, 1000, 0.5, cal, locked,
                              SentryChassisControl::kMcuLocked);
    CHECK(locked.chassis_controllable
          == static_cast<std::uint8_t>(SentryChassisControl::kMcuLocked));
    CHECK(near(locked.displacement_target_velocity_x, 0.0));
    CHECK(near(locked.displacement_target_velocity_y, 0.0));
    CHECK(near(locked.displacement_target_velocity_yaw, 2.0));

    // 过期命令必须全部清零。
    SentrySendPacket expired{};
    expired.displacement_target_velocity_x = 1.0f;
    expired.displacement_target_velocity_yaw = 1.0f;
    fillSentryChassisVelocity(cmd, 2000, 0.0, cal, expired);
    CHECK(near(expired.displacement_target_velocity_x, 0.0));
    CHECK(near(expired.displacement_target_velocity_y, 0.0));
    CHECK(near(expired.displacement_target_velocity_yaw, 0.0));

    // 量纲缩放（兼容底盘板 mm/s 与 vw/300）。
    SentryFrameCalibration mm_cal{};
    mm_cal.linear_velocity_scale = 1000.0;
    mm_cal.yaw_rate_scale = 300.0;
    SentrySendPacket scaled{};
    fillSentryChassisVelocity(cmd, 1000, 0.0, mm_cal, scaled);
    CHECK(near(scaled.displacement_target_velocity_x, 800.0, 1e-2));
    CHECK(near(scaled.displacement_target_velocity_y, 300.0, 1e-2));
    CHECK(near(scaled.displacement_target_velocity_yaw, 600.0, 1e-2));
  }

  void testGimbalAndAimCalibration() {
    SentryFrameCalibration cal{};
    cal.yaw_big_sign = -1.0;
    cal.yaw_big_zero_rad = 0.2;
    cal.yaw_small_sign = 1.0;
    cal.yaw_small_zero_rad = -0.1;
    cal.pitch_sign = -1.0;
    cal.pitch_zero_rad = 0.05;

    SentryReceivePacket rx{};
    rx.yaw_big_position = 0.7;    // FLU = -(0.7 - 0.2) = -0.5
    rx.yaw_big_velocity = 0.4f;   // FLU = -0.4
    rx.yaw_small_position = 0.1;  // FLU = +(0.1 - (-0.1)) = +0.2
    rx.yaw_small_velocity = 0.6f;
    rx.pitch_position = -0.15f;   // FLU = -(-0.15 - 0.05) = +0.2
    rx.pitch_velocity = -0.3f;    // FLU = +0.3

    pure::core::DataHeader header{};
    header.stamp_ns = 500;
    const auto gimbal = decodeSentryGimbalState(rx, header, cal);
    CHECK(gimbal.status == pure::core::DataStatus::kValid);
    CHECK(near(extractBigYawCcwRad(rx, cal), -0.5));
    CHECK(near(gimbal.yaw, -0.3));
    CHECK(near(gimbal.yaw_rate_rps, 0.2));
    CHECK(near(gimbal.pitch, 0.2));
    CHECK(near(gimbal.pitch_rate_rps, 0.3));

    pure::core::AimSolution aim{};
    aim.status = pure::core::DataStatus::kValid;
    aim.valid_until_ns = 1000;
    aim.yaw_rad = 0.2;
    aim.pitch_rad = 0.2;
    aim.yaw_rate_rps = 0.6;
    aim.pitch_rate_rps = 0.3;
    aim.fire_authorized = true;

    SentrySendPacket tx{};
    fillSentryAimSolution(aim, 500, cal, tx);
    CHECK(tx.fire == 1u);
    CHECK(near(tx.yaw_small_target_position, 0.1));
    CHECK(near(tx.yaw_small_target_velocity, 0.6));
    CHECK(near(tx.pitch_target_position, -0.15));
    CHECK(near(tx.pitch_target_velocity, -0.3));
  }

  void testStreamParserAcrossUsbChunks() {
    SentryReceivePacket p1{};
    p1.bullet_velocity = 28.5f;
    p1.yaw_big_position = 1.234;
    p1.mark = 7;
    p1.gimbal_controllable =
        static_cast<std::uint8_t>(SentryGimbalControl::kUpperControl);
    p1.crc8 = sentryCrc8(reinterpret_cast<const std::uint8_t*>(&p1),
                         kSentryUplinkFrameSize - 1u);

    SentryReceivePacket p2 = p1;
    p2.mark = 8;
    p2.pitch_position = -0.42f;
    p2.crc8 = sentryCrc8(reinterpret_cast<const std::uint8_t*>(&p2),
                         kSentryUplinkFrameSize - 1u);

    // 拼装：垃圾前缀 + 假帧头（坏 CRC） + 合法帧 1 + 合法帧 2
    std::vector<std::uint8_t> stream = {0x00, 0xFF, 0x42, 0x52, 0x05, 0xEE};
    stream.resize(stream.size() + 10, 0xAA);
    const auto* raw1 = reinterpret_cast<const std::uint8_t*>(&p1);
    const auto* raw2 = reinterpret_cast<const std::uint8_t*>(&p2);
    stream.insert(stream.end(), raw1, raw1 + kSentryUplinkFrameSize);
    stream.insert(stream.end(), raw2, raw2 + kSentryUplinkFrameSize);

    // 模拟 USB Full-Speed 64 字节分包喂入。
    SentryFrameParser parser;
    std::vector<SentryReceivePacket> decoded;
    for (std::size_t pos = 0; pos < stream.size(); pos += 64u) {
      SerialMessage chunk{};
      const std::size_t n = std::min<std::size_t>(64u, stream.size() - pos);
      chunk.size = static_cast<std::uint32_t>(n);
      std::memcpy(chunk.bytes.data(), stream.data() + pos, n);
      parser.feed(chunk, decoded);
    }

    CHECK(decoded.size() == 2u);
    CHECK(parser.decodedFrames() == 2u);
    CHECK(parser.crcErrors() >= 1u);
    CHECK(decoded[0].mark == 7u);
    CHECK(near(decoded[0].bullet_velocity, 28.5));
    CHECK(near(decoded[0].yaw_big_position, 1.234));
    CHECK(decoded[1].mark == 8u);
    CHECK(near(decoded[1].pitch_position, -0.42));
  }
}  // namespace

int main() {
  testCrcAndDownlinkEncoding();
  testChassisFrameTransformAgainstBoard2();
  testGimbalAndAimCalibration();
  testStreamParserAcrossUsbChunks();
  return 0;
}
