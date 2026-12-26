#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <vector>

#include "sentry_feedback.hpp"
#include "sentry_protocol.hpp"
#include "test_check.hpp"

static_assert(offsetof(pure::driver::SentrySendPacket, frame_header1) == 0);
static_assert(offsetof(pure::driver::SentrySendPacket, frame_header2) == 1);
static_assert(offsetof(pure::driver::SentrySendPacket, protocol_version) == 2);
static_assert(offsetof(pure::driver::SentrySendPacket, data_size) == 3);
static_assert(offsetof(pure::driver::SentrySendPacket, friction_wheel_enable)
              == 4);
static_assert(offsetof(pure::driver::SentrySendPacket, fire) == 5);
static_assert(offsetof(pure::driver::SentrySendPacket, deform_control) == 6);
static_assert(offsetof(pure::driver::SentrySendPacket, chassis_controllable)
              == 7);
static_assert(offsetof(pure::driver::SentrySendPacket,
                       displacement_target_velocity_x)
              == 8);
static_assert(offsetof(pure::driver::SentrySendPacket,
                       displacement_target_velocity_y)
              == 12);
static_assert(offsetof(pure::driver::SentrySendPacket,
                       displacement_target_velocity_yaw)
              == 16);
static_assert(offsetof(pure::driver::SentrySendPacket, yaw_big_mode) == 20);
static_assert(offsetof(pure::driver::SentrySendPacket, yaw_big_target_position)
              == 21);
static_assert(offsetof(pure::driver::SentrySendPacket, yaw_big_target_velocity)
              == 29);
static_assert(offsetof(pure::driver::SentrySendPacket, yaw_big_torque) == 33);
static_assert(offsetof(pure::driver::SentrySendPacket, roll_mode) == 37);
static_assert(offsetof(pure::driver::SentrySendPacket, roll_target_position)
              == 38);
static_assert(offsetof(pure::driver::SentrySendPacket, roll_target_velocity)
              == 42);
static_assert(offsetof(pure::driver::SentrySendPacket, roll_torque) == 46);
static_assert(offsetof(pure::driver::SentrySendPacket, yaw_small_mode) == 50);
static_assert(offsetof(pure::driver::SentrySendPacket,
                       yaw_small_target_position)
              == 51);
static_assert(offsetof(pure::driver::SentrySendPacket,
                       yaw_small_target_velocity)
              == 55);
static_assert(offsetof(pure::driver::SentrySendPacket, yaw_small_torque) == 59);
static_assert(offsetof(pure::driver::SentrySendPacket, pitch_mode) == 63);
static_assert(offsetof(pure::driver::SentrySendPacket, pitch_target_position)
              == 64);
static_assert(offsetof(pure::driver::SentrySendPacket, pitch_target_velocity)
              == 68);
static_assert(offsetof(pure::driver::SentrySendPacket, pitch_torque) == 72);
static_assert(offsetof(pure::driver::SentrySendPacket, crc8) == 76);

static_assert(offsetof(pure::driver::SentryReceivePacket, frame_header1) == 0);
static_assert(offsetof(pure::driver::SentryReceivePacket, frame_header2) == 1);
static_assert(offsetof(pure::driver::SentryReceivePacket, protocol_version)
              == 2);
static_assert(offsetof(pure::driver::SentryReceivePacket, data_size) == 3);
static_assert(offsetof(pure::driver::SentryReceivePacket, bullet_velocity)
              == 4);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_big_position)
              == 8);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_big_velocity)
              == 16);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_big_torque)
              == 20);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_big_temperature)
              == 24);
static_assert(offsetof(pure::driver::SentryReceivePacket, roll_position) == 25);
static_assert(offsetof(pure::driver::SentryReceivePacket, roll_velocity) == 29);
static_assert(offsetof(pure::driver::SentryReceivePacket, roll_torque) == 33);
static_assert(offsetof(pure::driver::SentryReceivePacket, roll_temperature)
              == 37);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_small_position)
              == 38);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_small_velocity)
              == 42);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_small_torque)
              == 46);
static_assert(offsetof(pure::driver::SentryReceivePacket, yaw_small_temperature)
              == 50);
static_assert(offsetof(pure::driver::SentryReceivePacket, pitch_position)
              == 51);
static_assert(offsetof(pure::driver::SentryReceivePacket, pitch_velocity)
              == 55);
static_assert(offsetof(pure::driver::SentryReceivePacket, pitch_torque) == 59);
static_assert(offsetof(pure::driver::SentryReceivePacket, pitch_temperature)
              == 63);
static_assert(offsetof(pure::driver::SentryReceivePacket, chassis_imu_yaw)
              == 64);
static_assert(offsetof(pure::driver::SentryReceivePacket, chassis_imu_omega)
              == 68);
static_assert(offsetof(pure::driver::SentryReceivePacket, chassis_imu_omega_x)
              == 72);
static_assert(offsetof(pure::driver::SentryReceivePacket, chassis_imu_omega_y)
              == 76);
static_assert(offsetof(pure::driver::SentryReceivePacket, chassis_imu_omega_z)
              == 80);
static_assert(offsetof(pure::driver::SentryReceivePacket,
                       chassis_imu_quaternion_w)
              == 84);
static_assert(offsetof(pure::driver::SentryReceivePacket,
                       chassis_imu_quaternion_x)
              == 88);
static_assert(offsetof(pure::driver::SentryReceivePacket,
                       chassis_imu_quaternion_y)
              == 92);
static_assert(offsetof(pure::driver::SentryReceivePacket,
                       chassis_imu_quaternion_z)
              == 96);
static_assert(offsetof(pure::driver::SentryReceivePacket, mark) == 100);
static_assert(offsetof(pure::driver::SentryReceivePacket, color) == 101);
static_assert(offsetof(pure::driver::SentryReceivePacket, auto_aim_switch)
              == 102);
static_assert(offsetof(pure::driver::SentryReceivePacket, gimbal_controllable)
              == 103);
static_assert(offsetof(pure::driver::SentryReceivePacket, reserved_telemetry)
              == 104);
static_assert(offsetof(pure::driver::SentryReceivePacket, crc8) == 242);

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

  SentrySendPacket vectorDownlinkPacket() {
    SentrySendPacket send{};
    send.friction_wheel_enable = 1;
    send.fire = 1;
    send.deform_control = 2;
    send.chassis_controllable = static_cast<std::uint8_t>(
        SentryChassisControl::kUpperControl);
    send.displacement_target_velocity_x = 0.75f;
    send.displacement_target_velocity_y = -0.25f;
    send.displacement_target_velocity_yaw = 1.5f;
    send.yaw_big_mode = 2;
    send.yaw_big_target_position = 1.234567890123;
    send.yaw_big_target_velocity = -0.5f;
    send.yaw_big_torque = 0.125f;
    send.roll_mode = 2;
    send.roll_target_position = 0.1f;
    send.roll_target_velocity = -0.2f;
    send.roll_torque = 0.3f;
    send.yaw_small_mode = 2;
    send.yaw_small_target_position = -0.4f;
    send.yaw_small_target_velocity = 0.5f;
    send.yaw_small_torque = -0.6f;
    send.pitch_mode = 2;
    send.pitch_target_position = 0.7f;
    send.pitch_target_velocity = -0.8f;
    send.pitch_torque = 0.9f;
    return send;
  }

  SentryReceivePacket vectorUplinkPacket() {
    SentryReceivePacket rx{};
    rx.bullet_velocity = 27.5f;
    rx.yaw_big_position = 12.345678901234;
    rx.yaw_big_velocity = -1.25f;
    rx.yaw_big_torque = 0.25f;
    rx.yaw_big_temperature = 42;
    rx.roll_position = 0.125f;
    rx.roll_velocity = -0.5f;
    rx.roll_torque = -0.75f;
    rx.roll_temperature = 33;
    rx.yaw_small_position = -0.25f;
    rx.yaw_small_velocity = 0.75f;
    rx.yaw_small_torque = 0.5f;
    rx.yaw_small_temperature = 27;
    rx.pitch_position = 0.375f;
    rx.pitch_velocity = -0.625f;
    rx.pitch_torque = -0.125f;
    rx.pitch_temperature = 31;
    rx.chassis_imu_yaw = 0.5f;
    rx.chassis_imu_omega = 1.25f;
    rx.chassis_imu_omega_x = 0.1f;
    rx.chassis_imu_omega_y = -0.2f;
    rx.chassis_imu_omega_z = 0.3f;
    rx.chassis_imu_quaternion_w = 0.5f;
    rx.chassis_imu_quaternion_x = 0.5f;
    rx.chassis_imu_quaternion_y = 0.5f;
    rx.chassis_imu_quaternion_z = 0.5f;
    rx.mark = 17;
    rx.color = 1;
    rx.auto_aim_switch = 1;
    rx.gimbal_controllable = static_cast<std::uint8_t>(
        SentryGimbalControl::kUpperControl);
    for (std::size_t i = 0; i < rx.reserved_telemetry.size(); ++i) {
      rx.reserved_telemetry[i] = static_cast<std::uint8_t>((i * 3u + 1u)
                                                           & 0xFFu);
    }
    return rx;
  }

  void testCrcAndDownlinkEncoding() {
    SentrySendPacket send{};
    send.friction_wheel_enable = 1;
    send.fire = 1;
    send.deform_control = static_cast<std::uint8_t>(SentryDeformControl::kFold);
    send.chassis_controllable = static_cast<std::uint8_t>(
        SentryChassisControl::kUpperControl);
    send.displacement_target_velocity_x = 0.5f;
    send.displacement_target_velocity_y = -0.25f;
    send.displacement_target_velocity_yaw = 1.5f;
    send.yaw_big_mode = static_cast<std::uint8_t>(
        SentryAxisMode::kTorquePlusPid);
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

      // 底盘 FRD 与底盘 FLU 的关系：vx_frd == +vx_flu, vy_frd == -vy_flu,
      // wz_frd == -wz_flu。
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
    rx.pitch_position = -0.15f;  // FLU = -(-0.15 - 0.05) = +0.2
    rx.pitch_velocity = -0.3f;   // FLU = +0.3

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
    SentryReceivePacket p1 = vectorUplinkPacket();
    p1.mark = 7;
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
    CHECK(near(decoded[0].bullet_velocity, 27.5));
    CHECK(near(decoded[0].yaw_big_position,
               vectorUplinkPacket().yaw_big_position));
    CHECK(decoded[1].mark == 8u);
    CHECK(near(decoded[1].pitch_position, -0.42));
  }

  void testUplinkEncodeRoundtripAndUnalignedParsing() {
    const auto source = vectorUplinkPacket();
    const auto message = encodeSentryUplink(source, 987654321ull);
    CHECK(message.timestampNs == 987654321ull);
    CHECK(message.size == kSentryUplinkFrameSize);
    CHECK(message.bytes[0] == kSentryFrameHeader1);
    CHECK(message.bytes[1] == kSentryFrameHeader2);
    CHECK(message.bytes[2] == kSentryProtocolVersion);
    CHECK(message.bytes[3] == kSentryUplinkDataSize);
    CHECK(verifySentryCrc8(message.bytes.data(), message.size));

    SentryFrameParser parser;
    std::vector<SentryReceivePacket> packets;
    CHECK(parser.feed(message, packets) == 1u);
    CHECK(packets.size() == 1u);
    if (!packets.empty()) {
      const auto& decoded = packets.front();
      CHECK(decoded.frame_header1 == kSentryFrameHeader1);
      CHECK(decoded.frame_header2 == kSentryFrameHeader2);
      CHECK(decoded.protocol_version == kSentryProtocolVersion);
      CHECK(decoded.data_size == kSentryUplinkDataSize);
      CHECK(near(decoded.yaw_big_position, source.yaw_big_position, 1e-12));
      CHECK(near(decoded.bullet_velocity, source.bullet_velocity));
      CHECK(decoded.mark == source.mark);
      CHECK(decoded.gimbal_controllable == source.gimbal_controllable);
      CHECK(std::memcmp(decoded.reserved_telemetry.data(),
                        source.reserved_telemetry.data(),
                        source.reserved_telemetry.size())
            == 0);
      CHECK(decoded.crc8 == message.bytes[kSentryUplinkFrameSize - 1u]);
    }

    // 非对齐源地址解析与 memcpy 读取 packed 结构体。
    std::vector<std::uint8_t> shifted(1 + kSentryUplinkFrameSize);
    std::memcpy(shifted.data() + 1, message.bytes.data(),
                kSentryUplinkFrameSize);
    SentryFrameParser unaligned_parser;
    std::vector<SentryReceivePacket> unaligned_packets;
    CHECK(unaligned_parser.feed(shifted.data() + 1, kSentryUplinkFrameSize,
                                unaligned_packets)
          == 1u);
    CHECK(unaligned_packets.size() == 1u);
    SentryReceivePacket unpacked{};
    std::memcpy(&unpacked, shifted.data() + 1, kSentryUplinkFrameSize);
    CHECK(unpacked.mark == source.mark);
    CHECK(near(unpacked.yaw_big_position, source.yaw_big_position, 1e-12));

    // 超长垃圾输入后仍可恢复同步。
    SentryFrameParser long_parser;
    std::vector<std::uint8_t> huge(8192, 0x5A);
    std::vector<SentryReceivePacket> huge_packets;
    long_parser.feed(huge.data(), huge.size(), huge_packets);
    long_parser.feed(message.bytes.data(), message.size, huge_packets);
    CHECK(huge_packets.size() == 1u);
    CHECK(long_parser.decodedFrames() == 1u);
  }

  void testFeedbackDecodeAndValidity() {
    SentryFrameCalibration cal{};
    cal.yaw_big_sign = -1.0;
    cal.yaw_big_zero_rad = 0.2;
    cal.roll_sign = 1.0;
    cal.roll_zero_rad = -0.1;
    cal.yaw_small_sign = -1.0;
    cal.yaw_small_zero_rad = 0.05;
    cal.pitch_sign = 1.0;
    cal.pitch_zero_rad = -0.2;

    SentryReceivePacket rx = vectorUplinkPacket();
    rx.yaw_big_position = 20.0 * 2.0 * kPi + 0.3;
    rx.yaw_big_velocity = 0.4f;
    rx.roll_position = 0.1f;
    rx.roll_velocity = 0.2f;
    rx.yaw_small_position = 0.05f;
    rx.yaw_small_velocity = -0.6f;
    rx.pitch_position = -0.1f;
    rx.pitch_velocity = 0.8f;

    ReceiveMeta meta{};
    meta.receive_ns = 1000000000;
    meta.transport_delay_ns = 2000000;
    meta.uncertainty_ns = 5000000;
    meta.session = 7;
    meta.sequence = 3;
    FeedbackDecodeStats stats;
    const auto feedback = decodeFeedback(rx, meta, cal, &stats);
    CHECK(feedback.has_value());
    if (feedback) {
      CHECK(feedback->sample_ns == 998000000);
      CHECK(feedback->receive_ns == 1000000000);
      CHECK(feedback->uncertainty_ns == 5000000);
      CHECK(feedback->session == 7 && feedback->sequence == 3);
      CHECK(feedback->bigYawValid() && feedback->rollValid()
            && feedback->smallYawValid() && feedback->pitchValid()
            && feedback->chassisImuValid() && feedback->timestampValid());
      CHECK(near(feedback->yaw_big.position_rad,
                 -(20.0 * 2.0 * kPi + 0.3 - 0.2), 1e-12));
      CHECK(near(feedback->yaw_big.velocity_radps, -0.4));
      CHECK(near(feedback->roll.position_rad, 0.2));
      CHECK(near(feedback->yaw_small.position_rad, 0.0));
      CHECK(near(feedback->yaw_small.velocity_radps, 0.6));
      CHECK(near(feedback->pitch.position_rad, 0.1));
      CHECK(near(feedback->pitch.velocity_radps, 0.8));
      CHECK(feedback->chassis_orientation.coeffs().allFinite());
      CHECK(std::abs(feedback->chassis_orientation.norm() - 1.0) < 1e-6);
    }
    CHECK(stats.packets == 1u && stats.dropped_frames == 0u);

    // 全零四元数：清除 IMU 有效位但不丢弃编码器反馈，也不伪造单位四元数。
    SentryReceivePacket zero_imu = vectorUplinkPacket();
    zero_imu.chassis_imu_quaternion_w = 0.0f;
    zero_imu.chassis_imu_quaternion_x = 0.0f;
    zero_imu.chassis_imu_quaternion_y = 0.0f;
    zero_imu.chassis_imu_quaternion_z = 0.0f;
    const auto zero_feedback = decodeFeedback(zero_imu, meta, cal);
    CHECK(zero_feedback.has_value());
    if (zero_feedback) {
      CHECK(!zero_feedback->chassisImuValid());
      CHECK(zero_feedback->bigYawValid() && zero_feedback->rollValid()
            && zero_feedback->smallYawValid() && zero_feedback->pitchValid());
      CHECK(zero_feedback->chassis_orientation.coeffs().isZero());
      CHECK(zero_feedback->chassis_gyro.isZero());
    }

    // 非有限关节值整帧拒收。
    SentryReceivePacket nan_packet = vectorUplinkPacket();
    nan_packet.pitch_position = std::numeric_limits<float>::quiet_NaN();
    FeedbackDecodeStats reject_stats;
    CHECK(!decodeFeedback(nan_packet, meta, cal, &reject_stats).has_value());
    CHECK(reject_stats.invalid_packets == 1u);
    SentryReceivePacket inf_packet = vectorUplinkPacket();
    inf_packet.roll_velocity = std::numeric_limits<float>::infinity();
    CHECK(!decodeFeedback(inf_packet, meta, cal).has_value());

    // 非法符号只允许 ±1。
    SentryFrameCalibration bad_cal = cal;
    bad_cal.yaw_big_sign = 0.5;
    CHECK(!decodeFeedback(rx, meta, bad_cal).has_value());
    bad_cal = cal;
    bad_cal.roll_sign = std::numeric_limits<double>::quiet_NaN();
    CHECK(!decodeFeedback(rx, meta, bad_cal).has_value());

    // 时间元数据非法时仅清除时间戳有效位。
    ReceiveMeta bad_time = meta;
    bad_time.transport_delay_ns = -1;
    const auto no_time = decodeFeedback(rx, bad_time, cal);
    CHECK(no_time.has_value() && !no_time->timestampValid());
    // 接收时刻早于延迟导致采样时刻为负。
    ReceiveMeta negative_sample = meta;
    negative_sample.receive_ns = 1000;
    negative_sample.transport_delay_ns = 2000;
    const auto negative = decodeFeedback(rx, negative_sample, cal);
    CHECK(negative.has_value() && !negative->timestampValid());

    // mark 模 256 跳号与回绕统计。
    FeedbackDecodeStats mark_stats;
    std::uint8_t marks[] = {254, 255, 0, 3, 3, 4};
    for (const auto mark : marks) {
      SentryReceivePacket p = vectorUplinkPacket();
      p.mark = mark;
      CHECK(decodeFeedback(p, meta, cal, &mark_stats).has_value());
    }
    CHECK(mark_stats.packets == 6u);
    CHECK(mark_stats.dropped_frames == 2u);
    CHECK(mark_stats.mark_gap_events == 1u);
    CHECK(mark_stats.duplicate_marks == 1u);
  }

  void testDownlinkFrameEncodingAndDecodingCorruption() {
    const auto send = vectorDownlinkPacket();
    const auto wire = encodeSentryDownlink(send, 42);
    CHECK(wire.size == 77u);
    CHECK(wire.bytes[0] == 0x42u && wire.bytes[1] == 0x52u
          && wire.bytes[2] == 0x05u && wire.bytes[3] == 0x48u);
    CHECK(verifySentryCrc8(wire.bytes.data(), wire.size));
    SentrySendPacket decoded{};
    std::memcpy(&decoded, wire.bytes.data(), 77);
    CHECK(near(decoded.displacement_target_velocity_x,
               send.displacement_target_velocity_x, 1e-6));
    CHECK(near(decoded.yaw_big_target_position, send.yaw_big_target_position,
               1e-12));
    CHECK(decoded.pitch_mode == send.pitch_mode);
  }

  void emitVectors() {
    const auto message = encodeSentryDownlink(vectorDownlinkPacket(), 0);
    std::ostringstream downlink;
    downlink << std::hex << std::setfill('0');
    for (std::size_t i = 0; i < message.size; ++i) {
      downlink << std::setw(2) << static_cast<unsigned>(message.bytes[i]);
    }
    const auto uplink_message = encodeSentryUplink(vectorUplinkPacket(), 0);
    std::ostringstream uplink;
    uplink << std::hex << std::setfill('0');
    for (std::size_t i = 0; i < uplink_message.size; ++i) {
      uplink << std::setw(2) << static_cast<unsigned>(uplink_message.bytes[i]);
    }
    std::ostringstream table;
    table << std::hex << std::setfill('0');
    const auto& crc_table = sentryCrc8Table();
    for (std::size_t i = 0; i < crc_table.size(); ++i) {
      table << std::setw(2) << static_cast<unsigned>(crc_table[i]);
    }
    std::cout << "downlink=" << downlink.str() << '\n'
              << "uplink=" << uplink.str() << '\n'
              << "crc_table=" << table.str() << '\n';
  }
}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::strcmp(argv[1], "--emit-vectors") == 0) {
    emitVectors();
    return 0;
  }
  testCrcAndDownlinkEncoding();
  testChassisFrameTransformAgainstBoard2();
  testGimbalAndAimCalibration();
  testStreamParserAcrossUsbChunks();
  testUplinkEncodeRoundtripAndUnalignedParsing();
  testFeedbackDecodeAndValidity();
  testDownlinkFrameEncodingAndDecodingCorruption();
  std::cout << "sentry protocol tests passed\n";
  return 0;
}
