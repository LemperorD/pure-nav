#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "geometry/vehicle_frame_state.hpp"
#include "simulation/bridge/sim_mcu.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure;
  using namespace pure::simulation;
  constexpr double kPi = 3.14159265358979323846;

  JointReadback jointsAt(double yaw, double yaw_rate, double roll = 0.0,
                         double roll_rate = 0.0, double small = 0.0,
                         double small_rate = 0.0, double pitch = 0.0,
                         double pitch_rate = 0.0) {
    JointReadback joints;
    joints.yaw_big = {yaw, yaw_rate};
    joints.roll = {roll, roll_rate};
    joints.yaw_small = {small, small_rate};
    joints.pitch = {pitch, pitch_rate};
    return joints;
  }

  ImuReadback imuAt(double yaw = 0.0, double omega_z = 0.0) {
    ImuReadback imu;
    imu.orientation = Eigen::Quaterniond(
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
    imu.angular_velocity = Eigen::Vector3d(0.0, 0.0, omega_z);
    return imu;
  }

  void testUplinkPackagingAndTwoFourAxis() {
    SimMcuConfig two_axis;
    two_axis.four_axis = false;
    two_axis.feedback_rate_hz = 500.0;
    SimMcu mcu(two_axis);
    driver::SentryFrameParser parser;
    mcu.observe(jointsAt(0.3, 1.2, 0.4, -0.5, -0.2, 0.6, 0.1, 0.2),
                imuAt(0.7, 0.9), 0);
    const auto first = mcu.nextUplink();
    CHECK(first.has_value());
    CHECK(first->size == driver::kSentryUplinkFrameSize);
    CHECK(first->bytes[0] == 0x42u && first->bytes[1] == 0x52u
          && first->bytes[2] == 0x05u && first->bytes[3] == 0xEEu);
    CHECK(driver::verifySentryCrc8(first->bytes.data(), first->size));
    std::vector<driver::SentryReceivePacket> packets;
    CHECK(parser.feed(*first, packets) == 1u);
    CHECK(packets.size() == 1u);
    if (!packets.empty()) {
      const auto& p = packets.front();
      CHECK_NEAR(p.yaw_big_position, 0.3, 1e-6);
      CHECK_NEAR(static_cast<double>(p.yaw_big_velocity), 1.2, 1e-6);
      CHECK_NEAR(static_cast<double>(p.roll_position), 0.0, 1e-9);
      CHECK_NEAR(static_cast<double>(p.roll_velocity), 0.0, 1e-9);
      CHECK_NEAR(static_cast<double>(p.yaw_small_position), 0.0, 1e-9);
      CHECK_NEAR(static_cast<double>(p.yaw_small_velocity), 0.0, 1e-9);
      CHECK_NEAR(static_cast<double>(p.pitch_position), 0.1, 1e-6);
      CHECK_NEAR(static_cast<double>(p.chassis_imu_omega_z), 0.9, 1e-6);
      CHECK_NEAR(static_cast<double>(p.chassis_imu_quaternion_w),
                 std::cos(0.35), 1e-5);
    }

    SimMcuConfig four_axis;
    four_axis.four_axis = true;
    SimMcu four(four_axis);
    four.observe(jointsAt(0.3, 1.2, 0.4, -0.5, -0.2, 0.6, 0.1, 0.2),
                 imuAt(0.7, 0.9), 0);
    const auto wire = four.nextUplink();
    CHECK(wire.has_value());
    std::vector<driver::SentryReceivePacket> four_packets;
    driver::SentryFrameParser four_parser;
    CHECK(four_parser.feed(*wire, four_packets) == 1u);
    if (!four_packets.empty()) {
      CHECK_NEAR(static_cast<double>(four_packets[0].roll_position), 0.4, 1e-6);
      CHECK_NEAR(static_cast<double>(four_packets[0].roll_velocity), -0.5,
                 1e-6);
      CHECK_NEAR(static_cast<double>(four_packets[0].yaw_small_position), -0.2,
                 1e-6);
      CHECK_NEAR(static_cast<double>(four_packets[0].yaw_small_velocity), 0.6,
                 1e-6);
    }
    CHECK(mcu.stats().uplink_frames >= 1);
    CHECK(four.stats().uplink_frames == 1);
  }

  void testClosedLoopFeedbackAndState() {
    SimMcuConfig config;
    config.feedback_rate_hz = 500.0;
    config.four_axis = true;
    SimMcu mcu(config);
    driver::SentryFrameParser parser;
    driver::SentryFrameCalibration frame_cal{};
    common::VehicleCalibration vehicle_cal;
    vehicle_cal.yaw_big.parent_from_axis.translation() = Eigen::Vector3d(
        0.0, 0.0, 0.16);
    vehicle_cal.pitch.parent_from_axis.translation() = Eigen::Vector3d(0.0, 0.0,
                                                                       0.16);
    vehicle_cal.gimbal_mount.parent = "gimbal_big_yaw";
    vehicle_cal.gimbal_mount.parent_from_imu.translation() = Eigen::Vector3d(
        0.225, 0.0, 0.107);
    common::VehicleFrameState frames(vehicle_cal);
    std::uint64_t session = 42;
    std::uint64_t sequence = 0;
    double last_yaw_position = 0.0;
    std::int64_t last_sample_ns = 0;
    int delivered = 0;
    for (int step = 0; step <= 200; ++step) {
      const std::int64_t time_ns = step * 1000000LL;
      const double angle = 0.02 * static_cast<double>(step);
      mcu.observe(jointsAt(angle, 0.5, 0.1, 0.2, -0.05, 0.3, 0.04, -0.1),
                  imuAt(angle * 0.5, 0.5), time_ns);
      while (const auto message = mcu.nextUplink()) {
        const auto sample_ns = mcu.lastUplinkSampleNs();
        driver::ReceiveMeta meta;
        meta.receive_ns = static_cast<std::int64_t>(message->timestampNs);
        meta.transport_delay_ns =
            static_cast<std::int64_t>(message->timestampNs) - sample_ns;
        meta.uncertainty_ns = 5000000;
        meta.session = session;
        meta.sequence = ++sequence;
        std::vector<driver::SentryReceivePacket> decoded;
        parser.feed(*message, decoded);
        CHECK(decoded.size() == 1u);
        if (decoded.empty()) {
          continue;
        }
        const auto feedback = driver::decodeFeedback(decoded.front(), meta,
                                                     frame_cal);
        CHECK(feedback.has_value());
        if (!feedback) {
          continue;
        }
        CHECK(feedback->sample_ns == sample_ns);
        CHECK(feedback->sample_ns == time_ns);
        const auto status = frames.ingest(*feedback);
        CHECK(status == common::PushStatus::kAccepted
              || status == common::PushStatus::kNewSession);
        last_yaw_position = feedback->yaw_big.position_rad;
        last_sample_ns = feedback->sample_ns;
        ++delivered;
      }
    }
    CHECK(delivered > 90);
    CHECK(parser.decodedFrames() == static_cast<std::uint64_t>(delivered));
    CHECK(std::abs(last_yaw_position - 0.02 * 200.0) < 1e-6);
    const auto snapshot = frames.sample(last_sample_ns, session,
                                        common::MountKind::kGimbal);
    CHECK(snapshot.has_value());
    if (snapshot) {
      CHECK_NEAR(snapshot->base_from_big_yaw.translation().z(), 0.16, 1e-6);
      CHECK_NEAR(snapshot->relative_angular_velocity.z(), -0.5, 1e-6);
    }
    // 四轴 roll/small_yaw 数据也进入快照链。
    CHECK(frames.historySize() > 100);
  }

  void testDelayDropReorderAndDisconnect() {
    SimMcuConfig delayed;
    delayed.delay_ms = 20.0;
    delayed.feedback_rate_hz = 500.0;
    SimMcu mcu(delayed);
    for (int step = 0; step < 20; ++step) {
      mcu.observe(jointsAt(0.01 * step, 0.0), imuAt(), step * 1000000LL);
      CHECK(!mcu.nextUplink().has_value());
    }
    mcu.observe(jointsAt(0.2, 0.0), imuAt(), 20000000);
    const auto delivered = mcu.nextUplink();
    CHECK(delivered.has_value());
    if (delivered) {
      const auto receive_ns = static_cast<std::int64_t>(delivered->timestampNs);
      CHECK_NEAR(static_cast<double>(receive_ns - mcu.lastUplinkSampleNs()),
                 20000000.0, 1.0);
    }
    CHECK(mcu.stats().delivered_frames == 1);

    // 高丢包率：生成帧数大于交付帧数，且编码 mark 仍递增。
    SimMcuConfig lossy;
    lossy.drop_probability = 0.5;
    lossy.seed = 7;
    SimMcu dropping(lossy);
    for (int step = 0; step <= 100; ++step) {
      dropping.observe(jointsAt(0.0, 0.0), imuAt(), step * 1000000LL);
      while (dropping.nextUplink()) {
      }
    }
    CHECK(dropping.stats().uplink_frames > 40);
    CHECK(dropping.stats().dropped_frames > 0);
    CHECK(dropping.stats().delivered_frames
          == dropping.stats().uplink_frames - dropping.stats().dropped_frames);

    // 乱序：delay=0、每帧都 reorder 时后一帧先于前一帧交付。
    SimMcuConfig reorder;
    reorder.reorder_probability = 0.5;
    reorder.feedback_rate_hz = 500.0;
    reorder.seed = 3;
    SimMcu reordered(reorder);
    std::vector<std::int64_t> sample_order;
    for (int step = 0; step <= 100; ++step) {
      reordered.observe(jointsAt(0.1 * step, 0.0), imuAt(), step * 1000000LL);
      while (const auto msg = reordered.nextUplink()) {
        (void)msg;
        sample_order.push_back(reordered.lastUplinkSampleNs());
      }
    }
    CHECK(reordered.stats().reordered_frames > 0);
    CHECK(sample_order.size() >= 4);
    bool found_inversion = false;
    for (std::size_t i = 1; i < sample_order.size(); ++i) {
      if (sample_order[i] < sample_order[i - 1]) {
        found_inversion = true;
      }
    }
    CHECK(found_inversion);

    // 断流后不再生成新帧。
    SimMcu disconnected;
    for (int step = 0; step <= 10; ++step) {
      disconnected.observe(jointsAt(0.0, 0.0), imuAt(), step * 1000000LL);
      disconnected.nextUplink();
    }
    disconnected.setConnected(false);
    const auto before = disconnected.stats().uplink_frames;
    for (int step = 11; step <= 30; ++step) {
      disconnected.observe(jointsAt(0.0, 0.0), imuAt(), step * 1000000LL);
      CHECK(!disconnected.nextUplink().has_value());
    }
    CHECK(disconnected.stats().uplink_frames == before);
  }

  driver::SerialMessage makeDownlink(double vx, double vy, double yaw,
                                     driver::SentryChassisControl control) {
    driver::SentrySendPacket packet{};
    pure::core::ChassisCommand command;
    command.status = pure::core::DataStatus::kValid;
    command.valid_until_ns = 1000000000000LL;
    command.linear_velocity = {vx, vy, 0.0};
    command.yaw_rate_rps = yaw;
    driver::SentryFrameCalibration calibration{};
    driver::fillSentryChassisVelocity(command, 0, 0.0, calibration, packet,
                                      control);
    // fill with angle 0 writes cloud=base; rewrite raw values directly so this
    // helper is independent of fill's rotation.
    packet.displacement_target_velocity_x = static_cast<float>(vx);
    packet.displacement_target_velocity_y = static_cast<float>(vy);
    packet.displacement_target_velocity_yaw = static_cast<float>(yaw);
    packet.chassis_controllable = static_cast<std::uint8_t>(control);
    return driver::encodeSentryDownlink(packet, 1000);
  }

  void testDownlinkProfiles() {
    const double theta = 0.6;
    SimMcuConfig si_config;
    si_config.profile = "si_contract";
    SimMcu si(si_config);
    si.observe(jointsAt(theta, 0.0), imuAt(), 0);
    const auto downlink = makeDownlink(
        0.5, -0.25, 2.0, driver::SentryChassisControl::kUpperControl);
    CHECK(si.accept(downlink, 1000));
    const auto si_cmd = si.lastCommand();
    CHECK(si_cmd.valid && si_cmd.crc_ok);
    CHECK(si_cmd.board2_full_auto_branch && !si_cmd.fallback_branch_used);
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    CHECK_NEAR(si_cmd.linear.x(), c * 0.5 - s * (-0.25), 1e-5);
    CHECK_NEAR(si_cmd.linear.y(), s * 0.5 + c * (-0.25), 1e-5);
    CHECK_NEAR(si_cmd.yaw_rate_rps, 2.0, 1e-5);
    CHECK(si.stats().downlink_accepted == 1);

    // 过洞锁只锁平移，yaw 仍透传。
    SimMcu locked_mcu;
    locked_mcu.observe(jointsAt(theta, 0.0), imuAt(), 0);
    const auto locked = makeDownlink(0.5, -0.25, 2.0,
                                     driver::SentryChassisControl::kMcuLocked);
    CHECK(locked_mcu.accept(locked, 1000));
    CHECK(locked_mcu.lastCommand().linear.norm() < 1e-9);
    CHECK_NEAR(locked_mcu.lastCommand().yaw_rate_rps, 2.0, 1e-5);

    // 帧损坏/非有限值拒绝并保持上一条命令。
    const auto previous = si.lastCommand();
    auto corrupted = downlink;
    corrupted.bytes[12] ^= 0xFFu;
    CHECK(!si.accept(corrupted, 1000));
    CHECK(si.stats().downlink_crc_errors == 1);
    CHECK(si.lastCommand().linear == previous.linear);
    {
      driver::SentrySendPacket bad{};
      bad.displacement_target_velocity_x =
          std::numeric_limits<float>::quiet_NaN();
      const auto wire = driver::encodeSentryDownlink(bad, 0);
      SimMcu healthy;
      CHECK(!healthy.accept(wire, 0));
      CHECK(healthy.stats().downlink_crc_errors == 1);
    }

    SimMcuConfig firmware_config;
    firmware_config.profile = "firmware_snapshot";
    SimMcu firmware(firmware_config);
    firmware.observe(jointsAt(theta, 0.0), imuAt(), 0);
    CHECK(firmware.accept(downlink, 1000));
    const auto fw = firmware.lastCommand();
    CHECK(fw.valid && fw.crc_ok);
    CHECK(!fw.board1_auto_aim_flag && !fw.board1_total_or_partial_flag);
    CHECK(!fw.board2_full_auto_branch && fw.fallback_branch_used);
    CHECK(fw.full_auto_coordinate_zero);
    CHECK_NEAR(fw.linear.x(), (c * 0.5 - s * (-0.25)) / 1000.0, 1e-9);
    CHECK_NEAR(fw.linear.y(), (s * 0.5 + c * (-0.25)) / 1000.0, 1e-9);
    CHECK_NEAR(fw.yaw_rate_rps, 2.0 / 300.0, 1e-7);
    CHECK_NEAR(fw.linear_scale_applied, 1000.0, 1e-12);
    CHECK_NEAR(fw.yaw_rate_scale_applied, 300.0, 1e-12);
    CHECK_NEAR(fw.board1_x_velocity, -0.5, 1e-6);
    CHECK_NEAR(fw.board1_z_rotation, -2.0, 1e-6);

    // 旧固件若上位机按 1000/300 标定预缩放，物理命令保持一致。
    SimMcuConfig scaled_config;
    scaled_config.profile = "firmware_snapshot";
    SimMcu scaled(scaled_config);
    scaled.observe(jointsAt(theta, 0.0), imuAt(), 0);
    const auto scaled_downlink = makeDownlink(
        0.5 * 1000.0, -0.25 * 1000.0, 2.0 * 300.0,
        driver::SentryChassisControl::kUpperControl);
    CHECK(scaled.accept(scaled_downlink, 1000));
    const auto scaled_cmd = scaled.lastCommand();
    CHECK_NEAR(scaled_cmd.linear.x(), c * 0.5 - s * (-0.25), 1e-5);
    CHECK_NEAR(scaled_cmd.linear.y(), s * 0.5 + c * (-0.25), 1e-5);
    CHECK_NEAR(scaled_cmd.yaw_rate_rps, 2.0, 1e-5);
  }

  void testZeroBiasInjection() {
    SimMcuConfig config;
    config.yaw_big_zero_bias_deg = 1.0;
    config.feedback_rate_hz = 500.0;
    SimMcu mcu(config);
    mcu.observe(jointsAt(0.2, 0.0), imuAt(), 0);
    const auto message = mcu.nextUplink();
    CHECK(message.has_value());
    if (!message) {
      return;
    }
    std::vector<driver::SentryReceivePacket> packets;
    driver::SentryFrameParser parser;
    CHECK(parser.feed(*message, packets) == 1u);
    CHECK(!packets.empty());
    if (packets.empty()) {
      return;
    }
    driver::ReceiveMeta meta;
    meta.receive_ns = static_cast<std::int64_t>(message->timestampNs);
    meta.session = 1;
    meta.sequence = 1;
    driver::SentryFrameCalibration calibration{};
    const auto feedback = driver::decodeFeedback(packets.front(), meta,
                                                 calibration);
    CHECK(feedback.has_value());
    if (feedback) {
      CHECK_NEAR(feedback->yaw_big.position_rad, 0.2 + kPi / 180.0, 1e-6);
    }
  }
}  // namespace

int main() {
  pure_nav_test::run("SimMcu uplink 243B packaging",
                     testUplinkPackagingAndTwoFourAxis);
  pure_nav_test::run("SimMcu feedback closed loop",
                     testClosedLoopFeedbackAndState);
  pure_nav_test::run("SimMcu delay/drop/reorder/disconnect",
                     testDelayDropReorderAndDisconnect);
  pure_nav_test::run("SimMcu downlink profiles", testDownlinkProfiles);
  pure_nav_test::run("SimMcu zero-bias injection", testZeroBiasInjection);
  return pure_nav_test::summary();
}
