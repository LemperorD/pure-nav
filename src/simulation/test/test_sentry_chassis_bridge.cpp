#include <cmath>

#include "simulation/bridge/sentry_chassis_bridge.hpp"
#include "test_check.hpp"

using pure::core::ChassisCommand;
using pure::core::DataStatus;
using pure::driver::SentryChassisControl;
using pure::driver::SentryFrameCalibration;
using pure::simulation::SentryChassisBridge;

static void testRoundTripAngles() {
  SentryChassisBridge bridge;
  const double kPi = std::acos(-1.0);
  const double angles[] = {0.0, 0.7, kPi / 2.0, -kPi / 2.0, kPi, -kPi};
  for (double theta : angles) {
    ChassisCommand cmd{};
    cmd.status = DataStatus::kValid;
    cmd.header.stamp_ns = 1000;
    cmd.valid_until_ns = 200000;
    cmd.linear_velocity = {0.65, -0.35, 0.0};
    cmd.yaw_rate_rps = 5.5;

    const auto decoded = bridge.roundTrip(cmd, 2000, theta);
    CHECK(decoded.valid && decoded.crc_ok);
    CHECK_NEAR(decoded.linear.x(), 0.65, 1e-5);
    CHECK_NEAR(decoded.linear.y(), -0.35, 1e-5);
    CHECK_NEAR(decoded.angular.z(), 5.5, 1e-5);
  }
  CHECK(bridge.frames() == 6u);
  CHECK(bridge.crcErrors() == 0u);
}

static void testExpiryLockAndCorruption() {
  SentryFrameCalibration cal{};
  cal.linear_velocity_scale = 1000.0;
  cal.yaw_rate_scale = 300.0;
  SentryChassisBridge bridge(cal);

  ChassisCommand cmd{};
  cmd.status = DataStatus::kValid;
  cmd.header.stamp_ns = 1000;
  cmd.valid_until_ns = 5000;
  cmd.linear_velocity = {0.5, 0.25, 0.0};
  cmd.yaw_rate_rps = -4.0;

  // Locked mode suppresses translation while keeping spin yaw rate.
  const auto locked = bridge.roundTrip(cmd, 2000, 1.1,
                                       SentryChassisControl::kMcuLocked);
  CHECK(locked.valid && locked.crc_ok);
  CHECK(locked.chassis_control == SentryChassisControl::kMcuLocked);
  CHECK_NEAR(locked.linear.x(), 0.0, 1e-9);
  CHECK_NEAR(locked.linear.y(), 0.0, 1e-9);
  CHECK_NEAR(locked.angular.z(), -4.0, 1e-4);

  // Expired command outputs zero velocity.
  const auto expired = bridge.roundTrip(cmd, 6000, 0.3);
  CHECK(!expired.valid && expired.crc_ok);
  CHECK_NEAR(expired.linear.norm(), 0.0, 1e-9);
  CHECK_NEAR(expired.angular.z(), 0.0, 1e-9);

  // Corrupted wire frame is rejected with zero velocity.
  pure::driver::SentrySendPacket pkt{};
  pure::driver::fillSentryChassisVelocity(cmd, 2000, 0.3, cal, pkt);
  auto wire = pure::driver::encodeSentryDownlink(pkt, 2000);
  wire.bytes[12] ^= 0xFFu;
  const auto bad = bridge.decodeDownlink(wire, 0.3);
  CHECK(!bad.valid && !bad.crc_ok);
  CHECK_NEAR(bad.linear.norm(), 0.0, 1e-9);
  CHECK_NEAR(bad.angular.z(), 0.0, 1e-9);
  CHECK(bridge.crcErrors() == 1u);
}

int main() {
  pure_nav_test::run("SentryChassisBridge angle round trips",
                     testRoundTripAngles);
  pure_nav_test::run("SentryChassisBridge expiry, lock, and corruption",
                     testExpiryLockAndCorruption);
  return pure_nav_test::summary();
}
