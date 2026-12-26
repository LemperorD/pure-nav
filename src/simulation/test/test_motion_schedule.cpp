#include <cmath>
#include <stdexcept>

#include "simulation/bridge/motion_schedule.hpp"
#include "test_check.hpp"

using pure::core::ChassisMotion;
using pure::core::ChassisMotionMode;
using pure::simulation::MotionSchedule;

static void testParseAndAdvance() {
  auto empty = MotionSchedule::parse("");
  CHECK(empty.empty());
  ChassisMotion current{ChassisMotionMode::kPathNormal, 0.0};
  CHECK(!empty.advance(1.0, current));

  auto sched = MotionSchedule::parse("0:4.0, 2.5:0, 5:-6.0, 8:0");
  CHECK(sched.size() == 4u);

  CHECK(sched.advance(0.0, current));
  CHECK(current.mode == ChassisMotionMode::kSpin);
  CHECK_NEAR(current.spin_rate_rps, 4.0, 1e-12);

  CHECK(!sched.advance(1.5, current));
  CHECK(current.mode == ChassisMotionMode::kSpin);

  CHECK(sched.advance(2.5, current));
  CHECK(current.mode == ChassisMotionMode::kPathNormal);
  CHECK_NEAR(current.spin_rate_rps, 0.0, 1e-12);

  CHECK(sched.advance(5.0, current));
  CHECK(current.mode == ChassisMotionMode::kSpin);
  CHECK_NEAR(current.spin_rate_rps, -6.0, 1e-12);

  CHECK(sched.advance(8.0, current));
  CHECK(current.mode == ChassisMotionMode::kPathNormal);
  CHECK(!sched.advance(10.0, current));
}

static void testInvalidInputs() {
  auto expectThrow = [](const char* spec) {
    bool threw = false;
    try {
      (void)MotionSchedule::parse(spec);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    CHECK(threw);
  };
  expectThrow("-1:4.0");
  expectThrow("2:4.0,2:0");
  expectThrow("3:4.0,1:0");
  expectThrow("1:nan");
  expectThrow("1:inf");
  expectThrow("1");
  expectThrow("1:2:3");
  expectThrow("1:2,");
}

int main() {
  pure_nav_test::run("MotionSchedule parse and advance", testParseAndAdvance);
  pure_nav_test::run("MotionSchedule invalid inputs", testInvalidInputs);
  return pure_nav_test::summary();
}
