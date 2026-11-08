#include "pure_nav/pid_controller.hpp"
#include <gtest/gtest.h>
#include <limits>

using namespace pure_nav;
namespace {
PidControllerConfig proportional() {
  PidControllerConfig c;
  c.translation_kp = 1;
  c.translation_kd = 0;
  c.rotation_kp = 1;
  c.rotation_kd = 0;
  return c;
}
TEST(PidController, FactoryOwnershipAndReset) {
  auto config = proportional();
  config.translation_kp = 0;
  config.translation_ki = 1;
  std::unique_ptr<INavigationFactory> base = std::make_unique<PidControlFactory>(config);
  const auto& factory = dynamic_cast<const IControlFactory&>(*base);
  auto a = factory.createController(), b = factory.createController();
  ASSERT_NE(a.get(), b.get());
  const Path path{{0, 0, 0}, {2, 0, 0}};
  const auto first = a->control(path, {}, {}, 0.1);
  ASSERT_TRUE(first);
  ASSERT_TRUE(a->control(path, {}, {}, 0.2));
  EXPECT_NEAR(b->control(path, {}, {}, 0.1)->x, first->x, 1e-12);
  a->reset();
  EXPECT_NEAR(a->control(path, {}, {}, 0.1)->x, first->x, 1e-12);
}
TEST(PidController, SparsePathProjectionAndBodyFrame) {
  PidController c(proportional());
  auto out = c.control({{0, 0, 0}, {10, 0, 0}}, {5, 0, pi / 2}, {}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->x, 0, 1e-12);
  EXPECT_NEAR(out->y, -0.3, 1e-12);
}
TEST(PidController, FollowsPolylineRatherThanJumpingToGoal) {
  PidController c(proportional());
  auto out = c.control({{0, 0, 0}, {0, 0, 0}, {0, 2, 0}, {2, 2, 0}}, {}, {}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->x, 0, 1e-12);
  EXPECT_NEAR(out->y, 0.3, 1e-12);
}
TEST(PidController, LimitsTranslationNormAndRotation) {
  auto config = proportional();
  config.translation_kp = config.rotation_kp = 100;
  PidController c(config);
  auto out = c.control({{0, 0, pi}, {5, 5, pi}}, {}, {}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(std::hypot(out->x, out->y), config.max_linear_speed, 1e-12);
  EXPECT_DOUBLE_EQ(std::abs(out->yaw), config.max_angular_speed);
}
TEST(PidController, AlignsFinalHeadingThenStops) {
  PidController c(proportional());
  auto out = c.control({{1, 1, 1}}, {1, 1, 0}, {}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_DOUBLE_EQ(out->x, 0);
  EXPECT_DOUBLE_EQ(out->y, 0);
  EXPECT_GT(out->yaw, 0);
  out = c.control({{1, 1, 1}}, {1, 1, 1}, {}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_DOUBLE_EQ(out->x, 0);
  EXPECT_DOUBLE_EQ(out->y, 0);
  EXPECT_DOUBLE_EQ(out->yaw, 0);
}
TEST(PidController, HeadingWrapUsesShortestRotation) {
  PidController c(proportional());
  auto out = c.control({{0, 0, -pi + 0.1}}, {0, 0, pi - 0.1}, {}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->yaw, 0.2, 1e-12);
}
TEST(PidController, MeasuredVelocityProvidesDamping) {
  auto config = proportional();
  config.translation_kd = 0.5;
  config.rotation_kd = 0.5;
  PidController c(config);
  auto out = c.control({{0, 0, 0}, {10, 0, 0}}, {}, {0.2, 0.1, 0.2}, 0.1);
  ASSERT_TRUE(out);
  EXPECT_NEAR(out->x, 0.2, 1e-12);
  EXPECT_NEAR(out->y, -0.05, 1e-12);
  EXPECT_NEAR(out->yaw, -0.1, 1e-12);
}
TEST(PidController, RejectsBadInputsAndClearsState) {
  auto config = proportional();
  config.translation_ki = 1;
  PidController c(config);
  const Path path{{0, 0, 0}, {2, 0, 0}};
  auto initial = c.control(path, {}, {}, 0.1);
  ASSERT_TRUE(initial);
  EXPECT_FALSE(c.control({}, {}, {}, 0.1));
  EXPECT_FALSE(c.control(path, {}, {}, 0));
  EXPECT_FALSE(c.control(path, {}, {}, -1));
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(c.control(path, {}, {}, nan));
  EXPECT_FALSE(c.control(path, {nan, 0, 0}, {}, 0.1));
  EXPECT_FALSE(c.control(path, {}, {0, inf, 0}, 0.1));
  EXPECT_FALSE(c.control({{0, 0, 0}, {inf, 0, 0}}, {}, {}, 0.1));
  EXPECT_NEAR(c.control(path, {}, {}, 0.1)->x, initial->x, 1e-12);
}
TEST(PidController, RejectsInvalidConfigurationAtFactoryConstruction) {
  auto config = proportional();
  config.max_linear_speed = 0;
  EXPECT_THROW((PidControlFactory{config}), std::invalid_argument);
  config = proportional();
  config.translation_kd = -1;
  EXPECT_THROW((PidController{config}), std::invalid_argument);
  config = proportional();
  config.lookahead_distance = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW((PidControlFactory{config}), std::invalid_argument);
}
TEST(PidController, ClosedLoopConvergesWithVariablePeriod) {
  auto controller = PidControlFactory{}.createController();
  const Path path{{0, 0, 0}, {2, 0, 0}, {2, 2, pi / 2}};
  Pose pose{};
  Velocity measured{};
  for (int i = 0; i < 2000; ++i) {
    const double dt = i % 2 ? 0.02 : 0.04;
    auto command = controller->control(path, pose, measured, dt);
    ASSERT_TRUE(command);
    pose = integrate(pose, *command, dt);
    measured = *command;
  }
  EXPECT_LE(distance(pose, path.back()), 0.05);
  EXPECT_LE(std::abs(wrap(pose.yaw - path.back().yaw)), 0.05);
  EXPECT_DOUBLE_EQ(measured.x, 0);
  EXPECT_DOUBLE_EQ(measured.y, 0);
  EXPECT_DOUBLE_EQ(measured.yaw, 0);
}
TEST(PidPrimitive, UsesActualPeriodClampsIntegralBeforeOutputAndResets) {
  pb_omni_pid_pursuit_controller::PID pid(0.1, 10, -10, 0, 0, 1, 0.5);
  EXPECT_NEAR(pid.calculate(1, 0, 0.2), 0.2, 1e-12);
  EXPECT_NEAR(pid.calculate(1, 0, 1.0), 0.5, 1e-12);
  pid.reset();
  EXPECT_NEAR(pid.calculate(1, 0), 0.1, 1e-12);
  EXPECT_THROW(static_cast<void>(pid.calculate(1, 0, 0)), std::invalid_argument);
}
} // namespace
