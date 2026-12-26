#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

#include "simulation/backends/gazebo_sim/rotor_control.hpp"
#include "test_check.hpp"

namespace {
  using namespace pure::simulation;
  constexpr double kPi = 3.14159265358979323846;

  template <typename F>
  bool rejects(F callable) {
    try {
      callable();
    } catch (const std::invalid_argument&) {
      return true;
    }
    return false;
  }

  void testAnalyticRotors() {
    RotorSpec outpost;
    outpost.mode = RotorMode::kOutpost;
    outpost.model_name = "pn_outpost";
    outpost.initial_angle_rad = 0.3;
    for (double direction : {1.0, -1.0}) {
      outpost.direction = direction;
      const double speed = direction * 0.8 * kPi;
      for (double t : {0.0, 0.25, 1.0, 3.5}) {
        const auto setpoint = evaluateRotor(outpost, t);
        CHECK_NEAR(setpoint.velocity_radps, speed, 1e-12);
        CHECK_NEAR(setpoint.angle_rad, outpost.initial_angle_rad + speed * t,
                   1e-12);
      }
    }

    RotorSpec small;
    small.mode = RotorMode::kRuneSmall;
    small.model_name = "pn_rune";
    small.initial_angle_rad = -0.2;
    small.direction = -1.0;
    const auto smallSetpoint = evaluateRotor(small, 2.4);
    CHECK_NEAR(smallSetpoint.velocity_radps, -kPi / 3.0, 1e-12);
    CHECK_NEAR(smallSetpoint.angle_rad,
               small.initial_angle_rad - kPi / 3.0 * 2.4, 1e-12);

    // Large rune: compare analytic integral against fine numerical
    // integration of omega(t)=s*(a sin(k t + phi)+b), and reject omega*t.
    RotorSpec large;
    large.mode = RotorMode::kRuneLarge;
    large.model_name = "pn_rune";
    large.initial_angle_rad = 0.15;
    large.direction = -1.0;
    large.amplitude_radps = 0.9;
    large.frequency_radps = 1.9;
    large.phase_rad = 0.4;
    const double a = large.amplitude_radps;
    const double k = large.frequency_radps;
    const double phi = large.phase_rad;
    const double b = 2.090 - a;
    const double end = 3.2;
    const int steps = 200000;
    double integral = 0.0;
    for (int i = 0; i < steps; ++i) {
      const double t0 = end * i / steps;
      const double t1 = end * (i + 1) / steps;
      const double omega0 = -1.0 * (a * std::sin(k * t0 + phi) + b);
      const double omega1 = -1.0 * (a * std::sin(k * t1 + phi) + b);
      integral += 0.5 * (omega0 + omega1) * (t1 - t0);
    }
    const auto setpoint = evaluateRotor(large, end);
    CHECK_NEAR(setpoint.angle_rad, 0.15 + integral, 2e-5);
    CHECK_NEAR(setpoint.velocity_radps,
               -1.0 * (a * std::sin(k * end + phi) + b), 1e-12);
    const double wrong = 0.15
                       + (-1.0 * (a * std::sin(k * end + phi) + b)) * end;
    CHECK(std::abs(setpoint.angle_rad - wrong) > 0.2);
    // Forward direction analytic formula matches closed form.
    large.direction = 1.0;
    const auto forward = evaluateRotor(large, end);
    const double expected = 0.15 + b * end
                          + a / k * (std::cos(phi) - std::cos(k * end + phi));
    CHECK_NEAR(forward.angle_rad, expected, 1e-12);
  }

  void testValidation() {
    RotorSpec bad;
    bad.model_name = "x";
    bad.direction = 2.0;
    CHECK(rejects([&] { validateRotorSpec(bad); }));
    bad.direction = 1.0;
    bad.constant_speed_radps = std::numeric_limits<double>::quiet_NaN();
    CHECK(rejects([&] { validateRotorSpec(bad); }));
    bad.constant_speed_radps = 0.0;
    bad.mode = RotorMode::kRuneLarge;
    bad.amplitude_radps = 0.9;
    bad.frequency_radps = 0.0;
    CHECK(rejects([&] { validateRotorSpec(bad); }));
    bad.frequency_radps = 1.9;
    validateRotorSpec(bad);
    CHECK(rejects([&] { evaluateRotor(bad, std::nan("")); }));
    CHECK(rejects([] { RotorControl empty({}); }));
  }

  void testControlConstruction() {
    RotorSpec spec;
    spec.mode = RotorMode::kOutpost;
    spec.model_name = "pn_outpost";
    spec.initial_angle_rad = 0.2;
    spec.constant_speed_radps = 0.8 * kPi;
    RotorControl control({spec});
    const auto feedback = control.feedback();
    CHECK(feedback.size() == 1);
    CHECK(feedback.front().mode == RotorMode::kOutpost);
    CHECK(feedback.front().model_name == "pn_outpost");
    CHECK_NEAR(feedback.front().theoretical_angle_rad, 0.2, 1e-12);
    control.reset();
    CHECK(control.feedback().size() == 1);
  }
}  // namespace

int main() {
  try {
    testAnalyticRotors();
    testValidation();
    testControlConstruction();
    std::cout << "rotor_control: analytic integration, direction and "
                 "validation passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
