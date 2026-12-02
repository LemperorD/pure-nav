#include <unistd.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>

#include "imu_calibration/calibrator.hpp"

using namespace imu_calibration;
namespace {
  void check(bool condition, const char* message) {
    if (!condition) {
      throw std::runtime_error(message);
    }
  }
  template <typename Fn>
  void rejects(Fn fn) {
    bool rejected = false;
    try {
      fn();
    } catch (const std::exception&) {
      rejected = true;
    }
    check(rejected, "expected rejection");
  }
  Eigen::Vector3d vec(const YAML::Node& node) {
    return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
  }
  void near(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected,
            double tolerance) {
    check((actual - expected).cwiseAbs().maxCoeff() < tolerance,
          "vector tolerance exceeded");
  }
  Settings quick_settings() {
    Settings s;
    s.still_duration = 0.2;
    s.sample_duration = 0.4;
    s.min_samples = 20;
    return s;
  }
  void test_validation_and_acquisition() {
    Settings s;
    s.gravity = 0;
    rejects([&] { Calibrator c(s); });
    s = Settings{};
    s.min_samples = 2;
    rejects([&] { Calibrator c(s); });
    s = Settings{};
    s.face_angle_deg = 45;
    rejects([&] { Calibrator c(s); });
    s = Settings{};
    s.min_scale = 2;
    rejects([&] { Calibrator c(s); });
    s = Settings{};
    s.gravity = std::numeric_limits<double>::quiet_NaN();
    rejects([&] { Calibrator c(s); });
    rejects([] { Settings::from_yaml(YAML::Load("min_samples: 3.5")); });
    rejects([] { Settings::from_yaml(YAML::Load("gravty: 9.8")); });
    rejects([] { Settings::from_yaml(YAML::Load("[]")); });
    check(Settings::from_yaml(YAML::Load("gravity: 9.81")).gravity == 9.81,
          "settings YAML failed");
    Calibrator cal(quick_settings());
    rejects([&] { cal.solve(); });
    double t = 1;
    const Eigen::Vector3d a(0, 0, 9.80665), x(9.80665, 0, 0),
        zero = Eigen::Vector3d::Zero();
    auto feed = [&](const Eigen::Vector3d& acc, const Eigen::Vector3d& gyro,
                    int count) {
      for (int i = 0; i < count; ++i) {
        cal.add(t += 0.01, acc, gyro, "imu");
      }
    };
    feed(a, zero, 30);
    check(cal.active_face() == 4, "face did not start");
    feed(a, {0.5, 0, 0}, 1);
    check(!cal.active_face() && cal.completed_count() == 0,
          "motion not rejected");
    feed(a, zero, 100);
    check(cal.has_face(4) && cal.completed_count() == 1, "face not completed");
    feed(a, zero, 100);
    check(cal.completed_count() == 1, "duplicate counted");
    feed(x, zero, 30);
    check(cal.active_face() == 0, "next face did not start");
    t += 1;
    feed(x, zero, 1);
    check(!cal.active_face(), "gap did not reset");
    check(cal.add(t, x, zero, "imu")->kind == EventKind::invalid,
          "duplicate accepted");
    check(cal.add(t - 0.5, x, zero, "imu")->kind == EventKind::invalid,
          "backwards accepted");
    check(cal.add(t - 0.1, x, zero, "imu")->kind == EventKind::invalid,
          "high-water mark lost");
    Eigen::Vector3d nan = x;
    nan[0] = std::numeric_limits<double>::quiet_NaN();
    check(cal.add(t + 0.01, nan, zero, "imu")->kind == EventKind::invalid,
          "NaN accepted");
    check(cal.add(t + 0.02, x, zero, "other")->kind == EventKind::invalid,
          "frame change accepted");
    check(cal.add(0, x, zero, "imu")->kind == EventKind::invalid,
          "zero time accepted");
    check(cal.completed_count() == 1, "completed face lost");
  }
  YAML::Node test_fit(bool jitter) {
    Settings s;
    s.sample_duration = 5;
    Calibrator cal(s);
    const Eigen::Vector3d bias(0.18, -0.23, 0.09), scale(1.04, 0.96, 1.02);
    const Eigen::Vector3d gyro_bias(0.02, -0.01, 0.005);
    const Eigen::Vector3d an(0.025, 0.035, 0.045), wn(0.001, 0.002, 0.003);
    std::mt19937 rng(42);
    std::normal_distribution<double> normal(0, 1);
    double t = 1;
    for (int i = 0; i < 6; ++i) {
      Eigen::Vector3d direction(0.035 * normal(rng), 0.035 * normal(rng),
                                0.035 * normal(rng));
      direction[i / 2] = (i % 2 == 0) ? 1 : -1;
      const Eigen::Vector3d true_a = s.gravity * direction.normalized();
      for (int j = 0; j < 1800; ++j) {
        Eigen::Vector3d a, w;
        for (int k = 0; k < 3; ++k) {
          a[k] = (true_a[k] + normal(rng) * an[k]) / scale[k] + bias[k];
          w[k] = gyro_bias[k] + normal(rng) * wn[k];
        }
        t += jitter ? ((j % 2 == 0) ? 0.003 : 0.007) : 0.005;
        cal.add(t, a, w, "imu_test");
      }
      check(cal.has_face(i), "synthetic face failed acquisition");
      t += 1;
    }
    auto result = cal.solve();
    near(vec(result["accelerometer"]["bias"]), bias, 0.006);
    near(vec(result["accelerometer"]["scale"]), scale, 0.002);
    near(vec(result["gyroscope"]["bias"]), gyro_bias, 0.00015);
    near(vec(result["accelerometer"]["noise_std"]), an, 0.0025);
    near(vec(result["gyroscope"]["noise_std"]), wn, 0.0002);
    near(vec(result["accelerometer"]["noise_density"]),
         vec(result["accelerometer"]["noise_std"]) * std::sqrt(0.005), 0.00001);
    near(vec(result["gyroscope"]["scale"]), Eigen::Vector3d::Ones(), 1e-12);
    check(!result["gyroscope"]["scale_calibrated"].as<bool>(),
          "gyro scale incorrectly calibrated");
    check(result["quality"]["gravity_norm_rms"].as<double>() < 0.06,
          "residual too large");
    check(result["quality"]["noise_density_reliable"].as<bool>() != jitter,
          "jitter flag incorrect");
    check(
        std::abs(result["quality"]["sample_rate_hz"].as<double>() - 200) < 0.2,
        "sample rate incorrect");
    return result;
  }
  void test_quality_rejection() {
    Settings s = quick_settings();
    // Recognizable six-face data with scale below the configured solve bound.
    s.min_scale = 0.8;
    Calibrator strict(s);
    double t = 1;
    for (int i = 0; i < 6; ++i) {
      Eigen::Vector3d a = Eigen::Vector3d::Zero();
      a[i / 2] = (i % 2 == 0 ? 1 : -1) * s.gravity / 0.7;
      for (int j = 0; j < 100; ++j) {
        strict.add(t += 0.01, a, Eigen::Vector3d::Zero());
      }
      t += 1;
    }
    rejects([&] { strict.solve(); });
  }
  void test_atomic_save(const YAML::Node& result) {
    const auto dir = std::filesystem::temp_directory_path()
                   / ("imu_calib_test_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    try {
      const auto file = dir / "result.yaml";
      write_result(file, result);
      const auto loaded = YAML::LoadFile(file.string());
      check(loaded["complete"].as<bool>(), "result unreadable");
      near(vec(loaded["accelerometer"]["bias"]),
           vec(result["accelerometer"]["bias"]), 1e-12);
      // A directory destination forces rename to fail after write+fsync.
      const auto blocked = dir / "blocked.yaml";
      std::filesystem::create_directory(blocked);
      write_result(blocked / "existing.yaml", result);
      rejects([&] { write_result(blocked, result); });
      check(YAML::LoadFile((blocked / "existing.yaml").string())["complete"]
                .as<bool>(),
            "existing data lost");
      rejects([&] { write_result(dir / "missing" / "result.yaml", result); });
      for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        check(entry.path().filename().string().rfind(".imu_calib_", 0) != 0,
              "temporary file leaked");
      }
    } catch (...) {
      std::filesystem::remove_all(dir);
      throw;
    }
    std::filesystem::remove_all(dir);
  }
}  // namespace
int main() {
  try {
    test_validation_and_acquisition();
    const auto result = test_fit(false);
    test_fit(true);
    test_quality_rejection();
    test_atomic_save(result);
    std::cout << "All IMU calibration tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
