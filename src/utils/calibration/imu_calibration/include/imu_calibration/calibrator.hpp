#pragma once

#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace imu_calibration {
  inline constexpr std::array<const char*, 6> kFaces{
      {"+X", "-X", "+Y", "-Y", "+Z", "-Z"}
  };

  struct Settings {
    double gravity = 9.80665;
    double still_duration = 1.5;
    double sample_duration = 5.0;
    int min_samples = 200;
    double max_sample_gap = 0.2;
    double accel_std_threshold = 0.12;
    double gyro_std_threshold = 0.01;
    double gyro_norm_threshold = 0.15;
    double face_angle_deg = 20.0;
    double min_scale = 0.5;
    double max_scale = 1.5;
    double max_bias = 3.0;
    double max_gravity_residual = 0.25;
    void validate() const;
    YAML::Node to_yaml() const;
    static Settings from_yaml(const YAML::Node& node);
  };

  struct Sample {
    double stamp;
    Eigen::Vector3d accel;
    Eigen::Vector3d gyro;
  };

  enum class EventKind { started, motion, completed, invalid };
  struct Event {
    EventKind kind;
    std::string message;
  };

  // Times are sensor seconds; acceleration includes gravity (m/s^2), gyro is
  // rad/s. Single-threaded API. Completed faces survive reset_pending().
  class Calibrator {
  public:
    explicit Calibrator(Settings settings = {});
    std::optional<Event> add(double stamp, const Eigen::Vector3d& accel,
                             const Eigen::Vector3d& gyro,
                             const std::string& frame_id = "");
    void reset_pending();
    YAML::Node solve() const;
    const Settings& settings() const {
      return settings_;
    }
    std::size_t completed_count() const;
    bool has_face(std::size_t index) const {
      return !faces_.at(index).empty();
    }
    std::optional<std::size_t> active_face() const {
      return active_face_;
    }
    std::string remaining_faces() const;

  private:
    std::optional<std::size_t> face(const Eigen::Vector3d& accel) const;
    template <typename Rows>
    bool stationary(const Rows& rows) const;
    Settings settings_;
    std::deque<Sample> window_;
    std::deque<std::optional<std::size_t>> window_faces_;
    std::vector<Sample> capture_;
    std::array<std::vector<Sample>, 6> faces_;
    std::optional<std::size_t> active_face_;
    std::optional<double> last_time_;
    std::optional<std::string> frame_id_;
  };

  // Same-directory temporary file, fsync then atomic rename. Parent must exist.
  // Existing destination survives failures before rename; temporary files are
  // cleaned.
  void write_result(const std::filesystem::path& path,
                    const YAML::Node& result);
}  // namespace imu_calibration
