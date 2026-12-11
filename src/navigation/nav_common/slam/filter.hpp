#pragma once
#include <Eigen/Dense>
#include <functional>

#include "slam/parameters.hpp"
namespace pure::slam::detail {
  struct Observation {
    Eigen::MatrixXd h;  // columns: world translation, body rotation
    Eigen::VectorXd residual;
  };
  using Observe = std::function<Observation(const core::Pose3D&)>;
  class Filter {
  public:
    virtual ~Filter() = default;
    virtual void reset(const Config&, const core::ImuSample&) = 0;
    virtual void predict(const core::ImuSample&, double dt) = 0;
    /// @brief 同化真实 IMU 观察量，适用于将其建模为输出的滤波器。
    virtual void observeImu(const core::ImuSample&) {
    }
    virtual bool update(const Observe&) = 0;
    virtual core::Pose3D pose() const = 0;
    virtual core::Vec3d velocity() const = 0;
    /// @brief 返回估计角速度；输入模型可直接使用最近陀螺仪值。
    virtual core::Vec3d angularVelocity(const core::ImuSample& sample) const {
      return sample.angular_velocity;
    }
  };
  using FilterCreator = std::function<std::unique_ptr<Filter>()>;
  enum class UpdatePolicy { kScan, kPoint };
}  // namespace pure::slam::detail
