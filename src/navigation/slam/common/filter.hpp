#pragma once
#include "common/parameters.hpp"
#include <Eigen/Dense>
#include <functional>
namespace pure::slam::detail {
struct Observation {
  Eigen::MatrixXd h; // columns: world translation, body rotation
  Eigen::VectorXd residual;
};
using Observe = std::function<Observation(const core::Pose3D&)>;
class Filter {
public:
  virtual ~Filter() = default;
  virtual void reset(const Config&, const core::ImuSample&) = 0;
  virtual void predict(const core::ImuSample&, double dt) = 0;
  virtual bool update(const Observe&) = 0;
  virtual core::Pose3D pose() const = 0;
  virtual core::Vec3d velocity() const = 0;
};
using FilterCreator = std::function<std::unique_ptr<Filter>()>;
enum class UpdatePolicy { kScan, kPoint };
} // namespace pure::slam::detail
