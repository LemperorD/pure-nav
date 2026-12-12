#include "parameters.hpp"

#include <stdexcept>
#include <string>
#include <utility>

#include "slam/yaml_reader.hpp"

namespace pure::slam::pointlio_new {
  namespace {
    std::optional<OutputOptions> readImuModel(const YAML::Node& solver) {
      const auto model = solver["imu_model"]
                           ? detail::value<std::string>(solver, "imu_model")
                           : "input";
      if (model == "input") {
        return std::nullopt;
      }
      if (model != "output") {
        throw std::invalid_argument(
            "pointlio imu_model must be input or output");
      }

      OutputOptions options;
      if (solver["gyro_saturation_rps"]) {
        options.gyro_saturation_rps = detail::number(solver,
                                                     "gyro_saturation_rps");
      }
      if (solver["acceleration_saturation_mps2"]) {
        options.acceleration_saturation_mps2 = detail::number(
            solver, "acceleration_saturation_mps2");
      }
      return options;
    }
  }  // namespace

  Parameters parseParameters(Config common, const YAML::Node& profile) {
    detail::keys(profile, {"algorithm", "noise", "solver"}, "pointlio");
    if (detail::value<std::string>(profile, "algorithm") != "pointlio") {
      throw std::invalid_argument("expected a pointlio profile");
    }
    const auto solver = detail::profileSection(profile, "solver");
    detail::keys(
        solver,
        {"imu_model", "gyro_saturation_rps", "acceleration_saturation_mps2",
         "initial_covariance", "measurement_variance"},
        "pointlio solver");

    common.initial_covariance = detail::number(solver, "initial_covariance");
    common.measurement_variance = detail::number(solver,
                                                 "measurement_variance");
    const auto noise = detail::profileSection(profile, "noise");
    detail::loadNoise(noise, common.gyro_variance, common.acceleration_variance,
                      common.gyro_bias_variance,
                      common.acceleration_bias_variance);
    detail::validateParameters(common);
    return {std::move(common), readImuModel(solver)};
  }
}  // namespace pure::slam::pointlio_new
