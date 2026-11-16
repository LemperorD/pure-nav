#include "parameters.hpp"
#include "common/yaml_reader.hpp"
namespace pure::slam::pointlio {
Config loadParameters(Config common, const YAML::Node& profile) {
  detail::keys(profile,{"algorithm","solver","noise"},"pointlio profile");
  if (detail::value<std::string>(profile,"algorithm")!="pointlio")
    throw std::invalid_argument("profile belongs to another SLAM algorithm");
  const auto solver=detail::profileSection(profile,"solver");
  detail::keys(solver,{"measurement_variance","initial_covariance"},"pointlio solver");
  common.measurement_variance=detail::number(solver,"measurement_variance");
  common.initial_covariance=detail::number(solver,"initial_covariance");
  detail::loadNoise(detail::profileSection(profile,"noise"),common.gyro_variance,
                    common.acceleration_variance,common.gyro_bias_variance,common.acceleration_bias_variance);
  detail::validateParameters(common);
  return common;
}
}
