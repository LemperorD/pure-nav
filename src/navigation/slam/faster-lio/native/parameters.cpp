#include "parameters.hpp"
#include "common/yaml_reader.hpp"
namespace pure::slam::fasterlio {
Config loadParameters(Config common, const YAML::Node& profile) {
  detail::keys(profile,{"algorithm","solver","noise"},"fasterlio profile");
  if (detail::value<std::string>(profile,"algorithm")!="fasterlio")
    throw std::invalid_argument("profile belongs to another SLAM algorithm");
  const auto solver=detail::profileSection(profile,"solver");
  detail::keys(solver,{"measurement_variance","initial_covariance","iterations","convergence_epsilon"},"fasterlio solver");
  common.measurement_variance=detail::number(solver,"measurement_variance");
  common.initial_covariance=detail::number(solver,"initial_covariance");
  common.iterations=detail::value<int>(solver,"iterations");
  common.convergence_epsilon=detail::number(solver,"convergence_epsilon");
  detail::loadNoise(detail::profileSection(profile,"noise"),common.gyro_variance,
                    common.acceleration_variance,common.gyro_bias_variance,common.acceleration_bias_variance);
  detail::validateParameters(common);
  return common;
}
}
