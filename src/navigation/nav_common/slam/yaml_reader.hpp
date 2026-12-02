#pragma once
#include "config/yaml.hpp"

namespace pure::slam::detail {
using common::config::keys;
using common::config::value;
using common::config::number;
using common::config::count;
inline YAML::Node profileSection(const YAML::Node& profile,const char* name) {
  auto node=profile[name];
  if (!node.IsMap()) throw std::invalid_argument(std::string("missing profile section: ")+name);
  return node;
}
inline void loadNoise(const YAML::Node& node, double& gyro, double& accel,
                      double& gyro_bias, double& accel_bias) {
  keys(node,{"gyro_variance","acceleration_variance","gyro_bias_variance","acceleration_bias_variance"},"noise");
  gyro=number(node,"gyro_variance",true); accel=number(node,"acceleration_variance",true);
  gyro_bias=number(node,"gyro_bias_variance",true); accel_bias=number(node,"acceleration_bias_variance",true);
}
}
