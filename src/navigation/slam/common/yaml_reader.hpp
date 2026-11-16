#pragma once
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

namespace pure::slam::detail {
inline void keys(const YAML::Node& node, std::initializer_list<const char*> allowed,
                 const std::string& context) {
  if (!node.IsMap()) throw std::invalid_argument(context+" must be a mapping");
  std::set<std::string> names, valid;
  for (const char* name:allowed) valid.insert(name);
  for (const auto& item:node) {
    const auto name=item.first.as<std::string>();
    if (!names.insert(name).second) throw std::invalid_argument(context+": duplicate key "+name);
    if (!valid.count(name)) throw std::invalid_argument(context+": unknown key "+name);
  }
}
template<class T> T value(const YAML::Node& node, const char* name) {
  if (!node[name] || !node[name].IsScalar()) throw std::invalid_argument(std::string("missing scalar: ")+name);
  return node[name].as<T>();
}
inline double number(const YAML::Node& node,const char* name,bool allow_zero=false) {
  const double v=value<double>(node,name);
  if (!std::isfinite(v) || v<0 || (!allow_zero && v==0))
    throw std::invalid_argument(std::string(name)+" must be finite and "+(allow_zero?"nonnegative":"positive"));
  return v;
}
inline std::size_t count(const YAML::Node& node,const char* name) {
  const auto v=value<long long>(node,name);
  if (v<1 || static_cast<unsigned long long>(v)>std::numeric_limits<std::size_t>::max())
    throw std::invalid_argument(std::string(name)+" must be a positive integer");
  return static_cast<std::size_t>(v);
}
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
