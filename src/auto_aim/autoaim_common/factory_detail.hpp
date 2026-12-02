#pragma once

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace pure::autoaim::detail {

  /// @brief 读取三元素数值序列并检查有限性。
  inline std::array<double, 3> readVector3(const YAML::Node& node,
                                           const char* name) {
    if (!node[name] || !node[name].IsSequence() || node[name].size() != 3) {
      throw std::invalid_argument(std::string(name)
                                  + " must be a 3-element sequence");
    }
    std::array<double, 3> out{};
    for (int i = 0; i < 3; ++i) {
      const double value = node[name][i].as<double>();
      if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite");
      }
      out[static_cast<std::size_t>(i)] = value;
    }
    return out;
  }

  /// @brief 读取二元素正数序列。
  inline std::array<double, 2> readVector2(const YAML::Node& node,
                                           const char* name) {
    if (!node[name] || !node[name].IsSequence() || node[name].size() != 2) {
      throw std::invalid_argument(std::string(name)
                                  + " must be a 2-element sequence");
    }
    std::array<double, 2> out{};
    for (int i = 0; i < 2; ++i) {
      const double value = node[name][i].as<double>();
      if (!std::isfinite(value) || value <= 0) {
        throw std::invalid_argument(std::string(name)
                                    + " must be finite and positive");
      }
      out[static_cast<std::size_t>(i)] = value;
    }
    return out;
  }

  /// @brief 检查算法频率上限，与控制器共用同一约束。
  inline void checkFrequency(double frequency, const char* module) {
    if (frequency > 10000) {
      throw std::invalid_argument(std::string(module)
                                  + " frequency exceeds 10000 Hz");
    }
  }

}  // namespace pure::autoaim::detail
