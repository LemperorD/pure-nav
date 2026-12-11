#pragma once

#include <yaml-cpp/yaml.h>

#include <sstream>
#include <string>

namespace pure::perception {
  /** @brief 为上游配置计算提供 YAML 参数；不创建 ROS 运行时。 */
  class NativeParameters {
  public:
    /// @brief 创建空参数树，仅供上游默认成员构造。
    NativeParameters() = default;

    /** @brief 保存只读配置树，路径使用上游斜杠分隔的参数名。 */
    explicit NativeParameters(YAML::Node root) : root_(std::move(root)) {
    }

    /** @brief 查找并转换参数；缺失返回 false，类型错误抛出 YAML 异常。 */
    template <class T>
    bool getParam(const std::string& path, T& value) const {
      YAML::Node node = YAML::Clone(root_);
      std::istringstream parts(path);
      std::string part;
      while (std::getline(parts, part, '/')) {
        const auto child = static_cast<const YAML::Node&>(node)[part];
        if (!child) {
          return false;
        }
        node.reset(child);
      }
      value = node.as<T>();
      return true;
    }

    /** @brief 返回日志中使用的参数来源。 */
    std::string getNamespace() const {
      return "yaml";
    }

  private:
    YAML::Node root_;
  };
}  // namespace pure::perception
