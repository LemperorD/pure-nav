#pragma once

#include <filesystem>

#include "config/yaml.hpp"
#include "simulation/simulation.hpp"

namespace pure::app {
  /** @brief 经过后端校验的场景，以及仅由应用解释的可选运行参数。 */
  struct SimulationSettings {
    simulation::SimulationConfig scene;
    YAML::Node runtime;
  };

  /**
   * @brief 加载场景，允许 runtime 或 simulation_navigation 作为独立参数段。
   * @param[in] path 原始 YAML，所有相对资源路径以该文件所在目录为准。
   * @return 场景及运行参数；缺省时 runtime 为空。
   * @throws std::invalid_argument 运行段冲突或场景未通过后端校验。
   * @throws std::runtime_error 无法向后端提供场景配置。
   */
  SimulationSettings loadSimulationSettings(const std::filesystem::path& path);
}  // namespace pure::app
