#pragma once

#include <filesystem>
#include <string>

namespace pure::app {

  /** @brief 自瞄进程的算法选择与设备后端配置。 */
  struct AutoAimConfig {
    std::string detector_algorithm;        ///< 检测算法名。
    std::string predictor_algorithm;       ///< 跟踪算法名。
    std::string gimbal_algorithm;          ///< 解算算法名。
    bool parallel_special_targets{false};  ///< 旧配置缺省为单路，实战配置启用。
    std::string rune_detector_algorithm{
        "rune_onnxruntime"};        ///< 独立符检测后端。
    std::filesystem::path debug_snapshot;  ///< 空路径关闭诊断输出。
    std::filesystem::path backend;  ///< 相对配置文件解析的绝对路径，可为空。
  };

  /**
   * @brief 读取自瞄进程配置，供进程入口与 UI 校验器共用。
   * @param[in] path 进程 YAML 文件路径。
   * @return 算法名称与已解析的设备后端路径。
   * @throws std::invalid_argument 配置结构、版本或字段不合法。
   * @note 算法名与内部参数由对应工厂校验；此函数不加载设备动态库。
   */
  AutoAimConfig loadAutoAimConfig(const std::filesystem::path& path);

}  // namespace pure::app
