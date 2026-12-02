#pragma once

#include <filesystem>
#include <functional>
#include <memory>

#include "autoaim_common/runtime/parallel_predictors.hpp"
#include "factory/autoaim_factory.hpp"

namespace pure::app {

  /// @brief 后端取帧结果；暂时无数据与输入结束必须明确区分。
  enum class AutoAimInputStatus { kWaiting, kReady, kFinished };

  /// @brief 自瞄设备适配表，不要求后端继承应用层基类。
  /// @note next 有界返回；publish 按 control_mode 执行角度或角速度输出。
  /// 使用同一单调时钟；设备端须检查 status/valid_until_ns，失效时停止速度输出。
  struct AutoAimBackend {
    std::function<AutoAimInputStatus(core::AutoAimInput&)>
        next;  ///< 同步输入，包含图像、标定与同步观察者状态。
    std::function<void(const core::AimSolution&)> publish;  ///< 云台控制输出。
    std::function<void(const autoaim::ParallelTargets&)> publish_targets;
    ///< 可选四路诊断快照回调，在进程线程调用；调用结束后引用失效。
    /// 结构与 AutoAimInput 已扩展，设备动态库必须与本工程一同重新编译。
  };

  using CreateAutoAimBackend = AutoAimBackend* (*)(const char*);
  using DestroyAutoAimBackend = void (*)(AutoAimBackend*);
  using AutoAimBackendHandle =
      std::unique_ptr<AutoAimBackend, std::function<void(AutoAimBackend*)>>;

  /// @brief 载入后端并绑定销毁逻辑，后端释放后才卸载动态库。
  /// @param library_path 导出 pure_nav_create_autoaim_backend 与
  ///        pure_nav_destroy_autoaim_backend 的动态库。
  /// @param config_path 交给后端读取的自瞄配置。
  /// @return 持有设备适配表和动态库生命周期的句柄。
  /// @note 后端需使用相同编译器/C++ ABI 重编译；销毁函数不得抛异常。
  AutoAimBackendHandle loadAutoAimBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path);

}  // namespace pure::app
