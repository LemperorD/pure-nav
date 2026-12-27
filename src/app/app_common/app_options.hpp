#pragma once

#include <unistd.h>

#include <algorithm>
#include <csignal>
#include <filesystem>
#include <initializer_list>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "log/log.hpp"

namespace pure::app {
  /** @brief 入口的通用参数，按命令行顺序保留覆盖项，加载 YAML 后再应用。 */
  struct AppArguments {
    std::filesystem::path path;
    bool help{false};
    bool check{false};
    std::vector<std::pair<std::string, std::string>> overrides;
  };

  /**
   * @brief 先选择配置文件并收集可选覆盖项，不启动模块或打开日志。
   * @param[in] argc 进程参数个数。
   * @param[in] argv 原始进程参数。
   * @param[in] path 默认 YAML 文件。
   * @param[in] usage 帮助文本，不含 Usage 前缀。
   * @param[in] values 接受单个值的附加选项。
   * @param[in] flags 不带值的附加开关。
   * @return 配置路径、退出模式与覆盖列表。
   * @note --help 输出 usage 与传入的默认配置路径，便于确认无参数启动时读取的
   * YAML。
   * @throws std::invalid_argument 选项未知或缺少值。
   */
  inline AppArguments parseAppArguments(
      int argc, char** argv, const std::filesystem::path& path,
      const char* usage, std::initializer_list<std::string_view> values = {},
      std::initializer_list<std::string_view> flags = {}) {
    AppArguments args;
    args.path = path;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: " << usage << '\n';
        std::cout << "Default config: " << path.string() << '\n';
        args.help = true;
        break;
      }
      if (arg == "--check-config") {
        args.check = true;
      } else if (arg == "--config" && i + 1 < argc) {
        args.path = argv[++i];
      } else if (std::find(flags.begin(), flags.end(), arg) != flags.end()) {
        args.overrides.emplace_back(arg, "");
      } else if (i + 1 < argc
                 && std::find(values.begin(), values.end(), arg)
                        != values.end()) {
        args.overrides.emplace_back(arg, argv[++i]);
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }
    return args;
  }

  /**
   * @brief 设置进程日志并报告实际文件路径。帮助和配置检查应提前返回。
   * @param[in] process 日志文件的进程名前缀。
   * @param[in] directory 配置指定的目录；默认优先使用当前目录可写的 run，
   *        否则使用编译时的项目 run 目录。
   * @note 环境变量优先级更高，错误处理见 common::log::configureForApp。
   */
  inline void configureAppLogging(const std::string& process,
                                  std::filesystem::path directory = {}) {
    if (directory.empty()) {
      const std::filesystem::path local_run("run");
      const bool local_usable = std::filesystem::is_directory(local_run)
                             && access(local_run.c_str(), W_OK) == 0;
      if (!local_usable && std::filesystem::is_directory(PURE_NAV_RUN_DIR)) {
        directory = std::filesystem::path(PURE_NAV_RUN_DIR) / "logs";
      }
    }
    const auto file = common::log::configureForApp(process, directory);
    if (!file.empty()) {
      PN_LOG_INFO("log", "full log saved to ", file.string());
    }
  }

  /// @brief 进程退出请求，仅由信号处理函数写入。
  inline volatile std::sig_atomic_t stopping = 0;

  /// @brief 在启动工作线程前安装退出处理函数，回收由主流程负责。
  inline void installStopHandlers() {
    const auto request_stop = [](int) { stopping = 1; };
    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
  }
}  // namespace pure::app
