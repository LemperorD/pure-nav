#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

namespace pure::common::log {
  /** @brief 日志等级，按详细程度到严重程度递增。 */
  enum class Level { kTrace, kDebug, kInfo, kWarn, kError, kOff };
  /** @brief 终端颜色策略；自动模式仅在 stderr 连接终端时启用颜色。 */
  enum class ColorMode { kAuto, kAlways, kNever };

  /** @brief 日志输出配置；默认仅向终端输出 INFO 及以上日志。 */
  struct Options {
    Level level{Level::kInfo};  ///< 两路输出的默认等级，独立等级未设置时继承。
    bool console{true};
    std::filesystem::path file;  ///< 记录文件路径；为空时关闭文件记录。
    std::size_t max_file_bytes{10 * 1024 * 1024};
    std::size_t backup_count{3};
    std::optional<Level> console_level;  ///< 终端独立等级；off 关闭终端。
    std::optional<Level> file_level;     ///< 文件独立等级；off 关闭文件记录。
    ColorMode color{ColorMode::kAuto};   ///< 只影响终端，文件始终不含颜色码。
  };
  /**
   * @brief 解析小写日志等级名称。
   * @param[in] value trace、debug、info、warn、error 或 off。
   * @return 对应的日志等级。
   * @throws std::invalid_argument 等级名称无效。
   */
  Level parseLevel(const std::string& value);
  /**
   * @brief 校验并打开目标文件后原子替换配置，失败时保留原配置。
   * @param[in] options 输出配置；文件大小必须大于零，备份数不超过 100。
   * @throws std::invalid_argument 配置无效。
   * @throws std::runtime_error 文件打开失败。
   * @throws std::filesystem::filesystem_error 目录创建或文件状态查询失败。
   */
  void configure(const Options& options);
  /**
   * @brief 从 PURE_NAV_LOG_* 环境变量读取公共等级、独立等级、目录和颜色。
   * @param[in] process 进程名称；文件命名为 <process>-<pid>.log。
   * @throws std::invalid_argument 环境变量或进程名称无效。
   * @note 文件系统异常同 configure()，失败时保留原配置。
   */
  void configureFromEnvironment(const std::string& process);
  /**
   * @brief 查询指定等级是否需要输出，供宏跳过无效参数求值。
   * @param[in] level 待查询等级。
   * @return 是否至少有一路启用的输出接受该等级。
   */
  bool enabled(Level level) noexcept;
  /**
   * @brief 同步输出一条日志，异常不会传播到调用者。
   * @param[in] level 日志等级。
   * @param[in] component 模块名称，仅写入文件记录。
   * @param[in] message 事件描述，控制字符会转义。
   * @param[in] source 源文件路径；空指针表示未提供位置。
   * @param[in] line 源代码行号，与 source 配合使用。
   * @param[in] function 函数名称；空指针表示未提供。
   * @note 线程安全；文件包含完整位置，终端仅显示等级与事件。
   */
  void write(Level level, const std::string& component,
             const std::string& message, const char* source = nullptr,
             int line = 0, const char* function = nullptr) noexcept;
  /** @brief 刷新文件与 stderr 的用户态缓冲区，不执行 fsync。 */
  void flush() noexcept;

  /**
   * @brief 将消息参数按流式输出拼接后记录；格式化失败时尝试报告错误。
   * @param[in] level 日志等级。
   * @param[in] component 模块名称。
   * @param[in] source 源文件路径。
   * @param[in] line 源代码行号。
   * @param[in] function 函数名称，可为空指针。
   * @param[in] args 可使用输出流格式化的消息参数。
   */
  template <class... Args>
  void recordWithLocation(Level level, const char* component,
                          const char* source, int line, const char* function,
                          Args&&... args) noexcept {
    if (!enabled(level)) {
      return;
    }
    try {
      std::ostringstream message;
      (message << ... << std::forward<Args>(args));
      write(level, component, message.str(), source, line, function);
    } catch (...) {
      write(Level::kError, "log", "failed to format log record");
    }
  }
  /**
   * @brief 兼容不提供函数名的流式记录接口；新调用建议使用 PN_LOG_* 宏。
   * @param[in] level 日志等级。
   * @param[in] component 模块名称。
   * @param[in] source 源文件路径。
   * @param[in] line 源代码行号。
   * @param[in] args 可使用输出流格式化的消息参数。
   */
  template <class... Args>
  void record(Level level, const char* component, const char* source, int line,
              Args&&... args) noexcept {
    recordWithLocation(level, component, source, line, nullptr,
                       std::forward<Args>(args)...);
  }
}  // namespace pure::common::log

// Filtering also skips evaluation of message arguments.
#define PURE_NAV_LOG(level, component, ...)                             \
  do {                                                                  \
    if (::pure::common::log::enabled(level)) {                          \
      ::pure::common::log::recordWithLocation(                          \
          level, component, __FILE__, __LINE__, __func__, __VA_ARGS__); \
    }                                                                   \
  } while (false)
#define PN_LOG_TRACE(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kTrace, component, __VA_ARGS__)
#define PN_LOG_DEBUG(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kDebug, component, __VA_ARGS__)
#define PN_LOG_INFO(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kInfo, component, __VA_ARGS__)
#define PN_LOG_WARN(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kWarn, component, __VA_ARGS__)
#define PN_LOG_ERROR(component, ...)                                       \
  PURE_NAV_LOG(::pure::common::log::Level::kError, component, __VA_ARGS__)

// Legacy terminal styles retained for existing consumers.
inline const std::string RED = "\033[1;31m", GREEN = "\033[1;32m",
                         YELLOW = "\033[1;33m";
inline const std::string BLUE = "\033[1;34m", PINK = "\033[1;35m",
                         CYAN = "\033[1;36m", WHITE = "\033[1;37m";
inline const std::string RED_LIGHT = "\033[1;91m", GREEN_LIGHT = "\033[1;92m",
                         YELLOW_LIGHT = "\033[1;93m";
inline const std::string BLUE_LIGHT = "\033[1;94m", PINK_LIGHT = "\033[1;95m",
                         CYAN_LIGHT = "\033[1;96m", WHITE_LIGHT = "\033[1;97m";
inline const std::string RESET = "\033[0m", BOLD = "\033[1m",
                         UNDERLINE = "\033[4m";
