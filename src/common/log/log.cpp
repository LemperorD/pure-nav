#include "log.hpp"

#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace pure::common::log {
  namespace {
    struct State {
      std::mutex mutex;
      std::atomic<Level> level{Level::kInfo};
      Options options;
      std::ofstream file;
      std::size_t bytes{0};
      bool file_failed{false};
      std::array<Record, 256> records;
      std::size_t next{0};
      std::size_t count{0};
    };
    State& state() {
      static State value;
      return value;
    }
    bool valid(Level level) {
      return level >= Level::kTrace && level <= Level::kOff;
    }
    Level consoleLevel(const State& s) {
      return s.options.console
               ? s.options.console_level.value_or(s.options.level)
               : Level::kOff;
    }
    Level fileLevel(const State& s) {
      return s.options.file_level.value_or(s.options.level);
    }
    void updateLevel(State& s) {
      // 快速过滤只检查启用的输出；文件故障后仍为回退记录保留文件等级。
      const auto file_level = s.file.is_open() || s.file_failed ? fileLevel(s)
                                                                : Level::kOff;
      s.level.store(std::min(consoleLevel(s), file_level));
    }
    const char* name(Level level) {
      switch (level) {
        case Level::kTrace:
          return "TRACE";
        case Level::kDebug:
          return "DEBUG";
        case Level::kInfo:
          return "INFO";
        case Level::kWarn:
          return "WARN";
        case Level::kError:
          return "ERROR";
        case Level::kOff:
          return "OFF";
      }
      return "UNKNOWN";
    }
    const char* color(Level level) {
      switch (level) {
        case Level::kTrace:
          return "\033[90m";
        case Level::kDebug:
          return "\033[36m";
        case Level::kInfo:
          return "\033[32m";
        case Level::kWarn:
          return "\033[33m";
        case Level::kError:
          return "\033[1;31m";
        case Level::kOff:
          return "";
      }
      return "";
    }

    // 只替换旧符号链接，避免覆盖同名普通文件。相对目标随日志目录一起移动。
    void updateLink(const std::filesystem::path& file,
                    const std::string& name) {
      const auto link = file.parent_path() / name;
      std::error_code ec;
      if (std::filesystem::is_symlink(link, ec)) {
        std::filesystem::remove(link, ec);
      }
      std::filesystem::create_symlink(file.filename(), link, ec);
    }

    // 颜色仅由终端输出层添加，消息中的控制字符仍然必须转义。
    void writeConsole(const Options& options, Level level,
                      const std::string& message) {
      const bool colored = options.color == ColorMode::kAlways
                        || (options.color == ColorMode::kAuto
                            && isatty(STDERR_FILENO));
      std::string text;
      if (colored) {
        text += color(level);
      }
      text += std::string("[") + name(level) + "] " + message;
      if (colored) {
        text += "\033[0m";
      }
      text += '\n';
      std::fwrite(text.data(), 1, text.size(), stderr);
    }

    std::string escaped(const std::string& value) {
      std::string result;
      for (unsigned char c : value) {
        if (c == '\n') {
          result += "\\n";
        } else if (c == '\r') {
          result += "\\r";
        } else if (c < 32 || c == 127) {
          const char hex[] = "0123456789abcdef";
          result += "\\x";
          result += hex[c >> 4];
          result += hex[c & 15];
        } else {
          result += static_cast<char>(c);
        }
      }
      return result;
    }
    void rotate(State& s) {
      s.file.close();
      const auto& path = s.options.file;
      if (s.options.backup_count) {
        for (std::size_t i = s.options.backup_count; i > 0; --i) {
          const auto from = i == 1
                              ? path
                              : std::filesystem::path(path.string() + "."
                                                      + std::to_string(i - 1));
          const auto to = path.string() + "." + std::to_string(i);
          if (std::filesystem::exists(from)) {
            std::filesystem::remove(to);
            std::filesystem::rename(from, to);
          }
        }
      }
      s.file.open(path, std::ios::out | std::ios::trunc);
      if (!s.file) {
        throw std::runtime_error("cannot reopen log file");
      }
      s.bytes = 0;
    }
  }  // namespace
  Level parseLevel(const std::string& value) {
    if (value == "trace") {
      return Level::kTrace;
    }
    if (value == "debug") {
      return Level::kDebug;
    }
    if (value == "info") {
      return Level::kInfo;
    }
    if (value == "warn") {
      return Level::kWarn;
    }
    if (value == "error") {
      return Level::kError;
    }
    if (value == "off") {
      return Level::kOff;
    }
    throw std::invalid_argument("invalid log level: " + value);
  }
  void configure(const Options& options) {
    if (!valid(options.level)
        || (options.console_level && !valid(*options.console_level))
        || (options.file_level && !valid(*options.file_level))
        || !options.max_file_bytes || options.backup_count > 100
        || options.color < ColorMode::kAuto
        || options.color > ColorMode::kNever) {
      throw std::invalid_argument(
          "invalid log options (max_file_bytes > 0, backup_count <= 100 "
          "required)");
    }
    auto next = options;
    std::lock_guard<std::mutex> lock(state().mutex);
    std::ofstream file;
    std::size_t bytes = 0;
    if (!next.file.empty()) {
      if (!next.file.parent_path().empty()) {
        std::filesystem::create_directories(next.file.parent_path());
      }
      file.open(next.file, std::ios::out | std::ios::app);
      if (!file) {
        throw std::runtime_error("cannot open log file: " + next.file.string());
      }
      bytes = std::filesystem::file_size(next.file);
    }
    auto& s = state();
    s.options = std::move(next);
    s.file = std::move(file);
    s.bytes = bytes;
    s.file_failed = false;
    updateLevel(s);
  }
  namespace {
    std::filesystem::path configureEnvironment(const std::string& process,
                                               std::filesystem::path directory,
                                               bool legacy) {
      Options options;
      if (const auto* level = std::getenv("PURE_NAV_LOG_LEVEL")) {
        options.level = parseLevel(level);
      }
      options.file_level = std::min(options.level, Level::kDebug);
      if (const auto* level = std::getenv("PURE_NAV_LOG_CONSOLE_LEVEL")) {
        options.console_level = parseLevel(level);
      }
      if (const auto* level = std::getenv("PURE_NAV_LOG_FILE_LEVEL")) {
        options.file_level = parseLevel(level);
      }
      if (const auto* value = std::getenv("PURE_NAV_LOG_COLOR")) {
        const std::string mode(value);
        if (mode == "auto") {
          options.color = ColorMode::kAuto;
        } else if (mode == "always") {
          options.color = ColorMode::kAlways;
        } else if (mode == "never") {
          options.color = ColorMode::kNever;
        } else {
          throw std::invalid_argument("invalid log color: " + mode);
        }
      }
      const auto* dir = std::getenv("PURE_NAV_LOG_DIR");
      const bool explicit_dir = dir && *dir;
      options.console_component = !(legacy && explicit_dir);
      if (explicit_dir) {
        directory = dir;
      } else if (directory.empty()) {
        directory = "run/logs";
      }
      if ((explicit_dir && (directory == "off" || directory == "none"))
          || options.file_level == Level::kOff) {
        configure(options);
        return {};
      }
      if (process.empty()
          || process.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLM"
                                       "NOPQRSTUVWXYZ0123456789_-")
                 != std::string::npos) {
        throw std::invalid_argument("invalid log process name");
      }

      const auto now = std::time(nullptr);
      std::tm tm{};
      localtime_r(&now, &tm);
      const auto suffix = "-" + std::to_string(getpid()) + ".log";
      std::ostringstream filename;
      filename << process << '-' << std::put_time(&tm, "%Y%m%d_%H%M%S")
               << suffix;
      options.file = std::filesystem::absolute(directory) / filename.str();
      configure(options);
      updateLink(options.file, process + "-latest.log");
      if (explicit_dir) {
        updateLink(options.file, process + suffix);
      }
      return options.file;
    }
  }  // namespace
  void configureFromEnvironment(const std::string& process) {
    configureEnvironment(process, {}, true);
  }
  std::filesystem::path configureForApp(
      const std::string& process,
      const std::filesystem::path& default_log_dir) {
    return configureEnvironment(process, default_log_dir, false);
  }
  std::vector<Record> recentRecords(std::size_t max_count, Level min_level) {
    auto& s = state();
    std::lock_guard<std::mutex> lock(s.mutex);
    std::vector<Record> result;
    result.reserve(std::min(max_count, s.count));
    for (std::size_t i = 1; i <= s.count && result.size() < max_count; ++i) {
      const auto& record =
          s.records[(s.next + s.records.size() - i) % s.records.size()];
      if (record.level >= min_level) {
        result.push_back(record);
      }
    }
    std::reverse(result.begin(), result.end());
    return result;
  }
  bool enabled(Level level) noexcept {
    return level >= state().level.load() && level < Level::kOff;
  }
  void write(Level level, const std::string& component,
             const std::string& message, const char* source, int line,
             const char* function) noexcept {
    try {
      auto& s = state();
      std::lock_guard<std::mutex> lock(s.mutex);
      if (!enabled(level)) {
        return;
      }
      const bool to_console = level >= consoleLevel(s);
      const bool to_file = s.file.is_open() && level >= fileLevel(s);
      const bool fallback = s.file_failed && level >= fileLevel(s);
      const auto now = std::chrono::system_clock::now();
      const auto timestamp =
          std::chrono::duration_cast<std::chrono::milliseconds>(
              now.time_since_epoch())
              .count();
      s.records[s.next] = {timestamp, level, component, message};
      s.next = (s.next + 1) % s.records.size();
      s.count = std::min(s.count + 1, s.records.size());
      const auto message_text = escaped(message);
      const auto console = [&] {
        if (s.options.console_component && !component.empty()) {
          writeConsole(s.options, level,
                       "[" + escaped(component) + "] " + message_text);
        } else {
          writeConsole(s.options, level, message_text);
        }
      };
      if (to_console || fallback) {
        console();
      }
      if (!to_file) {
        return;
      }

      // 文件记录保留诊断上下文，与终端展示格式完全分离。
      const auto time = std::chrono::system_clock::to_time_t(now);
      std::tm tm{};
      localtime_r(&time, &tm);
      const auto millis = timestamp % 1000;
      std::ostringstream out;
      out << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S") << '.' << std::setfill('0')
          << std::setw(3) << millis << std::put_time(&tm, "%z") << " ["
          << name(level) << "] [" << escaped(component) << "] [pid=" << getpid()
          << " tid=" << std::this_thread::get_id() << "] ";
      if (source) {
        out << escaped(source) << ':' << line << ' ';
      }
      if (function) {
        out << "[function=" << escaped(function) << "] ";
      }
      out << message_text << '\n';
      const auto text = out.str();
      if (s.file.is_open()) {
        try {
          if (s.bytes
              && (s.bytes >= s.options.max_file_bytes
                  || text.size() > s.options.max_file_bytes - s.bytes)) {
            rotate(s);
          }
          s.file << text;
          s.file.flush();
          if (!s.file) {
            throw std::runtime_error("log file write failed");
          }
          s.bytes += text.size();
        } catch (...) {
          s.file.close();
          writeConsole(s.options, Level::kError,
                       "file output failed; using stderr until reconfigured");
          if (!to_console) {
            console();
          }
          // 文件回退不能改写用户的终端等级，也不能丢弃文件独有的低等级记录。
          s.file_failed = true;
          updateLevel(s);
        }
      }
    } catch (...) {
      std::fputs("[ERROR] failed to write log record\n", stderr);
    }
  }
  void flush() noexcept {
    try {
      auto& s = state();
      std::lock_guard<std::mutex> lock(s.mutex);
      if (s.file.is_open()) {
        s.file.flush();
      }
      std::fflush(stderr);
    } catch (...) {
    }
  }
}  // namespace pure::common::log
