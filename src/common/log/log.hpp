#pragma once

#include <cstddef>
#include <filesystem>
#include <sstream>
#include <string>
#include <utility>

namespace pure::common::log {
enum class Level { kTrace, kDebug, kInfo, kWarn, kError, kOff };
struct Options {
    Level level{Level::kInfo};
    bool console{true};
    std::filesystem::path file; // Empty disables file output.
    std::size_t max_file_bytes{10 * 1024 * 1024};
    std::size_t backup_count{3};
};
Level parseLevel(const std::string& value);
// Validates and opens the destination before replacing the current configuration.
void configure(const Options& options);
// PURE_NAV_LOG_LEVEL / PURE_NAV_LOG_DIR; files are <process>-<pid>.log.
void configureFromEnvironment(const std::string& process);
bool enabled(Level level) noexcept;
void write(Level level, const std::string& component, const std::string& message,
           const char* source = nullptr, int line = 0) noexcept;
void flush() noexcept;

template<class... Args>
void record(Level level, const char* component, const char* source, int line, Args&&... args) noexcept {
    if (!enabled(level)) return;
    try {
        std::ostringstream message;
        (message << ... << std::forward<Args>(args));
        write(level, component, message.str(), source, line);
    } catch (...) {
        write(Level::kError, "log", "failed to format log record");
    }
}
} // namespace pure::common::log

// Filtering also skips evaluation of message arguments.
#define PURE_NAV_LOG(level, component, ...) do { \
    if (::pure::common::log::enabled(level)) \
        ::pure::common::log::record(level, component, __FILE__, __LINE__, __VA_ARGS__); \
} while (false)
#define PN_LOG_TRACE(component, ...) PURE_NAV_LOG(::pure::common::log::Level::kTrace, component, __VA_ARGS__)
#define PN_LOG_DEBUG(component, ...) PURE_NAV_LOG(::pure::common::log::Level::kDebug, component, __VA_ARGS__)
#define PN_LOG_INFO(component, ...) PURE_NAV_LOG(::pure::common::log::Level::kInfo, component, __VA_ARGS__)
#define PN_LOG_WARN(component, ...) PURE_NAV_LOG(::pure::common::log::Level::kWarn, component, __VA_ARGS__)
#define PN_LOG_ERROR(component, ...) PURE_NAV_LOG(::pure::common::log::Level::kError, component, __VA_ARGS__)

// Legacy terminal styles retained for existing consumers.
inline const std::string RED = "\033[1;31m", GREEN = "\033[1;32m", YELLOW = "\033[1;33m";
inline const std::string BLUE = "\033[1;34m", PINK = "\033[1;35m", CYAN = "\033[1;36m", WHITE = "\033[1;37m";
inline const std::string RED_LIGHT = "\033[1;91m", GREEN_LIGHT = "\033[1;92m", YELLOW_LIGHT = "\033[1;93m";
inline const std::string BLUE_LIGHT = "\033[1;94m", PINK_LIGHT = "\033[1;95m", CYAN_LIGHT = "\033[1;96m", WHITE_LIGHT = "\033[1;97m";
inline const std::string RESET = "\033[0m", BOLD = "\033[1m", UNDERLINE = "\033[4m";
