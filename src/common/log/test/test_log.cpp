#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <regex>
#include <set>
#include <thread>
#include <vector>

#include "../../../test/test_common/test_check.hpp"
#include "log/log.hpp"
#include "log/log.hpp"  // Public header is safe to include more than once.

namespace logging = pure::common::log;
namespace {
  std::filesystem::path root;
  std::string read(const std::filesystem::path& path) {
    std::ifstream input(path);
    return {std::istreambuf_iterator<char>(input),
            std::istreambuf_iterator<char>()};
  }
  class EnvironmentGuard {
  public:
    EnvironmentGuard() {
      for (const auto* key : keys_) {
        const auto* value = std::getenv(key);
        values_.emplace_back(value ? std::optional<std::string>(value)
                                   : std::nullopt);
        unsetenv(key);
      }
    }
    ~EnvironmentGuard() {
      for (std::size_t i = 0; i < values_.size(); ++i) {
        if (values_[i]) {
          setenv(keys_[i], values_[i]->c_str(), 1);
        } else {
          unsetenv(keys_[i]);
        }
      }
    }

  private:
    const std::vector<const char*> keys_{
        "PURE_NAV_LOG_LEVEL", "PURE_NAV_LOG_DIR", "PURE_NAV_LOG_CONSOLE_LEVEL",
        "PURE_NAV_LOG_FILE_LEVEL", "PURE_NAV_LOG_COLOR"};
    std::vector<std::optional<std::string>> values_;
  };

  // 用 RAII 恢复 stderr，避免异常导致后续测试继续写入捕获文件。
  class StderrCapture {
  public:
    explicit StderrCapture(const std::filesystem::path& path) {
      std::fflush(stderr);
      saved_ = dup(STDERR_FILENO);
      sink_ = std::fopen(path.c_str(), "w");
      if (saved_ < 0 || !sink_ || dup2(fileno(sink_), STDERR_FILENO) < 0) {
        if (sink_) {
          std::fclose(sink_);
        }
        if (saved_ >= 0) {
          close(saved_);
        }
        throw std::runtime_error("cannot capture stderr");
      }
    }
    ~StderrCapture() {
      std::fflush(stderr);
      dup2(saved_, STDERR_FILENO);
      close(saved_);
      std::fclose(sink_);
    }
    StderrCapture(const StderrCapture&) = delete;
    StderrCapture& operator=(const StderrCapture&) = delete;

  private:
    int saved_{-1};
    FILE* sink_{nullptr};
  };

  void outputFormats() {
    logging::Options options;
    options.level = logging::Level::kTrace;
    options.color = logging::ColorMode::kAlways;
    options.file = root / "formats.log";
    logging::configure(options);
    const auto capture = root / "console.log";
    int source_line = 0;
    {
      StderrCapture redirect(capture);
      PN_LOG_TRACE("private-module", "trace event");
      PN_LOG_DEBUG("private-module", "debug event");
      source_line = __LINE__ + 1;
      PN_LOG_INFO("private-module", "ready");
      PN_LOG_WARN("private-module", "warning");
      PN_LOG_ERROR("private-module", "problem\nsecond\033");
      logging::flush();
    }
    CHECK(read(capture) ==
        "\033[90m[TRACE] trace event\033[0m\n"
        "\033[36m[DEBUG] debug event\033[0m\n"
        "\033[32m[INFO] ready\033[0m\n"
        "\033[33m[WARN] warning\033[0m\n"
        "\033[1;31m[ERROR] problem\\nsecond\\x1b\033[0m\n");
    const auto file = read(options.file);
    CHECK(file.find("[INFO] [private-module]") != std::string::npos);
    CHECK(file.find(std::string(__FILE__) + ":" + std::to_string(source_line)
                    + " [function=outputFormats] ready")
          != std::string::npos);
    CHECK(file.find("pid=") != std::string::npos);
    CHECK(file.find("tid=") != std::string::npos);
    CHECK(file.find('\033') == std::string::npos);

    // 自动模式面对重定向输出不生成 ANSI 转义序列。
    options.color = logging::ColorMode::kAuto;
    logging::configure(options);
    {
      StderrCapture redirect(capture);
      PN_LOG_INFO("private-module", "redirected");
    }
    CHECK(read(capture) == "[INFO] redirected\n");
    options.color = logging::ColorMode::kNever;
    logging::configure(options);
    {
      StderrCapture redirect(capture);
      PN_LOG_INFO("private-module", "plain");
    }
    CHECK(read(capture) == "[INFO] plain\n");
  }

  void independentLevels() {
    const auto capture = root / "levels-console.log";
    // 穷举双路阈值组合，防止终端过滤误伤文件记录，或反向泄漏低等级日志。
    for (int console = 0; console <= 5; ++console) {
      for (int file = 0; file <= 5; ++file) {
        logging::Options options;
        options.level = logging::Level::kOff;
        options.console_level = static_cast<logging::Level>(console);
        options.file_level = static_cast<logging::Level>(file);
        options.color = logging::ColorMode::kNever;
        options.file = root
                     / ("levels-" + std::to_string(console) + "-"
                        + std::to_string(file) + ".log");
        logging::configure(options);
        int evaluations = 0;
        {
          StderrCapture redirect(capture);
          for (int i = 0; i < 5; ++i) {
            const auto level = static_cast<logging::Level>(i);
            CHECK(logging::enabled(level) == (i >= console || i >= file));
            PURE_NAV_LOG(level, "matrix", "event=", i,
                         " count=", ++evaluations);
          }
        }
        CHECK(evaluations == 5 - std::min(console, file));
        const auto terminal = read(capture);
        const auto recorded = read(options.file);
        for (int i = 0; i < 5; ++i) {
          const auto marker = "event=" + std::to_string(i);
          CHECK((terminal.find(marker) != std::string::npos) == (i >= console));
          CHECK((recorded.find(marker) != std::string::npos) == (i >= file));
        }
      }
    }
    logging::Options options;
    options.console = false;
    options.console_level = logging::Level::kTrace;
    options.file_level = logging::Level::kTrace;
    // 没有文件路径且终端被禁用，不能计算任何日志参数。
    logging::configure(options);
    int evaluations = 0;
    PN_LOG_ERROR("disabled", ++evaluations);
    CHECK(evaluations == 0);
    CHECK(!logging::enabled(logging::Level::kOff));
  }

  void filtering() {
    logging::Options options;
    options.console = false;
    options.file = root / "filter.log";
    options.level = logging::Level::kWarn;
    logging::configure(options);
    int count = 0;
    PN_LOG_INFO("test", ++count);
    CHECK(count == 0);
    PN_LOG_ERROR("test", "problem\nsecond\r\033", 42);
    logging::flush();
    const auto text = read(options.file);
    CHECK(text.find("[ERROR] [test]") != std::string::npos);
    CHECK(text.find("pid=") != std::string::npos);
    CHECK(text.find("tid=") != std::string::npos);
    CHECK(text.find("test_log.cpp:") != std::string::npos);
    CHECK(text.find("problem\\nsecond\\r\\x1b42") != std::string::npos);
    CHECK(std::count(text.begin(), text.end(), '\n') == 1);
    options.level = logging::Level::kOff;
    logging::configure(options);
    PN_LOG_ERROR("test", "hidden");
    CHECK(read(options.file) == text);
  }
  void concurrency() {
    logging::Options options;
    options.console = false;
    options.file = root / "threads.log";
    logging::configure(options);
    std::vector<std::thread> workers;
    for (int i = 0; i < 8; ++i) {
      workers.emplace_back([i] {
        for (int j = 0; j < 100; ++j) {
          PN_LOG_INFO("worker", "record=", i, ':', j);
        }
      });
    }
    for (auto& worker : workers) {
      worker.join();
    }
    std::ifstream file(options.file);
    std::string line;
    std::set<std::string> records;
    while (std::getline(file, line)) {
      const auto pos = line.find("record=");
      CHECK(pos != std::string::npos);
      if (pos != std::string::npos) {
        records.insert(line.substr(pos));
      }
    }
    CHECK(records.size() == 800);
  }
  void rotation() {
    logging::Options options;
    options.console = false;
    options.file = root / "rotate.log";
    options.max_file_bytes = 256;
    options.backup_count = 2;
    logging::configure(options);
    for (int i = 0; i < 50; ++i) {
      PN_LOG_INFO("rotation", "record=", i);
    }
    CHECK(std::filesystem::file_size(options.file) <= 256);
    CHECK(std::filesystem::file_size(options.file.string() + ".1") <= 256);
    CHECK(std::filesystem::exists(options.file.string() + ".2"));
    CHECK(!std::filesystem::exists(options.file.string() + ".3"));
    CHECK(read(options.file).find("record=49") != std::string::npos);
    options.file = root / "no-backups.log";
    options.backup_count = 0;
    logging::configure(options);
    for (int i = 0; i < 10; ++i) {
      PN_LOG_INFO("rotation", "record=", i);
    }
    CHECK(!std::filesystem::exists(options.file.string() + ".1"));
    // A record larger than the limit remains intact; the next record rotates
    // it.
    PN_LOG_INFO("rotation", std::string(300, 'x'));
    CHECK(read(options.file).find(std::string(300, 'x')) != std::string::npos);
    PN_LOG_INFO("rotation", "last");
    CHECK(read(options.file).find("last") != std::string::npos);
    CHECK(std::filesystem::file_size(options.file) <= 256);
  }
  void configuration() {
    CHECK(logging::parseLevel("debug") == logging::Level::kDebug);
    bool threw = false;
    try {
      logging::parseLevel("invalid");
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    CHECK(threw);
    logging::Options options;
    options.console = false;
    options.file = root / "kept.log";
    logging::configure(options);
    auto bad = options;
    bad.file = root;  // Directory cannot be opened as a log file.
    threw = false;
    try {
      logging::configure(bad);
    } catch (const std::runtime_error&) {
      threw = true;
    }
    CHECK(threw);
    PN_LOG_WARN("test", "configuration retained");
    CHECK(read(options.file).find("configuration retained")
          != std::string::npos);
    bad = options;
    bad.max_file_bytes = 0;
    threw = false;
    try {
      logging::configure(bad);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    CHECK(threw);
    setenv("PURE_NAV_LOG_LEVEL", "debug", 1);
    setenv("PURE_NAV_LOG_DIR", (root / "env").c_str(), 1);
    logging::configureFromEnvironment("test");
    PN_LOG_DEBUG("env", "environment configured");
    CHECK(read(root / "env" / ("test-" + std::to_string(getpid()) + ".log"))
              .find("environment configured")
          != std::string::npos);
    unsetenv("PURE_NAV_LOG_LEVEL");
    unsetenv("PURE_NAV_LOG_DIR");
  }
  void environmentOverrides() {
    setenv("PURE_NAV_LOG_LEVEL", "warn", 1);
    setenv("PURE_NAV_LOG_CONSOLE_LEVEL", "error", 1);
    setenv("PURE_NAV_LOG_FILE_LEVEL", "debug", 1);
    setenv("PURE_NAV_LOG_COLOR", "always", 1);
    setenv("PURE_NAV_LOG_DIR", (root / "env-independent").c_str(), 1);
    logging::configureFromEnvironment("separated");
    const auto capture = root / "env-console.log";
    {
      StderrCapture redirect(capture);
      PN_LOG_DEBUG("env", "file detail");
      PN_LOG_ERROR("env", "both outputs");
    }
    CHECK(read(capture) == "\033[1;31m[ERROR] both outputs\033[0m\n");
    const auto file = root / "env-independent"
                    / ("separated-" + std::to_string(getpid()) + ".log");
    CHECK(read(file).find("file detail") != std::string::npos);
    CHECK(read(file).find('\033') == std::string::npos);
    for (const auto* key : {"PURE_NAV_LOG_CONSOLE_LEVEL",
                            "PURE_NAV_LOG_FILE_LEVEL", "PURE_NAV_LOG_COLOR"}) {
      const std::string previous(std::getenv(key));
      setenv(key, "invalid", 1);
      bool threw = false;
      try {
        logging::configureFromEnvironment("separated");
      } catch (const std::invalid_argument&) {
        threw = true;
      }
      CHECK(threw);
      PN_LOG_DEBUG("env", "previous config retained ", key);
      CHECK(read(file).find(std::string("previous config retained ") + key)
            != std::string::npos);
      setenv(key, previous.c_str(), 1);
    }
    for (const auto* key : {"PURE_NAV_LOG_LEVEL", "PURE_NAV_LOG_CONSOLE_LEVEL",
                            "PURE_NAV_LOG_FILE_LEVEL", "PURE_NAV_LOG_COLOR",
                            "PURE_NAV_LOG_DIR"}) {
      unsetenv(key);
    }
  }

  void appDefaults() {
    EnvironmentGuard environment;
    const auto before = std::filesystem::current_path();
    std::filesystem::current_path(root);
    logging::configureFromEnvironment("default");
    std::filesystem::current_path(before);
    const auto latest = root / "run/logs/default-latest.log";
    CHECK(std::filesystem::is_symlink(latest));
    const auto target = std::filesystem::read_symlink(latest);
    CHECK(std::regex_match(
        target.string(), std::regex("default-[0-9]{8}_[0-9]{6}-"
                                    + std::to_string(getpid()) + R"(\.log)")));
    const auto capture = root / "app-console.log";
    {
      StderrCapture redirect(capture);
      PN_LOG_DEBUG("planner", "details");
      PN_LOG_INFO("planner", "ready");
      PN_LOG_WARN("line\nbreak", "warn");
    }
    CHECK(read(capture)
          == "[INFO] [planner] ready\n[WARN] [line\\nbreak] warn\n");
    CHECK(read(latest).find("[function=appDefaults] details")
          != std::string::npos);

    setenv("PURE_NAV_LOG_LEVEL", "warn", 1);
    setenv("PURE_NAV_LOG_COLOR", "always", 1);
    const auto file = logging::configureForApp("app", root / "preferred");
    CHECK(file.parent_path() == root / "preferred");
    {
      StderrCapture redirect(capture);
      PN_LOG_DEBUG("driver", "debug");
      PN_LOG_INFO("driver", "info");
      PN_LOG_WARN("driver", "warning");
    }
    CHECK(read(capture) == "\033[33m[WARN] [driver] warning\033[0m\n");
    CHECK(read(file).find("debug") != std::string::npos);
    CHECK(read(file).find('\033') == std::string::npos);
    setenv("PURE_NAV_LOG_LEVEL", "trace", 1);
    setenv("PURE_NAV_LOG_CONSOLE_LEVEL", "off", 1);
    setenv("PURE_NAV_LOG_DIR", (root / "override").c_str(), 1);
    const auto overridden = logging::configureForApp("app", root / "preferred");
    CHECK(overridden.parent_path() == root / "override");
    PN_LOG_TRACE("driver", "trace enabled");
    CHECK(read(overridden).find("trace enabled") != std::string::npos);
    for (const auto* disabled : {"off", "none"}) {
      setenv("PURE_NAV_LOG_DIR", disabled, 1);
      CHECK(logging::configureForApp("app", root / "unused").empty());
      CHECK(!logging::enabled(logging::Level::kError));
      CHECK(!std::filesystem::exists(root / "unused"));
    }
  }

  void history() {
    logging::Options options;
    options.console = false;
    options.file = root / "history.log";
    options.level = logging::Level::kDebug;
    logging::configure(options);
    for (int i = 0; i < 300; ++i) {
      if (i % 2 == 0) {
        PN_LOG_INFO("ring", i);
      } else {
        PN_LOG_DEBUG("ring", i);
      }
    }
    const auto all = logging::recentRecords(1000, logging::Level::kTrace);
    CHECK(all.size() == 256);
    CHECK(all.front().message == "44");
    CHECK(all.back().message == "299");
    const auto recent = logging::recentRecords();
    CHECK(recent.size() == 64);
    CHECK(recent.front().message == "172");
    CHECK(recent.back().message == "298");
    CHECK(recent.back().component == "ring");
    CHECK(recent.back().level == logging::Level::kInfo);
    CHECK(recent.back().timestamp_ms > 0);
    CHECK(logging::recentRecords(0).empty());
    CHECK(logging::recentRecords(5, logging::Level::kWarn).empty());
    PN_LOG_ERROR("test", "multi\nline");
    CHECK(logging::recentRecords(1).back().message == "multi\nline");
  }

  void independentFallback() {
    logging::Options options;
    options.console_level = logging::Level::kError;
    options.file_level = logging::Level::kDebug;
    options.color = logging::ColorMode::kNever;
    options.file = root / "independent-failure.log";
    options.backup_count = 1;
    options.max_file_bytes = 1;
    logging::configure(options);
    PN_LOG_DEBUG("test", "first");
    std::filesystem::create_directory(options.file.string() + ".1");
    std::ofstream(options.file.string() + ".1/blocker") << "occupied";
    const auto capture = root / "independent-fallback.log";
    {
      StderrCapture redirect(capture);
      PN_LOG_DEBUG("test", "file-only fallback");
      PN_LOG_DEBUG("test", "later detail");
      PN_LOG_ERROR("test", "one error");
    }
    const auto text = read(capture);
    CHECK(text == "[ERROR] file output failed; using stderr until reconfigured\n"
                  "[DEBUG] file-only fallback\n[DEBUG] later detail\n[ERROR] one error\n");
    // 重新配置后退出故障回退，不应继续向终端泄漏 DEBUG。
    options.file = root / "recovered.log";
    options.max_file_bytes = 1024;
    logging::configure(options);
    {
      StderrCapture redirect(capture);
      PN_LOG_DEBUG("test", "recovered detail");
    }
    CHECK(read(capture).empty());
    CHECK(read(options.file).find("recovered detail") != std::string::npos);
  }

  void ioFailure() {
    logging::Options options;
    options.console = false;
    options.max_file_bytes = 1;
    options.backup_count = 1;
    options.file = root / "failure.log";
    logging::configure(options);
    PN_LOG_INFO("test", "first");
    // Force rotation to fail, then verify later records still reach stderr.
    std::filesystem::create_directory(options.file.string() + ".1");
    std::ofstream(options.file.string() + ".1/blocker") << "occupied";
    const auto capture = root / "stderr.log";
    const int saved = dup(STDERR_FILENO);
    FILE* sink = std::fopen(capture.c_str(), "w");
    CHECK(sink != nullptr);
    if (!sink) {
      close(saved);
      return;
    }
    dup2(fileno(sink), STDERR_FILENO);
    PN_LOG_ERROR("test", "fallback record");
    PN_LOG_ERROR("test", "subsequent record");
    logging::flush();
    dup2(saved, STDERR_FILENO);
    close(saved);
    std::fclose(sink);
    const auto text = read(capture);
    CHECK(text.find("file output failed") != std::string::npos);
    CHECK(text.find("fallback record") != std::string::npos);
    CHECK(text.find("subsequent record") != std::string::npos);
  }
}  // namespace
int main() {
  EnvironmentGuard environment;
  char pattern[] = "/tmp/pure-nav-log-XXXXXX";
  const auto* directory = mkdtemp(pattern);
  if (!directory) {
    return 1;
  }
  root = directory;
  pure_nav_test::run("independent output formats and colors", outputFormats);
  pure_nav_test::run("independent sink thresholds", independentLevels);
  pure_nav_test::run("filtering and escaping", filtering);
  pure_nav_test::run("concurrent complete records", concurrency);
  pure_nav_test::run("bounded rotation", rotation);
  pure_nav_test::run("configuration and environment", configuration);
  pure_nav_test::run("independent environment overrides", environmentOverrides);
  pure_nav_test::run("application defaults and overrides", appDefaults);
  pure_nav_test::run("bounded filtered history", history);
  pure_nav_test::run("file failure fallback", ioFailure);
  pure_nav_test::run("independent fallback and recovery", independentFallback);
  logging::configure(logging::Options{});
  std::filesystem::remove_all(root);
  return pure_nav_test::summary();
}
