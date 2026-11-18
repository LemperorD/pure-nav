#include "log/log.hpp"
#include "log/log.hpp" // Public header is safe to include more than once.
#include "../../../test/test_common/test_check.hpp"
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <set>
#include <thread>
#include <vector>
#include <unistd.h>

namespace logging = pure::common::log;
namespace {
std::filesystem::path root;
std::string read(const std::filesystem::path& path) {
    std::ifstream input(path);
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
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
    for (int i = 0; i < 8; ++i) workers.emplace_back([i] {
        for (int j = 0; j < 100; ++j) PN_LOG_INFO("worker", "record=", i, ':', j);
    });
    for (auto& worker : workers) worker.join();
    std::ifstream file(options.file);
    std::string line;
    std::set<std::string> records;
    while (std::getline(file, line)) {
        const auto pos = line.find("record=");
        CHECK(pos != std::string::npos);
        if (pos != std::string::npos) records.insert(line.substr(pos));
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
    for (int i = 0; i < 50; ++i) PN_LOG_INFO("rotation", "record=", i);
    CHECK(std::filesystem::file_size(options.file) <= 256);
    CHECK(std::filesystem::file_size(options.file.string() + ".1") <= 256);
    CHECK(std::filesystem::exists(options.file.string() + ".2"));
    CHECK(!std::filesystem::exists(options.file.string() + ".3"));
    CHECK(read(options.file).find("record=49") != std::string::npos);
    options.file = root / "no-backups.log";
    options.backup_count = 0;
    logging::configure(options);
    for (int i = 0; i < 10; ++i) PN_LOG_INFO("rotation", "record=", i);
    CHECK(!std::filesystem::exists(options.file.string() + ".1"));
    // A record larger than the limit remains intact; the next record rotates it.
    PN_LOG_INFO("rotation", std::string(300, 'x'));
    CHECK(read(options.file).find(std::string(300, 'x')) != std::string::npos);
    PN_LOG_INFO("rotation", "last");
    CHECK(read(options.file).find("last") != std::string::npos);
    CHECK(std::filesystem::file_size(options.file) <= 256);
}
void configuration() {
    CHECK(logging::parseLevel("debug") == logging::Level::kDebug);
    bool threw = false;
    try { logging::parseLevel("invalid"); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
    logging::Options options;
    options.console = false;
    options.file = root / "kept.log";
    logging::configure(options);
    auto bad = options;
    bad.file = root; // Directory cannot be opened as a log file.
    threw = false;
    try { logging::configure(bad); } catch (const std::runtime_error&) { threw = true; }
    CHECK(threw);
    PN_LOG_WARN("test", "configuration retained");
    CHECK(read(options.file).find("configuration retained") != std::string::npos);
    bad = options;
    bad.max_file_bytes = 0;
    threw = false;
    try { logging::configure(bad); } catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);
    setenv("PURE_NAV_LOG_LEVEL", "debug", 1);
    setenv("PURE_NAV_LOG_DIR", (root / "env").c_str(), 1);
    logging::configureFromEnvironment("test");
    PN_LOG_DEBUG("env", "environment configured");
    CHECK(read(root / "env" / ("test-" + std::to_string(getpid()) + ".log")).find("environment configured") != std::string::npos);
    unsetenv("PURE_NAV_LOG_LEVEL");
    unsetenv("PURE_NAV_LOG_DIR");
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
    if (!sink) { close(saved); return; }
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
}
int main() {
    char pattern[] = "/tmp/pure-nav-log-XXXXXX";
    const auto* directory = mkdtemp(pattern);
    if (!directory) return 1;
    root = directory;
    pure_nav_test::run("filtering and escaping", filtering);
    pure_nav_test::run("concurrent complete records", concurrency);
    pure_nav_test::run("bounded rotation", rotation);
    pure_nav_test::run("configuration and environment", configuration);
    pure_nav_test::run("file failure fallback", ioFailure);
    logging::configure(logging::Options{});
    std::filesystem::remove_all(root);
    return pure_nav_test::summary();
}
