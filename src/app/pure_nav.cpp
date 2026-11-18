#include "config/yaml.hpp"
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <csignal>
#include <cerrno>
#include <filesystem>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;

namespace {
volatile std::sig_atomic_t stopping = 0;
void onSignal(int) { stopping = 1; }
struct Process {
  std::string name;
  std::vector<std::string> args;
  pid_t pid{-1};
};
std::vector<Process> load(const std::filesystem::path& path) {
  const auto root = pure::common::config::load(path);
  if (!root.IsMap()) throw std::invalid_argument("process config must be a mapping");
  for (const auto& field : root) {
    const auto key = field.first.as<std::string>();
    if (key != "version" && key != "processes") throw std::invalid_argument("unknown process config key: " + key);
  }
  if (root["version"].as<int>() != 1 || !root["processes"].IsSequence())
    throw std::invalid_argument("expected version 1 and processes sequence");
  std::vector<Process> result;
  std::set<std::string> names;
  const auto bin = std::filesystem::canonical("/proc/self/exe").parent_path();
  for (const auto& node : root["processes"]) {
    if (!node.IsMap()) throw std::invalid_argument("process must be a mapping");
    for (const auto& field : node) {
      const auto key = field.first.as<std::string>();
      if (key != "name" && key != "enabled" && key != "executable" && key != "args" && key != "config")
        throw std::invalid_argument("unknown process key: " + key);
    }
    if (!node["enabled"].as<bool>(true)) continue;
    Process p;
    p.name = node["name"].as<std::string>();
    if (p.name.empty() || !names.insert(p.name).second) throw std::invalid_argument("empty/duplicate process name");
    auto executable = node["executable"].as<std::string>();
    if (executable.empty() || executable.find('\0') != std::string::npos) throw std::invalid_argument("invalid executable");
    // Bare executable names are always siblings, never resolved through PATH.
    auto resolved = std::filesystem::path(executable);
    resolved = resolved.is_absolute() ? resolved : bin / resolved;
    if (!std::filesystem::is_regular_file(resolved) || access(resolved.c_str(), X_OK) != 0)
      throw std::invalid_argument("executable unavailable: " + resolved.string());
    p.args.push_back(resolved.string());
    if (node["config"]) {
      const auto value = node["config"].as<std::string>();
      if (value.empty() || value.find('\0') != std::string::npos)
        throw std::invalid_argument("invalid process config path");
      const auto child_config = (std::filesystem::absolute(path).parent_path() / value).lexically_normal();
      if (!std::filesystem::is_regular_file(child_config))
        throw std::invalid_argument("process config unavailable: " + child_config.string());
      p.args.insert(p.args.end(), {"--config", child_config.string()});
    }
    if (node["args"] && !node["args"].IsSequence()) throw std::invalid_argument("args must be a sequence");
    if (node["args"]) for (const auto& arg : node["args"]) {
      auto value = arg.as<std::string>();
      if (value.find('\0') != std::string::npos) throw std::invalid_argument("NUL in argument");
      p.args.push_back(std::move(value));
    }
    result.push_back(std::move(p));
  }
  if (result.empty()) throw std::invalid_argument("no enabled processes");
  return result;
}
void signalAll(std::vector<Process>& processes, int signal) {
  for (auto it = processes.rbegin(); it != processes.rend(); ++it)
    if (it->pid > 0) kill(-it->pid, signal);
}
void shutdown(std::vector<Process>& processes) {
  signalAll(processes, SIGTERM);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  // Keep group IDs until cleanup finishes: descendants can outlive their leader.
  std::set<pid_t> reaped;
  while (std::chrono::steady_clock::now() < deadline) {
    bool waiting = false;
    for (const auto& p : processes) if (p.pid > 0 && !reaped.count(p.pid)) {
      const auto result = waitpid(p.pid, nullptr, WNOHANG);
      if (result == p.pid || (result < 0 && errno == ECHILD)) reaped.insert(p.pid);
      else waiting = true;
    }
    if (!waiting) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  signalAll(processes, SIGKILL);
  for (auto& p : processes) if (p.pid > 0) {
    while (waitpid(p.pid, nullptr, 0) < 0 && errno == EINTR) {}
    p.pid = -1;
  }
}
void start(Process& p) {
  std::vector<char*> argv;
  for (auto& arg : p.args) argv.push_back(arg.data());
  argv.push_back(nullptr);
  posix_spawnattr_t attributes;
  int error = posix_spawnattr_init(&attributes);
  if (error) throw std::runtime_error("spawn attribute initialization failed");
  error = posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
  if (!error) error = posix_spawnattr_setpgroup(&attributes, 0);
  pid_t pid = -1;
  if (!error) error = posix_spawn(&pid, argv[0], nullptr, &attributes, argv.data(), environ);
  posix_spawnattr_destroy(&attributes);
  if (error) throw std::runtime_error("failed to spawn " + p.name + ": " + std::to_string(error));
  p.pid = pid;
  std::cout << "started " << p.name << " pid=" << p.pid << '\n';
}
}
int main(int argc, char** argv) {
  std::vector<Process> processes;
  try {
    std::filesystem::path config = PURE_NAV_PROCESS_CONFIG;
    bool check = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "Usage: pure_nav [--config pure_nav.yaml] [--check-config]\n";
        return 0;
      }
      if (arg == "--check-config") check = true;
      else if (arg == "--config" && i + 1 < argc) config = argv[++i];
      else throw std::invalid_argument("unknown option or missing value: " + arg);
    }
    processes = load(config);
    if (check) {
      for (const auto& p : processes) std::cout << p.name << ": " << p.args.front() << '\n';
      return 0;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    for (auto& p : processes) { if (stopping) break; start(p); }
    bool failed = false;
    while (!stopping && !failed) {
      for (const auto& p : processes) {
        int status = 0;
        const auto result = waitpid(p.pid, &status, WNOHANG);
        if (result == p.pid || (result < 0 && errno != EINTR)) {
          std::cerr << "process exited: " << p.name << " status=" << status << '\n';
          failed = true;
          break;
        }
      }
      if (!failed) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    shutdown(processes);
    return failed ? 1 : 0;
  } catch (const std::exception& error) {
    shutdown(processes);
    std::cerr << "pure_nav: " << error.what() << '\n';
    return 1;
  }
}
