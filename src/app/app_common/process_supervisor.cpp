#include "app_common/process_supervisor.hpp"

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <csignal>
#include <iostream>
#include <set>
#include <stdexcept>
#include <thread>

#include "config/yaml.hpp"
#include "log/log.hpp"

extern char** environ;

namespace pure::app {
  namespace {
    void signalAll(std::vector<Process>& processes, int signal) {
      for (auto it = processes.rbegin(); it != processes.rend(); ++it) {
        if (it->pid > 0) {
          kill(-it->pid, signal);
        }
      }
    }
  }  // namespace

  std::vector<Process> loadProcesses(const std::filesystem::path& path) {
    const auto root = pure::common::config::load(path);
    pure::common::config::keys(root, {"version", "use_sim", "processes"},
                               "process config");
    pure::common::config::version(root);
    if (!root["processes"].IsSequence()) {
      throw std::invalid_argument("expected processes sequence");
    }

    const bool useSim = root["use_sim"].as<bool>(false);
    bool hasSimulation = false;
    std::vector<Process> result;
    std::set<std::string> names;
    const auto bin = std::filesystem::canonical("/proc/self/exe").parent_path();

    for (const auto& node : root["processes"]) {
      pure::common::config::keys(
          node, {"name", "enabled", "executable", "args", "config"}, "process");
      const auto name = pure::common::config::value<std::string>(node, "name");
      if ((useSim && name == "driver") || (!useSim && name == "simulation")) {
        continue;
      }
      if (!node["enabled"].as<bool>(true)) {
        continue;
      }
      if (name == "simulation") {
        hasSimulation = true;
      }

      Process p;
      p.name = node["name"].as<std::string>();
      if (p.name.empty() || !names.insert(p.name).second) {
        throw std::invalid_argument("empty/duplicate process name");
      }

      auto executable = node["executable"].as<std::string>();
      if (executable.empty() || executable.find('\0') != std::string::npos) {
        throw std::invalid_argument("invalid executable");
      }

      // 相对可执行文件从同级目录解析，避免环境变量改变启动目标。
      auto resolved = std::filesystem::path(executable);
      resolved = resolved.is_absolute() ? resolved : bin / resolved;
      if (!std::filesystem::is_regular_file(resolved)
          || access(resolved.c_str(), X_OK) != 0) {
        throw std::invalid_argument("executable unavailable: "
                                    + resolved.string());
      }
      p.args.push_back(resolved.string());

      if (node["config"]) {
        const auto value = node["config"].as<std::string>();
        if (value.empty() || value.find('\0') != std::string::npos) {
          throw std::invalid_argument("invalid process config path");
        }
        const auto child_config = (std::filesystem::absolute(path).parent_path()
                                   / value)
                                      .lexically_normal();
        if (!std::filesystem::is_regular_file(child_config)) {
          throw std::invalid_argument("process config unavailable: "
                                      + child_config.string());
        }
        p.args.insert(p.args.end(), {"--config", child_config.string()});
      }

      if (node["args"] && !node["args"].IsSequence()) {
        throw std::invalid_argument("args must be a sequence");
      }
      if (node["args"]) {
        for (const auto& arg : node["args"]) {
          auto value = arg.as<std::string>();
          if (value.find('\0') != std::string::npos) {
            throw std::invalid_argument("NUL in argument");
          }
          p.args.push_back(std::move(value));
        }
      }

      result.push_back(std::move(p));
    }
    if (useSim && !hasSimulation) {
      throw std::invalid_argument(
          "use_sim requires an enabled simulation process");
    }
    if (result.empty()) {
      throw std::invalid_argument("no enabled processes");
    }
    return result;
  }

  void stopProcesses(std::vector<Process>& processes) {
    signalAll(processes, SIGTERM);
    const auto deadline = std::chrono::steady_clock::now()
                        + std::chrono::seconds(3);
    // 子进程可能晚于首进程退出，清理完成前必须保留进程组编号。
    std::set<pid_t> reaped;
    while (std::chrono::steady_clock::now() < deadline) {
      bool waiting = false;
      for (const auto& p : processes) {
        if (p.pid > 0 && !reaped.count(p.pid)) {
          const auto result = waitpid(p.pid, nullptr, WNOHANG);
          if (result == p.pid || (result < 0 && errno == ECHILD)) {
            reaped.insert(p.pid);
          } else {
            waiting = true;
          }
        }
      }
      if (!waiting) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    signalAll(processes, SIGKILL);
    for (auto& p : processes) {
      if (p.pid > 0) {
        while (waitpid(p.pid, nullptr, 0) < 0 && errno == EINTR) {
        }
        p.pid = -1;
      }
    }
  }

  void startProcess(Process& p) {
    std::vector<char*> argv;
    for (auto& arg : p.args) {
      argv.push_back(arg.data());
    }
    argv.push_back(nullptr);

    posix_spawnattr_t attributes;
    int error = posix_spawnattr_init(&attributes);
    if (error) {
      throw std::runtime_error("spawn attribute initialization failed");
    }

    // 新进程成为进程组首进程，退出时可一并清理其后代。
    error = posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETPGROUP);
    if (!error) {
      error = posix_spawnattr_setpgroup(&attributes, 0);
    }
    pid_t pid = -1;
    if (!error) {
      error = posix_spawn(&pid, argv[0], nullptr, &attributes, argv.data(),
                          environ);
    }
    posix_spawnattr_destroy(&attributes);
    if (error) {
      throw std::runtime_error("failed to spawn " + p.name + ": "
                               + std::to_string(error));
    }

    p.pid = pid;
    PN_LOG_INFO("supervisor", "started ", p.name, " pid=", p.pid);
  }

  bool processExited(const std::vector<Process>& processes) {
    for (const auto& p : processes) {
      int status = 0;
      const auto result = waitpid(p.pid, &status, WNOHANG);
      if (result == p.pid || (result < 0 && errno != EINTR)) {
        if (result < 0) {
          PN_LOG_ERROR("supervisor", "waitpid failed: ", p.name,
                       " errno=", errno);
        } else if (WIFSIGNALED(status)) {
          PN_LOG_ERROR("supervisor", "process exited: ", p.name,
                       " signal=", WTERMSIG(status));
        } else {
          PN_LOG_ERROR("supervisor", "process exited: ", p.name,
                       " exit_code=", WEXITSTATUS(status));
        }
        return true;
      }
    }
    return false;
  }

}  // namespace pure::app
