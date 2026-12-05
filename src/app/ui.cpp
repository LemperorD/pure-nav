#include <sys/prctl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cerrno>
#include <csignal>
#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "config/yaml.hpp"
#ifdef PURE_NAV_UI_VISUAL
#include "visual/viewer.hpp"
#endif

namespace {
  std::string autoaim_snapshot;
  std::string autoaim_port;
  std::string prior_map;
  void serve(const std::string& snapshot, const std::string& host,
             const std::string& port) {
    std::vector<std::string> arguments{PURE_NAV_PYTHON,
                                       PURE_NAV_UI_SERVER,
                                       "--snapshot",
                                       snapshot,
                                       "--host",
                                       host,
                                       "--port",
                                       port,
                                       "--autoaim-snapshot",
                                       autoaim_snapshot,
                                       "--autoaim-port",
                                       autoaim_port};
    if (!prior_map.empty()) {
      arguments.push_back("--prior-map");
      arguments.push_back(prior_map);
    }
    std::vector<char*> argv;
    for (auto& argument : arguments) {
      argv.push_back(argument.data());
    }
    argv.push_back(nullptr);
    execv(PURE_NAV_PYTHON, argv.data());
  }

  // 先启动 Web 子进程，再在主线程创建 OpenGL 上下文；任何退出路径均回收子进程。
  class WebProcess {
  public:
    WebProcess(const std::string& snapshot, const std::string& host,
               const std::string& port) {
      const auto parent = getpid();
      pid_ = fork();
      if (pid_ < 0) {
        throw std::runtime_error("cannot fork Web server");
      }
      if (pid_ == 0) {
        // 父进程异常终止时也不留下占用端口的服务；检查设置前的退出竞态。
        if (prctl(PR_SET_PDEATHSIG, SIGTERM) != 0 || getppid() != parent) {
          _exit(1);
        }
        serve(snapshot, host, port);
        _exit(127);
      }
    }
    ~WebProcess() {
      if (pid_ > 0) {
        kill(pid_, SIGTERM);
        while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {
        }
      }
    }
    bool exited() {
      if (pid_ < 0) {
        return true;
      }
      const auto result = waitpid(pid_, nullptr, WNOHANG);
      if (result == pid_ || (result < 0 && errno != EINTR)) {
        pid_ = -1;
        return true;
      }
      return false;
    }

  private:
    pid_t pid_{-1};
  };
}  // namespace

int main(int argc, char** argv) {
  try {
    std::string path = PURE_NAV_UI_CONFIG;
    bool check = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: pure_nav_ui_process [--config ui.yaml] "
                     "[--check-config]\n";
        return 0;
      }
      if (arg == "--check-config") {
        check = true;
      } else if (arg == "--config" && i + 1 < argc) {
        path = argv[++i];
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }
    namespace cfg = pure::common::config;
    const auto root = cfg::load(path);
    cfg::keys(root, {"snapshot", "autoaim_snapshot", "visual", "web"}, "ui");
    const auto snapshot = cfg::resolve(
        path, cfg::value<std::string>(root, "snapshot"));
    autoaim_snapshot =
        cfg::resolve(path, root["autoaim_snapshot"]
                               ? root["autoaim_snapshot"].as<std::string>()
                               : "../run/autoaim.json")
            .string();
    const auto visual = root["visual"];
    const auto web = root["web"];
    cfg::keys(visual, {"enabled"}, "ui.visual");
    cfg::keys(web, {"enabled", "host", "port", "autoaim_port", "prior_map"},
              "ui.web");
    if (web["prior_map"] && !web["prior_map"].as<std::string>().empty()) {
      prior_map =
          cfg::resolve(path, web["prior_map"].as<std::string>()).string();
      if (!std::filesystem::is_regular_file(prior_map)) {
        throw std::invalid_argument(
            "ui.web.prior_map must name an existing PGM map YAML");
      }
    }
    const auto visual_enabled = cfg::value<bool>(visual, "enabled");
    const auto web_enabled = cfg::value<bool>(web, "enabled");
    const auto host = cfg::value<std::string>(web, "host");
    const auto port = cfg::value<int>(web, "port");
    const int aim_port = web["autoaim_port"] ? web["autoaim_port"].as<int>()
                                             : 8081;
    autoaim_port = std::to_string(aim_port);
    if (autoaim_snapshot.empty() || aim_port < 1 || aim_port > 65535
        || aim_port == port) {
      throw std::invalid_argument(
          "autoaim requires a valid separate port and snapshot");
    }
    if (snapshot.empty() || (!visual_enabled && !web_enabled) || host.empty()
        || port < 1 || port > 65535) {
      throw std::invalid_argument(
          "invalid ui snapshot, enabled views or web host/port");
    }
#ifndef PURE_NAV_UI_VISUAL
    if (visual_enabled) {
      throw std::invalid_argument(
          "visual enabled: rebuild with -DPURE_NAV_UI_VISUAL=ON");
    }
#endif
    if (check) {
      std::cout << "ui config valid; visual=" << visual_enabled
                << " web=" << web_enabled << '\n';
      return 0;
    }
    const auto port_text = std::to_string(port);
#ifdef PURE_NAV_UI_VISUAL
    if (visual_enabled) {
      if (web_enabled) {
        WebProcess server(snapshot.string(), host, port_text);
        const auto result = pure::ui::runViewer(
            snapshot, [&] { return server.exited(); });
        if (!pure::ui::viewerInterrupted() && server.exited()) {
          throw std::runtime_error(
              "Web server exited; check host/port availability");
        }
        return result;
      }
      return pure::ui::runViewer(snapshot);
    }
#endif
    // 仅 Web 模式直接交接 PID，监督器的信号无需转发。
    serve(snapshot.string(), host, port_text);
    throw std::runtime_error("cannot start Python Web server");
  } catch (const std::exception& error) {
    std::cerr << "ui process: " << error.what() << '\n';
    return 1;
  }
}
