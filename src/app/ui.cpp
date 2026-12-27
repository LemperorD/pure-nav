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

#include "app_common/app_options.hpp"
#include "config/yaml.hpp"
#ifdef PURE_NAV_UI_VISUAL
#include "visual/viewer.hpp"
#endif

namespace {
  struct UiOptions {
    std::filesystem::path snapshot;
    std::string autoaim_snapshot;
    std::string prior_map;
    std::string host;
    int port{8080};
    int autoaim_port{8081};
    bool visual_enabled{false};
    bool web_enabled{true};
    bool help{false};
    bool check{false};
  };

  class WebProcess;
  UiOptions loadOptions(int argc, char** argv);
  void execWebServer(const UiOptions& options);
  int runUi(const UiOptions& options);
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    if (options.check) {
      std::cout << "ui config valid; visual=" << options.visual_enabled
                << " web=" << options.web_enabled << '\n';
      return 0;
    }
    pure::app::configureAppLogging("ui");
    PN_LOG_DEBUG("ui", "snapshot=", options.snapshot.string(),
                 " host=", options.host, " port=", options.port,
                 " autoaim_port=", options.autoaim_port);
    return runUi(options);
  } catch (const std::exception& error) {
    PN_LOG_ERROR("ui", "ui process: ", error.what());
    return 1;
  }
}

namespace {
  void execWebServer(const UiOptions& options) {
    std::vector<std::string> arguments{PURE_NAV_PYTHON,
                                       PURE_NAV_UI_SERVER,
                                       "--snapshot",
                                       options.snapshot.string(),
                                       "--host",
                                       options.host,
                                       "--port",
                                       std::to_string(options.port),
                                       "--autoaim-snapshot",
                                       options.autoaim_snapshot,
                                       "--autoaim-port",
                                       std::to_string(options.autoaim_port)};
    if (!options.prior_map.empty()) {
      arguments.push_back("--prior-map");
      arguments.push_back(options.prior_map);
    }
    std::vector<char*> argv;
    for (auto& argument : arguments) {
      argv.push_back(argument.data());
    }
    argv.push_back(nullptr);
    execv(PURE_NAV_PYTHON, argv.data());
  }

  // 先启动 Web 子进程，再在主线程创建本地窗口；任何退出路径均回收子进程。
  class WebProcess {
  public:
    explicit WebProcess(const UiOptions& options) {
      const auto parent = getpid();
      pid_ = fork();
      if (pid_ < 0) {
        throw std::runtime_error("cannot fork Web server");
      }
      if (pid_ == 0) {
        if (prctl(PR_SET_PDEATHSIG, SIGTERM) != 0 || getppid() != parent) {
          _exit(1);
        }
        execWebServer(options);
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

  UiOptions loadOptions(int argc, char** argv) {
    const auto args = pure::app::parseAppArguments(
        argc, argv, PURE_NAV_UI_CONFIG,
        "pure_nav_ui_process [--config ui.yaml] [--check-config]");
    UiOptions options;
    options.help = args.help;
    options.check = args.check;
    if (args.help) {
      return options;
    }
    namespace cfg = pure::common::config;
    const auto path = args.path.string();
    const auto root = cfg::load(path);
    cfg::keys(root, {"snapshot", "autoaim_snapshot", "visual", "web"}, "ui");
    options.snapshot = cfg::resolve(path,
                                    cfg::value<std::string>(root, "snapshot"));
    options.autoaim_snapshot =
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
      options.prior_map =
          cfg::resolve(path, web["prior_map"].as<std::string>()).string();
      if (!std::filesystem::is_regular_file(options.prior_map)) {
        throw std::invalid_argument(
            "ui.web.prior_map must name an existing PGM map YAML");
      }
    }
    options.visual_enabled = cfg::value<bool>(visual, "enabled");
    options.web_enabled = cfg::value<bool>(web, "enabled");
    options.host = cfg::value<std::string>(web, "host");
    options.port = cfg::value<int>(web, "port");
    options.autoaim_port = web["autoaim_port"] ? web["autoaim_port"].as<int>()
                                               : 8081;
    if (options.autoaim_snapshot.empty() || options.autoaim_port < 1
        || options.autoaim_port > 65535
        || options.autoaim_port == options.port) {
      throw std::invalid_argument(
          "autoaim requires a valid separate port and snapshot");
    }
    if (options.snapshot.empty()
        || (!options.visual_enabled && !options.web_enabled)
        || options.host.empty() || options.port < 1 || options.port > 65535) {
      throw std::invalid_argument(
          "invalid ui snapshot, enabled views or web host/port");
    }
#ifndef PURE_NAV_UI_VISUAL
    if (options.visual_enabled) {
      throw std::invalid_argument(
          "visual enabled: rebuild with -DPURE_NAV_UI_VISUAL=ON");
    }
#endif
    return options;
  }

  int runUi(const UiOptions& options) {
#ifdef PURE_NAV_UI_VISUAL
    if (options.visual_enabled) {
      if (options.web_enabled) {
        PN_LOG_INFO("ui", "starting local RViz viewer + Web server on ",
                    options.host, ":", options.port);
        WebProcess server(options);
        const auto result = pure::ui::runViewer(
            options.snapshot, [&] { return server.exited(); });
        if (!pure::ui::viewerInterrupted() && server.exited()) {
          throw std::runtime_error(
              "Web server exited; check host/port availability");
        }
        return result;
      }
      PN_LOG_INFO("ui", "starting local RViz viewer");
      return pure::ui::runViewer(options.snapshot);
    }
#endif
    PN_LOG_INFO("ui", "starting Web server on ", options.host, ":",
                options.port);
    pure::common::log::flush();
    execWebServer(options);
    throw std::runtime_error("cannot start Python Web server");
  }
}  // namespace
