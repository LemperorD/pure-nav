#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "app_common/process_supervisor.hpp"
#include "app_common/app_options.hpp"

namespace {
  struct Options {
    bool help{false};
    bool check{false};
    std::vector<pure::app::Process> processes;
  };
  Options loadOptions(int argc, char** argv);
}  // namespace

int main(int argc, char** argv) {
  using namespace pure::app;
  std::vector<Process> processes;
  try {
    auto options = loadOptions(argc, argv);
    if (options.help || options.check) {
      return 0;
    }
    configureAppLogging("pure_nav");
    processes = std::move(options.processes);
    installStopHandlers();
    for (auto& p : processes) {
      if (stopping) {
        break;
      }
      startProcess(p);
    }

    bool failed = false;
    while (!stopping && !failed) {
      failed = processExited(processes);
      if (!failed) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }

    PN_LOG_INFO("supervisor", "stopping process group");
    stopProcesses(processes);
    PN_LOG_INFO("supervisor", "all processes reaped");
    return failed ? 1 : 0;
  } catch (const std::exception& error) {
    stopProcesses(processes);
    PN_LOG_ERROR("supervisor", "pure_nav: ", error.what());
    return 1;
  }
}

namespace {
  Options loadOptions(int argc, char** argv) {
    const auto args = pure::app::parseAppArguments(argc, argv, PURE_NAV_PROCESS_CONFIG,
          "pure_nav [--config pure_nav.yaml] [--check-config]");
    Options options{args.help, args.check, {}};
    if (!args.help) {
      options.processes = pure::app::loadProcesses(args.path);
      if (args.check) {
        for (const auto& process : options.processes) {
          std::cout << process.name << ": " << process.args.front() << '\n';
        }
      }
    }
    return options;
  }
}  // namespace
