#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "app_common/process_supervisor.hpp"
#include "log/log.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;

  void onSignal(int) {
    stopping = 1;
  }
}  // namespace

int main(int argc, char** argv) {
  using namespace pure::app;

  std::vector<Process> processes;
  try {
    pure::common::log::configureFromEnvironment("pure_nav");
    std::filesystem::path config = PURE_NAV_PROCESS_CONFIG;
    bool check = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout
            << "Usage: pure_nav [--config pure_nav.yaml] [--check-config]\n";
        return 0;
      }
      if (arg == "--check-config") {
        check = true;
      } else if (arg == "--config" && i + 1 < argc) {
        config = argv[++i];
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }

    processes = loadProcesses(config);
    if (check) {
      for (const auto& p : processes) {
        std::cout << p.name << ": " << p.args.front() << '\n';
      }
      return 0;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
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
