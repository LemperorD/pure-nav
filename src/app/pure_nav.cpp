#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "appcommon/process_supervisor.hpp"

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
    stopProcesses(processes);
    return failed ? 1 : 0;
  } catch (const std::exception& error) {
    stopProcesses(processes);
    std::cerr << "pure_nav: " << error.what() << '\n';
    return 1;
  }
}
