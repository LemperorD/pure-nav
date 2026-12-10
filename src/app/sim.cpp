#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "log/log.hpp"
#include "simulation/simulation.hpp"

namespace {
  volatile std::sig_atomic_t stopping = 0;
  void onSignal(int) {
    stopping = 1;
  }
}  // namespace

int main(int argc, char** argv) {
  try {
    pure::common::log::configureFromEnvironment("simulation");
    auto path = pure::simulation::defaultConfigPath();
    bool check = false;
    bool fast = false;
    std::uint64_t steps = 0;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout
            << "Usage: pure_nav_simulation_cli [--config simulation.yaml] "
               "[--check-config] [--steps N] [--fast]\n";
        return 0;
      } else if (arg == "--config" && i + 1 < argc) {
        path = argv[++i];
      } else if (arg == "--check-config") {
        check = true;
      } else if (arg == "--fast") {
        fast = true;
      } else if (arg == "--steps" && i + 1 < argc) {
        const std::string value(argv[++i]);
        const auto parsed = std::from_chars(value.data(),
                                            value.data() + value.size(), steps);
        if (parsed.ec != std::errc{}
            || parsed.ptr != value.data() + value.size() || steps == 0) {
          throw std::invalid_argument("--steps requires a positive integer");
        }
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }
    const auto config = pure::simulation::loadConfig(path);
    if (check) {
      std::cout << "simulation config valid; gazebo_classic_available="
                << pure::simulation::gazeboClassicAvailable()
                << "; gazebosim_available="
                << pure::simulation::gazeboSimAvailable()
                << "; ignition_available="
                << pure::simulation::ignitionGazeboAvailable()
                << "; mujoco_available="
                << pure::simulation::mujocoAvailable() << '\n';
      return 0;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    auto simulation =
        pure::simulation::makeFactory(config)->createTypedProduct();
    simulation->init();
    simulation->start();
    PN_LOG_INFO("simulation",
                "started simulation; frequency=", simulation->getFreq());
    const auto period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / simulation->getFreq()));
    auto next = std::chrono::steady_clock::now();
    std::uint64_t completed = 0;
    while (!stopping && (steps == 0 || completed < steps)) {
      if (!simulation->running()) {
        throw std::runtime_error("simulation stopped unexpectedly");
      }
      simulation->step();
      ++completed;
      if (!fast) {
        next += period;
        std::this_thread::sleep_until(next);
      }
    }
    simulation->stop();
    std::cout << "simulation stopped; steps=" << completed
              << " time_s=" << simulation->state().time_s << '\n';
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("simulation", error.what());
    return 1;
  }
}
