#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <thread>

#include "app_common/app_options.hpp"
#include "app_common/simulation_config.hpp"
#include "simulation/simulation.hpp"

namespace {
  struct Options {
    pure::simulation::SimulationConfig config;
    bool help{false};
    bool check{false};
    bool fast{false};
    std::uint64_t steps{0};
  };
  Options loadOptions(int argc, char** argv);
  std::uint64_t run(pure::core::ISimulation& simulation, const Options& options);
}  // namespace

int main(int argc, char** argv) {
  try {
    auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    if (options.check) {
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
    pure::app::configureAppLogging("simulation");
    pure::app::installStopHandlers();
    const auto& config = options.config;
    PN_LOG_DEBUG("sim", "steps=", options.steps, " fast=", options.fast, " step_size_s=",config.step_size_s);
    auto simulation =
        pure::simulation::makeFactory(config)->createTypedProduct();
    simulation->init();
    simulation->start();
    PN_LOG_INFO("sim","backend=", config.backend, " started (model=",config.model,", world=",config.world.string(),")");
    const auto completed = run(*simulation, options);
    simulation->stop();
    PN_LOG_INFO("sim", "stopped after ",completed," steps");
    std::cout << "simulation stopped; steps=" << completed
              << " time_s=" << simulation->state().time_s << '\n';
    return 0;
  } catch (const std::exception& error) {
    PN_LOG_ERROR("simulation", error.what());
    return 1;
  }
}

namespace {
  Options loadOptions(int argc, char** argv) {
    const auto args = pure::app::parseAppArguments(argc, argv, pure::simulation::defaultConfigPath(),
        "pure_nav_simulation_cli [--config simulation.yaml] [--check-config] [--steps N] [--fast]",
        {"--steps"}, {"--fast"});
    Options options;
    options.help = args.help;
    options.check = args.check;
    if (args.help) {
      return options;
    }
    const auto settings = pure::app::loadSimulationSettings(args.path);
    options.config = settings.scene;
    if (settings.runtime.IsMap()) {
      if (settings.runtime["steps"]) {
        options.steps = pure::common::config::count(settings.runtime, "steps");
      }
      if (settings.runtime["fast"]) {
        options.fast = settings.runtime["fast"].as<bool>();
      }
    }
    for (const auto& [arg, value] : args.overrides) {
      if (arg == "--fast") {
        options.fast = true;
      } else {
        const auto parsed = std::from_chars(value.data(), value.data()+value.size(), options.steps);
        if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() || options.steps == 0) {
          throw std::invalid_argument("--steps requires a positive integer");
        }
      }
    }
    return options;
  }

  std::uint64_t run(pure::core::ISimulation& simulation, const Options& options) {
    const auto period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / simulation.getFreq()));
    auto next = std::chrono::steady_clock::now();
    std::uint64_t completed = 0;
    while (!pure::app::stopping && (options.steps == 0 || completed < options.steps)) {
      if (!simulation.running()) {
        throw std::runtime_error("simulation stopped unexpectedly");
      }
      simulation.step();
      ++completed;
      if (!options.fast) {
        next += period;
        std::this_thread::sleep_until(next);
      }
    }
    return completed;
  }
}  // namespace
