#include "pure_nav/navigation_backend.hpp"
#include "pure_nav/slam.hpp"
#include "pure_nav/planner.hpp"
#include "pure_nav/controller.hpp"
#include <atomic>
#include <chrono>
#include <csignal>
#include <dlfcn.h>
#include <iostream>
#include <mutex>
#include <thread>

namespace {
volatile std::sig_atomic_t stopping = 0;
void onSignal(int) { stopping = 1; }
template<class T> std::unique_ptr<T> createModule(const pure::core::INavigationFactory& factory) {
  auto product = factory.createTypedProduct();
  auto* typed = dynamic_cast<T*>(product.get());
  if (!typed) throw std::logic_error("factory returned wrong navigation product");
  product.release();
  return std::unique_ptr<T>(typed);
}
struct BackendLibrary {
  void* library{};
  pure::app::NavigationBackend* backend{};
  pure::app::DestroyNavigationBackend destroy{};
  ~BackendLibrary() {
    if (backend) destroy(backend);
    if (library) dlclose(library);
  }
  void load(const std::string& path, const std::string& config) {
    library = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!library) throw std::runtime_error(dlerror());
    auto create = reinterpret_cast<pure::app::CreateNavigationBackend>(dlsym(library, "pure_nav_create_backend"));
    destroy = reinterpret_cast<pure::app::DestroyNavigationBackend>(dlsym(library, "pure_nav_destroy_backend"));
    if (!create || !destroy) throw std::runtime_error("backend must export create and destroy symbols");
    backend = create(config.c_str());
    if (!backend) throw std::runtime_error("backend creation returned null");
  }
};
}
int main(int argc, char** argv) {
  try {
    std::string path = PURE_NAV_NAVIGATION_CONFIG, backend_path;
    bool check = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help") {
        std::cout << "Usage: pure_nav_navigation_process [--config navigation.yaml] [--backend LIB.so] [--check-config]\n";
        return 0;
      }
      if (arg == "--check-config") { check = true; continue; }
      if ((arg != "--config" && arg != "--backend") || ++i == argc)
        throw std::invalid_argument("unknown option or missing value: " + arg);
      (arg == "--config" ? path : backend_path) = argv[i];
    }
    auto config = pure::app::loadNavigationConfig(path);
    if (backend_path.empty()) backend_path = config.backend.string();
    auto factory = pure::slam::makeFactoryFor(config.slam_algorithm,
        config.mapping ? pure::core::ISlam::SlamMode::kMapping : pure::core::ISlam::SlamMode::kLocalization,
        config.prior_map);
    std::unique_ptr<pure::core::INavigationFactory> planner, controller_factory;
    if (config.autonomous) {
      planner = pure::planner::makeFactoryFor(config.planner_algorithm);
      controller_factory = pure::controller::makeFactoryFor(config.controller_algorithm);
    }
    if (check) {
      if (!config.prior_map.empty()) pure::app::readMap(config.prior_map);
      for (const auto& scan : config.scans) pure::app::readScan(scan);
      std::cout << "navigation config valid; workers=" << (config.autonomous ? 2 : 1) << '\n';
      return 0;
    }
    BackendLibrary library;
    if (!backend_path.empty()) library.load(backend_path, path);
    if ((config.autonomous || config.scans.empty()) && !library.backend)
      throw std::invalid_argument("live input/autonomous operation requires backend in navigation YAML with calibrated sensor adapter and navigation products; use scans for remote mapping replay");
    if (library.backend && !config.scans.empty())
      throw std::invalid_argument("choose backend live input or configured scan replay");
    auto modules = library.backend ? library.backend->modules() : pure::app::AutonomousModules{};
    if (config.autonomous) {
      modules.planner = createModule<pure::core::IPlan>(*planner);
      modules.controller = createModule<pure::core::IControl>(*controller_factory);
    }
    pure::app::NavigationRuntime runtime(config, *factory, std::move(modules));
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::atomic<bool> done{false};
    std::exception_ptr control_error;
    std::thread controller;
    if (config.autonomous) {
      const auto frequency = runtime.controllerFrequency();
      controller = std::thread([&, frequency] {
        try {
          using Clock = std::chrono::steady_clock;
          const auto period = std::chrono::duration<double>(1 / frequency);
          auto previous = Clock::now();
          while (!done && !stopping) {
            const auto now = Clock::now();
            const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
            library.backend->publish(runtime.control(ns, std::chrono::duration<double>(now - previous).count()));
            previous = now;
            const auto deadline = now + period;
            while (!done && !stopping) {
              const auto remaining = std::chrono::duration<double>(deadline - Clock::now());
              if (remaining.count() <= 0) break;
              std::this_thread::sleep_for(std::min(remaining, std::chrono::duration<double>(.02)));
            }
          }
        } catch (...) { control_error = std::current_exception(); done = true; }
      });
    }
    std::exception_ptr input_error;
    try {
      std::cout << "navigation workers=" << runtime.workerCount() << '\n';
      if (library.backend) {
        while (!done && !stopping) {
          pure::core::LocalizationInput input;
          const auto status = library.backend->next(input);
          if (status == pure::app::NavigationBackend::InputStatus::kFinished) break;
          if (status == pure::app::NavigationBackend::InputStatus::kScan) runtime.process(input);
          else std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      } else {
        for (const auto& file : config.scans) {
          if (stopping) break;
          runtime.process(pure::app::readScan(file));
        }
      }
    } catch (...) { input_error = std::current_exception(); }
    done = true;
    if (controller.joinable()) controller.join();
    // Publish a final invalid zero command even after a sensor/planner exception.
    if (config.autonomous) {
      try {
        pure::core::ChassisCommand stop;
        stop.header.frame = pure::core::Frame::kBase;
        library.backend->publish(stop);
      } catch (...) {
        if (!input_error) input_error = std::current_exception();
      }
    }
    if (config.mapping) runtime.saveMap();
    if (input_error) std::rethrow_exception(input_error);
    if (control_error) std::rethrow_exception(control_error);
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "navigation process: " << error.what() << '\n';
    return 1;
  }
}
