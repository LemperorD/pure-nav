#pragma once
#include "pure_nav/runtime.hpp"

namespace pure::app {
// Shared-library integration boundary (same compiler/C++ ABI as the application).
// next() runs only on the sensor worker; poll must return within 50 ms so signal
// shutdown stays responsive. publish() runs on the independent control worker.
// Backend implementation must serialize its own IPC and device resources.
class NavigationBackend {
public:
  virtual ~NavigationBackend() = default;
  virtual AutonomousModules modules() = 0;
  enum class InputStatus { kWaiting, kScan, kFinished };
  virtual InputStatus next(core::LocalizationInput& input) = 0;
  virtual void publish(const core::ChassisCommand& command) = 0;
};
// Export both symbols from an integration library. destroy must not throw.
using CreateNavigationBackend = NavigationBackend* (*)(const char* navigation_config);
using DestroyNavigationBackend = void (*)(NavigationBackend*);
// extern "C" NavigationBackend* pure_nav_create_backend(const char*);
// extern "C" void pure_nav_destroy_backend(NavigationBackend*);
} // namespace pure::app
