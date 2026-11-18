#pragma once
#include "nav_common/runtime/navigation_backend.hpp"

namespace pure::app {
// The caller is the input/coordinator thread. Starts seven autonomous workers,
// joins all of them before returning/throwing, then publishes an invalid zero.
// stop_requested is queried only by the calling thread (e.g. a signal flag).
void runNavigation(NavigationRuntime& runtime, const NavigationConfig& config,
                   NavigationBackend& backend, const std::function<bool()>& stop_requested);
} // namespace pure::app
