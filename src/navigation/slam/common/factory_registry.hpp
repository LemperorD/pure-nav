#pragma once
#include "pure_nav/slam.hpp"
namespace pure::slam::detail {
std::unique_ptr<core::INavigationFactory> superFactory(Config config);
std::unique_ptr<core::INavigationFactory> pointFactory(Config config);
std::unique_ptr<core::INavigationFactory> fasterFactory(Config config);
}
