#pragma once
#include "common/parameters.hpp"
namespace pure::slam::detail {
std::unique_ptr<core::INavigationFactory> superFactory(Config config, const YAML::Node& profile);
std::unique_ptr<core::INavigationFactory> pointFactory(Config config, const YAML::Node& profile);
std::unique_ptr<core::INavigationFactory> fasterFactory(Config config, const YAML::Node& profile);
}
