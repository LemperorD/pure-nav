#pragma once
#include "navigation_factory.hpp"
#include <filesystem>

namespace pure::slam {
/// Repository config/slam.yaml; independent of the process working directory.
std::filesystem::path defaultConfigPath();
/// Read and validate configuration; create a factory owning an immutable snapshot.
/// Products are independent and uninitialized, following the core factory contract.
std::unique_ptr<core::INavigationFactory> makeFactory(
    const std::filesystem::path& config_path = defaultConfigPath());
}
