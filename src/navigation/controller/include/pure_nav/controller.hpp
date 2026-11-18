#pragma once
#include "navigation_factory.hpp"
#include <filesystem>

namespace pure::controller {
/// Repository configuration, independent of the working directory.
std::filesystem::path defaultConfigPath();
/// Validate YAML and capture an immutable configuration snapshot.
/// Each product is independent; the assembly layer must call init().
std::unique_ptr<core::INavigationFactory> makeFactory(
    const std::filesystem::path& config_path = defaultConfigPath());
}
