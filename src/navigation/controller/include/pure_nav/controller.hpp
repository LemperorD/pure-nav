#pragma once
#include "navigation_factory.hpp"
#include <filesystem>
#include <string>

namespace pure::controller {
/// Repository configuration, independent of the working directory.
std::filesystem::path defaultConfigPath(const std::string& algorithm = "omni_pid");
/// Select a product by name; the module finds its own tuning file.
std::unique_ptr<core::INavigationFactory> makeFactoryFor(const std::string& algorithm);
/// Validate YAML and capture an immutable configuration snapshot.
/// Each product is independent; the assembly layer must call init().
std::unique_ptr<core::INavigationFactory> makeFactory(
    const std::filesystem::path& config_path = defaultConfigPath());
}
