#pragma once
#include "navigation_factory.hpp"
#include <filesystem>
#include <string>

namespace pure::slam {
/// The selected algorithm owns its tuning file; independent of cwd.
std::filesystem::path defaultConfigPath(const std::string& algorithm = "superlio");
std::unique_ptr<core::INavigationFactory> makeFactoryFor(
    const std::string& algorithm,
    core::ISlam::SlamMode mode = core::ISlam::SlamMode::kMapping,
    const std::filesystem::path& prior_map = {});
/// Read and validate configuration; create a factory owning an immutable snapshot.
/// Products are independent and uninitialized, following the core factory contract.
std::unique_ptr<core::INavigationFactory> makeFactory(
    const std::filesystem::path& config_path = defaultConfigPath());
/// Application mode/map override the corresponding file fields before validation.
std::unique_ptr<core::INavigationFactory> makeFactory(
    const std::filesystem::path& config_path, core::ISlam::SlamMode mode,
    const std::filesystem::path& prior_map);
}
