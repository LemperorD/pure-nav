#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <string>

#include "config/yaml.hpp"
#include "visual/viewer.hpp"

namespace {
  struct Options {
    std::filesystem::path snapshot;
    bool help{false};
  };

  Options loadOptions(int argc, char** argv);
}  // namespace

int main(int argc, char** argv) {
  try {
    const auto options = loadOptions(argc, argv);
    if (options.help) {
      return 0;
    }
    return pure::ui::runViewer(options.snapshot);
  } catch (const std::exception& error) {
    std::cerr << "pure_nav_rviz: " << error.what() << '\n';
    return 1;
  }
}

namespace {
  Options loadOptions(int argc, char** argv) {
    Options options;
    std::filesystem::path ui_config = PURE_NAV_UI_CONFIG;
    bool explicit_snapshot = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg(argv[i]);
      if (arg == "--help" || arg == "-h") {
        std::cout
            << "Usage: pure_nav_rviz [--config ui.yaml] [--snapshot FILE]\n";
        options.help = true;
        return options;
      }
      if (arg == "--config" && i + 1 < argc) {
        ui_config = argv[++i];
      } else if (arg == "--snapshot" && i + 1 < argc) {
        options.snapshot = argv[++i];
        explicit_snapshot = true;
      } else {
        throw std::invalid_argument("unknown option or missing value: " + arg);
      }
    }
    if (!explicit_snapshot) {
      const auto root = pure::common::config::load(ui_config);
      options.snapshot = pure::common::config::resolve(
          ui_config,
          pure::common::config::value<std::string>(root, "snapshot"));
    }
    return options;
  }
}  // namespace
