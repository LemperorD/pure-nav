#include "config/yaml.hpp"
#include <fstream>
#include <iostream>
#include <unistd.h>
namespace cfg = pure::common::config;
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception&) { return; }
  throw std::runtime_error("expected configuration error");
}
int main() {
  auto dir = std::filesystem::temp_directory_path() / ("pure-nav-yaml-" + std::to_string(getpid()));
  try {
    std::filesystem::create_directories(dir);
    auto file = dir / "config.yaml";
    std::ofstream(file) << "module:\n  rate: 10\n";
    auto root = cfg::load(file);
    cfg::keys(root, {"module"}, "test");
    if (cfg::number(root["module"], "rate") != 10 || cfg::count(root["module"], "rate") != 10)
      throw std::runtime_error("read failed");
    cfg::version(root);
    rejects([&] { cfg::keys(root, {"typo"}, "test"); });
    rejects([&] { cfg::value<int>(root, "absent"); });
    if (cfg::resolve(file, "nested/tuning.yaml") != dir / "nested/tuning.yaml"
        || cfg::moduleFile(dir) != file) throw std::runtime_error("path resolution failed");
    std::ofstream(file) << "module:\n  rate: 10\n  rate: 20\n";
    rejects([&] { cfg::load(file); });
    std::ofstream(file) << "value: .nan\ncount: -1\nversion: 2\n";
    root = cfg::load(file);
    rejects([&] { cfg::number(root, "value"); });
    rejects([&] { cfg::count(root, "count"); });
    rejects([&] { cfg::version(root); });
    std::filesystem::remove_all(dir);
    rejects([&] { cfg::load(file); });
    rejects([&] { cfg::moduleFile(dir); });
    std::cout << "common YAML checks passed\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n'; std::filesystem::remove_all(dir); return 1;
  }
}
