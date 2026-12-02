#include "map_io.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <unistd.h>
namespace nav = pure::navigation;
void check(bool value) { if (!value) throw std::runtime_error("map check failed"); }
template<class F> void rejects(F f) {
  try { f(); } catch (const std::exception&) { return; }
  throw std::runtime_error("expected map error");
}
std::string contents(const std::filesystem::path& path) {
  std::ifstream f(path); std::ostringstream s; s << f.rdbuf(); return s.str();
}
int main() {
  const auto dir = std::filesystem::temp_directory_path() / ("pure-nav-map-" + std::to_string(getpid()));
  try {
    std::filesystem::create_directories(dir);
    const auto file = dir / "map.xyz";
    { std::ofstream f(file); f << "# map\n\n0 0 0\n1 0 0 3\n0 1 0\n0 0 1\n1 1 1 8\n"; }
    auto map = nav::readPointMap(file);
    check(map.complete && map.header.frame == pure::core::Frame::kMap && map.points.size() == 5);
    check(map.points[1].intensity == 3);
    const auto output = dir / "nested/out.xyz";
    nav::writePointMap(output, map);
    auto roundtrip = nav::readPointMap(output);
    check(roundtrip.points[4].position.isApprox(map.points[4].position));
    const auto original = contents(output);
    map.points[0].intensity = std::numeric_limits<float>::quiet_NaN();
    rejects([&] { nav::writePointMap(output, map); });
    check(contents(output) == original);
    check(std::distance(std::filesystem::directory_iterator(output.parent_path()), std::filesystem::directory_iterator()) == 1);
    map = roundtrip; map.complete = false;
    rejects([&] { nav::writePointMap(output, map); });
    { std::ofstream f(file); f << "0 0 0 extra\n"; }
    rejects([&] { nav::readPointMap(file); });
    { std::ofstream f(file); f << "0 0 0\n"; }
    rejects([&] { nav::readPointMap(file); });
    rejects([&] { nav::readPointMap(dir / "missing"); });
    std::filesystem::remove_all(dir);
  } catch (const std::exception& e) {
    std::filesystem::remove_all(dir); std::cerr << e.what() << '\n'; return 1;
  }
}
