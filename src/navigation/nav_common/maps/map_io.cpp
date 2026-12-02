#include "map_io.hpp"
#include <fstream>
#include <iomanip>
#include <sstream>
#include <cstdlib>
#include <unistd.h>

namespace pure::navigation {
core::PointCloudMap readPointMap(const std::filesystem::path& path) {
  std::ifstream file(path);
  if (!file) throw std::invalid_argument("cannot open prior map: "+path.string());
  core::PointCloudMap map; map.header.frame=core::Frame::kMap; map.complete=true;
  std::string line; std::size_t line_number=0;
  while (std::getline(file,line)) {
    ++line_number;
    if (line.find_first_not_of(" \t\r")==std::string::npos || line[line.find_first_not_of(" \t\r")]=='#') continue;
    std::istringstream row(line); core::LidarPoint p;
    bool ok=static_cast<bool>(row>>p.position.x()>>p.position.y()>>p.position.z());
    row>>std::ws;
    if (ok && !row.eof()) ok=static_cast<bool>(row>>p.intensity);
    std::string extra;
    if (!ok || (row>>extra) || !p.position.allFinite() || p.position.cwiseAbs().maxCoeff()>1e6F || !std::isfinite(p.intensity))
      throw std::invalid_argument("invalid prior map point at "+path.string()+":"+std::to_string(line_number));
    map.points.push_back(p);
  }
  if (!file.eof() || map.points.size()<5) throw std::invalid_argument("prior map requires at least five valid points: "+path.string());
  return map;
}
void writePointMap(const std::filesystem::path& path, const core::PointCloudMap& map) {
  if (!map.complete || map.header.frame != core::Frame::kMap || map.points.size() < 5)
    throw std::invalid_argument("refusing to save incomplete/empty map");
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
  std::string name = path.string() + ".tmp.XXXXXX";
  const int fd = ::mkstemp(name.data());
  if (fd < 0) throw std::runtime_error("cannot create map temporary file");
  ::close(fd);
  const std::filesystem::path temp(name);
  std::ofstream file(temp, std::ios::trunc);
  try {
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file << std::setprecision(9);
    for (const auto& p : map.points) {
      if (!p.position.allFinite() || p.position.cwiseAbs().maxCoeff() > 1e6F || !std::isfinite(p.intensity))
        throw std::invalid_argument("invalid map output point");
      file << p.position.x() << ' ' << p.position.y() << ' ' << p.position.z() << ' ' << p.intensity << '\n';
    }
    file.close();
    std::filesystem::rename(temp, path);
  } catch (...) {
    file.exceptions(std::ios::goodbit);
    file.close();
    std::error_code ignored;
    std::filesystem::remove(temp, ignored);
    throw;
  }
}
} // namespace pure::navigation
