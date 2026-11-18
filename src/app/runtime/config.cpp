#include "config/yaml.hpp"
#include "pure_nav/runtime.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unistd.h>

namespace pure::app {
NavigationConfig loadNavigationConfig(const std::filesystem::path& path) {
  const auto root = pure::common::config::load(path);
  if (!root.IsMap()) throw std::invalid_argument("navigation config must be a mapping");
  for (const auto& entry : root) {
    const auto key = entry.first.as<std::string>();
    if (key != "version" && key != "mode" && key != "motion" && key != "slam_config"
        && key != "prior_map" && key != "output_map" && key != "scans" && key != "backend")
      throw std::invalid_argument("unknown navigation option: " + key);
  }
  if (root["version"].as<int>() != 1) throw std::invalid_argument("unsupported navigation version");
  NavigationConfig c;
  const auto mode = root["mode"].as<std::string>();
  const auto motion = root["motion"].as<std::string>();
  if (mode != "mapping" && mode != "navigation") throw std::invalid_argument("invalid navigation mode");
  if (motion != "remote" && motion != "autonomous") throw std::invalid_argument("invalid motion mode");
  c.mapping = mode == "mapping";
  c.autonomous = motion == "autonomous";
  if (!c.mapping && !c.autonomous) throw std::invalid_argument("navigation requires autonomous motion");
  const auto base = std::filesystem::absolute(path).parent_path();
  auto resolve = [&](const std::string& name) -> std::filesystem::path {
    if (name.empty()) return {};
    return (base / name).lexically_normal();
  };
  c.backend = resolve(root["backend"].as<std::string>(""));
  c.slam_config = resolve(root["slam_config"].as<std::string>());
  c.prior_map = resolve(root["prior_map"].as<std::string>(""));
  c.output_map = resolve(root["output_map"].as<std::string>(""));
  if (c.slam_config.empty()) throw std::invalid_argument("slam_config required");
  if (c.autonomous && c.prior_map.empty()) throw std::invalid_argument("autonomous operation requires prior_map");
  if (c.mapping && c.output_map.empty()) throw std::invalid_argument("mapping requires output_map");
  if (!c.mapping && !c.output_map.empty()) throw std::invalid_argument("navigation does not write output_map");
  if (!c.prior_map.empty() && !c.output_map.empty()
      && (c.prior_map == c.output_map || (std::filesystem::exists(c.output_map)
          && std::filesystem::equivalent(c.prior_map, c.output_map))))
    throw std::invalid_argument("output_map must differ from prior_map");
  if (root["scans"] && !root["scans"].IsSequence()) throw std::invalid_argument("scans must be a sequence");
  if (root["scans"]) for (const auto& scan : root["scans"]) {
    auto file = resolve(scan.as<std::string>());
    if (file.empty()) throw std::invalid_argument("empty scan path");
    c.scans.push_back(std::move(file));
  }
  return c;
}
core::PointCloudMap readMap(const std::filesystem::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open map: " + path.string());
  core::PointCloudMap map;
  map.header.frame = core::Frame::kMap;
  map.complete = true;
  std::string line;
  while (std::getline(file, line)) {
    const auto start = line.find_first_not_of(" \t\r");
    if (start == std::string::npos || line[start] == '#') continue;
    std::istringstream row(line);
    core::LidarPoint p;
    if (!(row >> p.position.x() >> p.position.y() >> p.position.z())) throw std::invalid_argument("invalid map point");
    row >> std::ws;
    if (!row.eof() && !(row >> p.intensity)) throw std::invalid_argument("invalid map intensity");
    std::string extra;
    if ((row >> extra) || !p.position.allFinite() || p.position.cwiseAbs().maxCoeff() > 1e6F
        || !std::isfinite(p.intensity)) throw std::invalid_argument("invalid map point");
    map.points.push_back(p);
  }
  if (!file.eof() || map.points.size() < 5) throw std::invalid_argument("map requires at least five points");
  return map;
}
void writeMap(const std::filesystem::path& path, const core::PointCloudMap& map) {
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
core::LocalizationInput readScan(const std::filesystem::path& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open scan: " + path.string());
  core::LocalizationInput input;
  std::string line;
  bool header = false;
  while (std::getline(file, line)) {
    const auto start = line.find_first_not_of(" \t\r");
    if (start == std::string::npos || line[start] == '#') continue;
    std::istringstream row(line);
    std::string type;
    row >> type;
    if (type == "scan" && !header) {
      row >> input.scan.header.stamp_ns >> input.scan.end_ns >> input.scan.header.sequence >> input.scan.header.session;
      input.scan.header.frame = core::Frame::kLidar;
      input.scan.complete = true;
      header = true;
    } else if (type == "imu") {
      core::ImuSample m;
      m.header.frame = core::Frame::kBase;
      row >> m.header.stamp_ns >> m.acceleration.x() >> m.acceleration.y() >> m.acceleration.z()
          >> m.angular_velocity.x() >> m.angular_velocity.y() >> m.angular_velocity.z();
      input.imu.push_back(m);
    } else if (type == "point") {
      core::LidarPoint p;
      row >> p.position.x() >> p.position.y() >> p.position.z() >> p.intensity >> p.offset_ns;
      input.scan.points.push_back(p);
    } else throw std::invalid_argument("unknown/repeated scan record: " + type);
    std::string extra;
    if (!row || (row >> extra)) throw std::invalid_argument("invalid scan record: " + line);
  }
  if (!file.eof() || !header) throw std::invalid_argument("missing/truncated scan header");
  return input;
}
} // namespace pure::app
