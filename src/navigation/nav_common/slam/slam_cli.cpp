#include <fstream>
#include <iostream>
#include <sstream>

#include "pure_nav/slam.hpp"

// One scan per file: scan start_ns end_ns sequence session; imu t ax ay az gx
// gy gz; point x y z intensity offset_ns. IMU history must cover the scan and
// previous end.
pure::core::LocalizationInput readScan(const std::string& path) {
  using namespace pure::core;
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open scan: " + path);
  }
  LocalizationInput input;
  std::string line;
  bool header = false;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream row(line);
    std::string type;
    row >> type;
    if (type == "scan" && !header) {
      row >> input.scan.header.stamp_ns >> input.scan.end_ns
          >> input.scan.header.sequence >> input.scan.header.session;
      input.scan.header.frame = Frame::kLidar;
      input.scan.complete = true;
      header = true;
    } else if (type == "imu") {
      ImuSample m;
      m.header.frame = Frame::kBase;
      row >> m.header.stamp_ns >> m.acceleration.x() >> m.acceleration.y()
          >> m.acceleration.z() >> m.angular_velocity.x()
          >> m.angular_velocity.y() >> m.angular_velocity.z();
      input.imu.push_back(m);
    } else if (type == "point") {
      LidarPoint p;
      row >> p.position.x() >> p.position.y() >> p.position.z() >> p.intensity
          >> p.offset_ns;
      input.scan.points.push_back(p);
    } else {
      throw std::runtime_error("unknown or repeated record: " + type);
    }
    if (!row) {
      throw std::runtime_error("invalid record: " + line);
    }
    std::string trailing;
    if (row >> trailing) {
      throw std::runtime_error("extra fields: " + line);
    }
  }
  if (!header) {
    throw std::runtime_error("missing scan record");
  }
  return input;
}
int main(int argc, char** argv) {
  try {
    std::filesystem::path config;
    std::string algorithm = "superlio";
    std::vector<std::string> scans;
    for (int i = 1; i < argc; ++i) {
      const std::string_view argument(argv[i]);
      if (argument == "--help") {
        std::cout << "Usage: pure_nav_slam_cli [--algorithm "
                     "superlio|pointlio|fasterlio] [--config module.yaml] "
                     "[scan.txt ...]\n"
                     "Algorithm and tuning parameters come exclusively from "
                     "the config files.\n";
        return 0;
      }
      if (argument == "--algorithm") {
        if (++i == argc) {
          throw std::invalid_argument("--algorithm requires a name");
        }
        algorithm = argv[i];
      } else if (argument == "--config") {
        if (++i == argc) {
          throw std::invalid_argument("--config requires a file path");
        }
        config = argv[i];
      } else if (argument.size() > 0 && argument[0] == '-') {
        throw std::invalid_argument("unknown option: " + std::string(argument));
      } else {
        scans.emplace_back(argv[i]);
      }
    }
    if (config.empty()) {
      config = pure::slam::defaultConfigPath(algorithm);
    }
    auto factory = pure::slam::makeFactory(config);
    auto product = factory->createTypedProduct();
    auto* slam = dynamic_cast<pure::core::ISlam*>(product.get());
    if (!slam) {
      throw std::runtime_error("factory did not create an ISlam product");
    }
    slam->init();
    std::cout << "initialized SLAM config=" << config
              << " frequency=" << slam->getFreq() << " Hz (event driven)\n";
    for (const auto& path : scans) {
      auto input = readScan(path);
      auto state = slam->localize(input);
      const auto map_points = slam->getMode()
                                   == pure::core::ISlam::SlamMode::kMapping
                                ? slam->map(input).points.size()
                                : 0;
      std::cout << state.header.stamp_ns
                << " state=" << static_cast<int>(state.state)
                << " position=" << state.pose.position.transpose()
                << " map_points=" << map_points << '\n';
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
