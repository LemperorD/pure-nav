#include "pure_nav/slam.hpp"
#include <fstream>
#include <iostream>
#include <sstream>

// One scan per file: scan start_ns end_ns sequence session; imu t ax ay az gx gy gz;
// point x y z intensity offset_ns. IMU history must cover the scan and previous end.
pure::core::LocalizationInput readScan(const std::string& path) {
  using namespace pure::core;
  std::ifstream file(path);
  if (!file) throw std::runtime_error("cannot open scan: "+path);
  LocalizationInput input; std::string line; bool header=false;
  while (std::getline(file,line)) {
    if (line.empty() || line[0]=='#') continue;
    std::istringstream row(line); std::string type; row>>type;
    if (type=="scan" && !header) {
      row>>input.scan.header.stamp_ns>>input.scan.end_ns>>input.scan.header.sequence>>input.scan.header.session;
      input.scan.header.frame=Frame::kLidar; input.scan.complete=true; header=true;
    } else if (type=="imu") {
      ImuSample m; m.header.frame=Frame::kBase;
      row>>m.header.stamp_ns>>m.acceleration.x()>>m.acceleration.y()>>m.acceleration.z()
         >>m.angular_velocity.x()>>m.angular_velocity.y()>>m.angular_velocity.z(); input.imu.push_back(m);
    } else if (type=="point") {
      LidarPoint p; row>>p.position.x()>>p.position.y()>>p.position.z()>>p.intensity>>p.offset_ns;
      input.scan.points.push_back(p);
    } else throw std::runtime_error("unknown or repeated record: "+type);
    if (!row) throw std::runtime_error("invalid record: "+line);
    std::string trailing; if (row>>trailing) throw std::runtime_error("extra fields: "+line);
  }
  if (!header) throw std::runtime_error("missing scan record");
  return input;
}
int main(int argc, char** argv) {
  try {
    if (argc<2 || std::string_view(argv[1])=="--help") {
      std::cout<<"Usage: pure_nav_slam_cli superlio|pointlio|fasterlio [scan.txt ...]\n"
                  "Without scan files, creates and initializes the product through INavigationFactory.\n"; return 0;
    }
    auto factory=pure::slam::makeFactory(argv[1]);
    auto product=factory->createTypedProduct();
    auto* slam=dynamic_cast<pure::core::ISlam*>(product.get());
    if (!slam) throw std::runtime_error("factory did not create an ISlam product");
    slam->init();
    std::cout<<"initialized "<<argv[1]<<" frequency="<<slam->getFreq()<<" Hz (event driven)\n";
    for (int i=2;i<argc;++i) {
      auto input=readScan(argv[i]); auto state=slam->localize(input); auto map=slam->map(input);
      std::cout<<state.header.stamp_ns<<" state="<<static_cast<int>(state.state)
               <<" position="<<state.pose.position.transpose()<<" map_points="<<map.points.size()<<'\n';
    }
  } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
