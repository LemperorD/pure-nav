#pragma once
#include "pure_nav/slam.hpp"
#include <iostream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <chrono>

using namespace pure;
inline void check(bool ok,const char* message) { if (!ok) throw std::runtime_error(message); }
template<class F> void rejects(F f) { bool rejected=false; try { f(); } catch (const std::exception&) { rejected=true; } check(rejected,"expected rejection"); }
struct ConfigurationFiles {
  std::filesystem::path directory;
  YAML::Node base;
  unsigned counter{0};
  ConfigurationFiles() {
    directory=std::filesystem::temp_directory_path()/(
        "pure-nav-slam-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(directory);
    const auto source=std::filesystem::path(PURE_NAV_TEST_CONFIG);
    base=YAML::LoadFile(source.string());
    for (const auto* name:{"superlio","pointlio","fasterlio"})
      base["profiles"][name]=(source.parent_path()/base["profiles"][name].as<std::string>()).string();
  }
  ~ConfigurationFiles() { std::error_code error; std::filesystem::remove_all(directory,error); }
  std::filesystem::path save(const YAML::Node& node) {
    const auto path=directory/("config-"+std::to_string(counter++)+".yaml");
    std::ofstream file(path); file<<node; file.close();
    if (!file) throw std::runtime_error("cannot write test configuration");
    return path;
  }
};
inline ConfigurationFiles& configurationFiles() { static ConfigurationFiles files; return files; }
inline std::unique_ptr<core::INavigationFactory> factory(const std::string& name,
                                                 core::Vec3d initial=core::Vec3d::Zero()) {
  auto& files=configurationFiles(); auto node=YAML::Clone(files.base); node["algorithm"]=name;
  for (int i=0;i<3;++i) node["frames"]["initial_pose"]["position_m"][i]=initial[i];
  return slam::makeFactory(files.save(node));
}
inline core::LocalizationInput scan(std::int64_t begin,std::uint64_t sequence) {
  core::LocalizationInput in;
  in.scan.header={begin,sequence,1,core::Frame::kLidar}; in.scan.end_ns=begin+10000000; in.scan.complete=true;
  // Three nonparallel planes, away from the sensor. Full rank scan geometry.
  for (int a=-4;a<=4;++a) for (int b=-4;b<=4;++b) {
    for (int axis=0;axis<3;++axis) {
      core::LidarPoint p; p.position=core::Vec3f(a*.15F,b*.15F,2);
      if (axis==1) p.position=core::Vec3f(2,a*.15F,b*.15F);
      if (axis==2) p.position=core::Vec3f(a*.15F,2,b*.15F);
      p.offset_ns=5000000; in.scan.points.push_back(p);
    }
  }
  for (auto t=begin;t<=in.scan.end_ns;t+=5000000) {
    core::ImuSample m; m.header={t,0,1,core::Frame::kBase}; m.acceleration.z()=9.81; in.imu.push_back(m);
  }
  return in;
}
