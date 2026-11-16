#include "pure_nav/slam.hpp"
#include <iostream>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <chrono>
using namespace pure;
void check(bool ok,const char* message) { if (!ok) throw std::runtime_error(message); }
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
ConfigurationFiles& configurationFiles() { static ConfigurationFiles files; return files; }
std::unique_ptr<core::INavigationFactory> factory(const std::string& name,
                                                 core::Vec3d initial=core::Vec3d::Zero()) {
  auto& files=configurationFiles(); auto node=YAML::Clone(files.base); node["algorithm"]=name;
  for (int i=0;i<3;++i) node["frames"]["initial_pose"]["position_m"][i]=initial[i];
  return slam::makeFactory(files.save(node));
}
core::LocalizationInput scan(std::int64_t begin,std::uint64_t sequence) {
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
int main() {
  try {
    for (const auto* name:{"superlio","pointlio","fasterlio"}) {
      auto algorithm_factory=factory(name);
      auto product=algorithm_factory->createTypedProduct(); auto* p=dynamic_cast<core::ISlam*>(product.get());
      check(p && p->module()==core::NavigationModule::kSlam,"factory family");
      auto first=scan(0,1); rejects([&]{p->localize(first);}); p->init();
      auto initial=p->localize(first); check(initial.state==core::LocalizationState::kInitializing,"bootstrap status");
      auto map=p->map(first); auto size=map.points.size(); check(size>0,"mapping output");
      check(p->map(first).points.size()==size,"duplicate scan integrated twice");
      auto changed=first; changed.scan.points[0].position.x()+=.1F; rejects([&]{p->map(changed);});
      auto second=scan(10000000,2); auto state=p->localize(second);
      check(state.state==core::LocalizationState::kTracking,"stationary scan must track");
      check(state.pose.position.norm()<.02,"stationary drift");
      check(state.header.frame==core::Frame::kMap && state.scan_sequence==2,"output identity");
      rejects([&]{p->localize(first);});
      auto invalid=scan(20000000,3); invalid.scan.points[0].offset_ns=20000000; rejects([&]{p->localize(invalid);});
      p->setPriorMap(map); p->setMode(core::ISlam::SlamMode::kLocalization);
      check(p->getMode()==core::ISlam::SlamMode::kLocalization,"mode");
      rejects([&]{p->map(first);}); check(p->localize(first).state==core::LocalizationState::kTracking,"prior localization");
      auto independent=algorithm_factory->createTypedProduct(); independent->init();
      check(dynamic_cast<core::ISlam*>(independent.get())->localize(first).state==core::LocalizationState::kInitializing,"independent instance");
      p->init(); check(p->localize(first).state==core::LocalizationState::kTracking,"init retains prior");
      // A translated scan against a fixed prior must produce an actual pose correction.
      const core::Vec3d shifted(.04,-.03,.02);
      auto correcting=factory(name,shifted)->createTypedProduct();
      auto* correction=dynamic_cast<core::ISlam*>(correcting.get());
      correction->setPriorMap(map); correction->setMode(core::ISlam::SlamMode::kLocalization); correction->init();
      auto corrected=correction->localize(first);
      check(corrected.state==core::LocalizationState::kTracking,"correction tracking");
      check(corrected.pose.position.norm()<shifted.norm(),"filter must correct pose against prior");
      // Per-point scheduling, including unsorted acquisition times, and missing matches.
      auto timed=scan(10000000,2);
      for (std::size_t k=0;k<timed.scan.points.size();++k)
        timed.scan.points[k].offset_ns=static_cast<std::uint32_t>((k%9)*1000000);
      check(correction->localize(timed).state==core::LocalizationState::kTracking,"per-point time tracking");
      auto far=scan(20000000,3);
      for (auto& point:far.scan.points) point.position*=100;
      auto degraded=correction->localize(far);
      check(degraded.state==core::LocalizationState::kDegraded,"no matches must degrade");
      check(degraded.valid_until_ns==far.scan.end_ns,"degraded pose must not be marked valid");
      auto invalid_imu=scan(30000000,4); invalid_imu.imu.back().header.stamp_ns-=1;
      rejects([&]{correction->localize(invalid_imu);});
      auto fresh=factory(name)->createTypedProduct(); fresh->init();
      auto* fresh_slam=dynamic_cast<core::ISlam*>(fresh.get());
      rejects([&]{fresh_slam->setMode(core::ISlam::SlamMode::kLocalization);});
      auto bad_frame=first; bad_frame.scan.header.frame=core::Frame::kBase;
      rejects([&]{fresh_slam->localize(bad_frame);});
      auto unordered=first; unordered.imu[1].header.stamp_ns=0;
      rejects([&]{fresh_slam->localize(unordered);});
      auto moving_product=factory(name)->createTypedProduct(); moving_product->init();
      auto* moving=dynamic_cast<core::ISlam*>(moving_product.get());
      moving->localize(first); const auto before=moving->map(first).points.size();
      auto rotating=scan(10000000,2);
      for (auto& m:rotating.imu) m.angular_velocity.z()=1;
      for (auto& point:rotating.scan.points) point.position*=100;
      auto rotation=moving->localize(rotating);
      const double angle=Eigen::AngleAxisd(rotation.pose.orientation).angle();
      check(angle>.005 && angle<.015,"IMU angular propagation");
      check(moving->map(rotating).points.size()==before,"failed registration must not contaminate map");
      std::cout<<name<<" passed\n";
    }
    rejects([]{factory("invalid");});
    auto& files=configurationFiles(); auto bad=YAML::Clone(files.base); bad["map"]["voxel_size_m"]=0;
    rejects([&]{slam::makeFactory(files.save(bad));});
  } catch (const std::exception& e) { std::cerr<<e.what()<<'\n'; return 1; }
}
