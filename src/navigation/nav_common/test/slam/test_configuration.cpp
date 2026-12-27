#include "test_helpers.hpp"
#include <functional>
#include <limits>

namespace {
void rejectsWith(const std::function<void()>& operation,const std::string& message) {
  try { operation(); }
  catch (const std::exception& e) {
    check(std::string(e.what()).find(message)!=std::string::npos,e.what()); return;
  }
  throw std::runtime_error("expected configuration error: "+message);
}
YAML::Node document(const char* algorithm="superlio") {
  auto node = YAML::LoadFile(slam::defaultConfigPath(algorithm).string());
  // Synthetic scans/prior below use coincident lidar and IMU origins.
  // Deployment defaults may contain a real sensor's lever arm.
  node["frames"]["lidar_in_base"]["position_m"] = std::vector<double>{0, 0, 0};
  return node;
}
std::unique_ptr<core::ISlam> create(const YAML::Node& node) {
  auto product=slam::makeFactory(configurationFiles().save(node))->createTypedProduct();
  auto* typed=dynamic_cast<core::ISlam*>(product.get()); check(typed,"SLAM factory product");
  product.release(); std::unique_ptr<core::ISlam> result(typed); result->init(); return result;
}
void invalid(const std::function<void(YAML::Node&)>& change,const std::string& expected) {
  auto node=document(); change(node);
  rejectsWith([&]{slam::makeFactory(configurationFiles().save(node));},expected);
}
YAML::Node withProfile(const char* name,const std::function<void(YAML::Node&)>& change) {
  auto node=document(name);
  change(node);
  return node;
}
core::PointCloudMap priorMap() {
  auto slam=create(document()); auto input=scan(0,1); return slam->map(input);
}
void invalidConfigurations() {
  invalid([](auto& n){n["algorithm"]="typo";},"unknown SLAM algorithm");
  invalid([](auto& n){n["mode"]="typo";},"mode must be");
  invalid([](auto& n){n["version"]=99;},"unsupported SLAM config version");
  invalid([](auto& n){n["matching"]["min_matchs"]=6;},"unknown key min_matchs");
  invalid([](auto& n){n["map"].remove("voxel_size_m");},"missing scalar: voxel_size_m");
  invalid([](auto& n){n["map"]["voxel_size_m"]=0;},"voxel_size_m must be");
  invalid([](auto& n){n["map"]["max_points"]=-1;},"max_points must be a positive integer");
  invalid([](auto& n){n["matching"]["min_matches"]=5;},"invalid SLAM parameter range");
  invalid([](auto& n){n["matching"]["plane_eigenvalue_ratio"]=1.0;},"invalid SLAM parameter range");
  invalid([](auto& n){n["imu"]["gravity_mps2"]=std::numeric_limits<double>::quiet_NaN();},"gravity_mps2 must be finite");
  invalid([](auto& n){n["frames"]["initial_pose"]["orientation_xyzw"][3]=2;},"normalized xyzw");
  invalid([](auto& n){n["frames"]["lidar_in_base"]["position_m"].push_back(0);},"position_m[3]");
  invalid([](auto& n){n["state"]["validity_ms"]=60001;},"must not exceed 60000");
  invalid([](auto& n){n["mode"]="localization";},"requires prior_map");
  invalid([](auto& n){n["prior_map"]="does-not-exist.xyz";},"prior map does not exist");
  invalid([](auto& n){n["profiles"]["superlio"]="does-not-exist.yaml";},"unknown key profiles");
  auto& files=configurationFiles(); const auto duplicate=files.save(document());
  { std::ofstream file(duplicate,std::ios::app); file<<"\nalgorithm: pointlio\n"; }
  rejectsWith([&]{slam::makeFactory(duplicate);},"duplicate key algorithm");
  const auto broken=files.directory/"broken.yaml";
  {std::ofstream file(broken);file<<"algorithm: [";}
  rejectsWith([&]{slam::makeFactory(broken);},"SLAM config");
  for (const auto* name:{"superlio","pointlio","fasterlio","fastlio2"}) {
    auto node=withProfile(name,[](auto& p){p["noise"]["gyro_variance"]=-1;});
    rejectsWith([&]{slam::makeFactory(files.save(node));},"gyro_variance must be");
    node=withProfile(name,[](auto& p){p["solver"]["measurement_variance"]=0;});
    rejectsWith([&]{slam::makeFactory(files.save(node));},"measurement_variance must be");
    node=withProfile(name,[](auto& p){p["algorithm"]="other";});
    rejectsWith([&]{slam::makeFactory(files.save(node));},"unknown SLAM algorithm");
    node=withProfile(name,[](auto& p){p["solver"]["not_a_parameter"]=1;});
    rejectsWith([&]{slam::makeFactory(files.save(node));},"unknown key not_a_parameter");
  }
  auto no_iteration=withProfile("pointlio",[](auto& p){p["solver"]["iterations"]=3;});
  rejectsWith([&]{slam::makeFactory(files.save(no_iteration));},"unknown key iterations");
}
void effectiveParameters() {
  const auto map=priorMap();
  for (const auto* name:{"superlio","pointlio","fasterlio","fastlio2"}) {
    auto config=document(name); config["frames"]["initial_pose"]["position_m"][0]=.04;
    auto configured=create(config);
    check(std::abs(configured->localize(scan(0,1)).pose.position.x()-.04)<1e-6,"initial pose configuration");
    config=document(name); config["state"]["validity_ms"]=37;
    auto tracking=create(config); tracking->setPriorMap(map);
    const auto output=tracking->localize(scan(0,1));
    check(output.valid_until_ns==output.header.stamp_ns+37000000,"configured state validity");
    config=document(name); config["map"]["voxel_size_m"]=.4;
    auto coarse=create(config); check(coarse->map(scan(0,1)).points.size()<map.points.size(),"configured voxel resolution");
    auto solve=[&](double variance) {
      auto node=withProfile(name,[&](auto& p){p["solver"]["measurement_variance"]=variance;});
      node["frames"]["initial_pose"]["position_m"][0]=.04;
      auto estimator=create(node); estimator->setPriorMap(map);
      return estimator->localize(scan(0,1)).pose.position.norm();
    };
    check(solve(.0001)<solve(10),"measurement variance must change filter correction");
    config=document(name); config["imu"]["gravity_mps2"]=9.0;
    auto gravity=create(config); gravity->localize(scan(0,1));
    auto far=scan(10000000,2); for (auto& p:far.scan.points) p.position*=100;
    check(gravity->localize(far).linear_velocity.z()>.005,"configured gravity magnitude");
  }
}
void pathsSnapshotsAndPrior() {
  check(slam::defaultConfigPath("pointlio").parent_path().filename()=="slam"
        && slam::defaultConfigPath("pointlio").filename()=="pointlio.yaml",
        "Point-LIO parameters must come from centralized config/slam");
  auto& files=configurationFiles(); auto node=document();
  const auto nested=files.directory/"nested"; std::filesystem::create_directories(nested);
  auto configured_path=files.save(node);
  const auto original_cwd=std::filesystem::current_path();
  struct RestoreCwd { std::filesystem::path path; ~RestoreCwd(){std::filesystem::current_path(path);} } restore{original_cwd};
  std::filesystem::current_path(nested);
  auto saved_factory=slam::makeFactory(configured_path);
  check(slam::makeFactory()->createTypedProduct()!=nullptr,"default config independent of cwd");
  for (const auto* algorithm : {"superlio", "pointlio", "fasterlio", "fastlio2"})
    check(slam::makeFactoryFor(algorithm)->createTypedProduct()!=nullptr,"module config independent of cwd");
  // Editing a tuning file later does not mutate the captured factory snapshot.
  {std::ofstream file(configured_path);file<<"invalid: true\n";}
  auto product=saved_factory->createTypedProduct(); product->init();
  rejectsWith([&]{slam::makeFactory(configured_path);},"unknown key invalid");
  const auto prior=priorMap(); const auto xyz=files.directory/"prior.xyz";
  {
    std::ofstream file(xyz); file<<"# map coordinates in meters\n\n";
    for (const auto& p:prior.points) file<<p.position.transpose()<<'\n';
  }
  for (const auto* name:{"superlio","pointlio","fasterlio","fastlio2"}) {
    auto localized=document(name); localized["mode"]="localization"; localized["prior_map"]="prior.xyz";
    auto estimator=create(localized);
    check(estimator->getMode()==core::ISlam::SlamMode::kLocalization,"configured localization mode");
    check(estimator->localize(scan(0,1)).state==core::LocalizationState::kTracking,"configured prior map loaded");
    rejects([&]{estimator->map(scan(0,1));});
  }
  {std::ofstream file(xyz);file<<"0 0 0 extra invalid\n";}
  node=document();node["prior_map"]=xyz.string();
  rejectsWith([&]{create(node);},"invalid prior map point");
}
}
int main() {
  try { invalidConfigurations(); effectiveParameters(); pathsSnapshotsAndPrior(); }
  catch (const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
  std::cout<<"SLAM configuration behavior passed\n";
}
