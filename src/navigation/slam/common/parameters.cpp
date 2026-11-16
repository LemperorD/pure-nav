#include "common/parameters.hpp"
#include "common/yaml_reader.hpp"
#include <fstream>
#include <sstream>

namespace pure::slam::detail {
namespace {
std::filesystem::path resolve(const std::filesystem::path& base,const std::string& name) {
  std::filesystem::path path(name);
  return (path.is_absolute()?path:base/path).lexically_normal();
}
core::Pose3D pose(const YAML::Node& node,const std::string& label) {
  keys(node,{"position_m","orientation_xyzw"},label);
  const auto p=node["position_m"],q=node["orientation_xyzw"];
  if (!p.IsSequence() || p.size()!=3 || !q.IsSequence() || q.size()!=4)
    throw std::invalid_argument(label+": expected position_m[3] and orientation_xyzw[4]");
  return {core::Vec3d(p[0].as<double>(),p[1].as<double>(),p[2].as<double>()),
          core::Quaterniond(q[3].as<double>(),q[0].as<double>(),q[1].as<double>(),q[2].as<double>())};
}
bool validPose(const core::Pose3D& p) {
  return p.position.allFinite() && p.orientation.coeffs().allFinite()
      && std::abs(p.orientation.norm()-1)<1e-6;
}
}
void validateParameters(const Config& c) {
  if ((c.mode!=core::ISlam::SlamMode::kMapping && c.mode!=core::ISlam::SlamMode::kLocalization)
      || !validPose(c.initial_pose) || !validPose(c.lidar_in_base))
    throw std::invalid_argument("invalid mode or pose: use finite positions and normalized xyzw quaternions");
  if (!std::isfinite(c.gravity_mps2) || c.gravity_mps2<=0
      || !std::isfinite(c.voxel_size_m) || c.voxel_size_m<0.001
      || !std::isfinite(c.max_match_distance_m) || c.max_match_distance_m<=0
      || !std::isfinite(c.plane_tolerance_m) || c.plane_tolerance_m<=0
      || !std::isfinite(c.measurement_variance) || c.measurement_variance<=0
      || !std::isfinite(c.max_imu_gap_s) || c.max_imu_gap_s<=0
      || !std::isfinite(c.initial_covariance) || c.initial_covariance<=0
      || !std::isfinite(c.convergence_epsilon) || c.convergence_epsilon<=0
      || !std::isfinite(c.plane_eigenvalue_ratio) || c.plane_eigenvalue_ratio<=0 || c.plane_eigenvalue_ratio>=1
      || c.min_matches<6 || c.iterations<1 || c.iterations>100
      || c.max_map_points<c.min_matches || c.validity_ns<=0)
    throw std::invalid_argument("invalid SLAM parameter range (iterations: 1..100, min_matches >=6, voxel_size_m >=0.001)");
  for (double v:{c.gyro_variance,c.acceleration_variance,c.gyro_bias_variance,c.acceleration_bias_variance})
    if (!std::isfinite(v) || v<0) throw std::invalid_argument("noise variances must be finite and nonnegative");
}
FileParameters loadParameters(const std::filesystem::path& path,
    std::optional<core::ISlam::SlamMode> mode_override,
    std::optional<std::filesystem::path> prior_override) {
  try {
    const auto root=YAML::LoadFile(path.string());
    keys(root,{"version","algorithm","mode","prior_map","profiles","frames","imu","map","matching","state"},"SLAM config");
    if (value<int>(root,"version")!=1) throw std::invalid_argument("unsupported SLAM config version");
    FileParameters result; auto& c=result.common;
    result.algorithm=value<std::string>(root,"algorithm");
    if (result.algorithm!="superlio" && result.algorithm!="pointlio" && result.algorithm!="fasterlio")
      throw std::invalid_argument("unknown SLAM algorithm: "+result.algorithm);
    const auto mode=value<std::string>(root,"mode");
    if (mode=="mapping") c.mode=core::ISlam::SlamMode::kMapping;
    else if (mode=="localization") c.mode=core::ISlam::SlamMode::kLocalization;
    else throw std::invalid_argument("mode must be mapping or localization");
    if (mode_override) c.mode=*mode_override;
    const auto base=std::filesystem::absolute(path).parent_path();
    const auto prior=prior_override ? prior_override->string() : value<std::string>(root,"prior_map");
    if (!prior.empty()) {
      c.prior_map_path=resolve(base,prior);
      if (!std::filesystem::is_regular_file(c.prior_map_path))
        throw std::invalid_argument("prior map does not exist: "+c.prior_map_path.string());
    } else if (c.mode==core::ISlam::SlamMode::kLocalization) {
      throw std::invalid_argument("localization mode requires prior_map");
    }
    keys(root["profiles"],{"superlio","pointlio","fasterlio"},"profiles");
    const auto profile_path=resolve(base,value<std::string>(root["profiles"],result.algorithm.c_str()));
    try { result.profile=YAML::LoadFile(profile_path.string()); }
    catch (const std::exception& e) { throw std::invalid_argument("profile "+profile_path.string()+": "+e.what()); }
    const auto frames=root["frames"];
    keys(frames,{"initial_pose","lidar_in_base"},"frames");
    c.initial_pose=pose(frames["initial_pose"],"frames.initial_pose");
    c.lidar_in_base=pose(frames["lidar_in_base"],"frames.lidar_in_base");
    const auto imu=root["imu"];
    keys(imu,{"gravity_mps2","max_gap_s"},"imu");
    c.gravity_mps2=number(imu,"gravity_mps2"); c.max_imu_gap_s=number(imu,"max_gap_s");
    const auto map=root["map"];
    keys(map,{"voxel_size_m","max_points"},"map");
    c.voxel_size_m=number(map,"voxel_size_m"); c.max_map_points=count(map,"max_points");
    const auto matching=root["matching"];
    keys(matching,{"max_distance_m","plane_tolerance_m","plane_eigenvalue_ratio","min_matches"},"matching");
    c.max_match_distance_m=number(matching,"max_distance_m");
    c.plane_tolerance_m=number(matching,"plane_tolerance_m");
    c.plane_eigenvalue_ratio=number(matching,"plane_eigenvalue_ratio");
    c.min_matches=count(matching,"min_matches");
    keys(root["state"],{"validity_ms"},"state");
    const auto validity=number(root["state"],"validity_ms");
    if (validity>60000) throw std::invalid_argument("state.validity_ms must not exceed 60000");
    c.validity_ns=static_cast<core::Timestamp>(validity*1000000);
    validateParameters(c);
    return result;
  } catch (const std::exception& e) {
    throw std::invalid_argument("SLAM config "+path.string()+": "+e.what());
  }
}
core::PointCloudMap loadPriorMap(const std::filesystem::path& path) {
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
}
