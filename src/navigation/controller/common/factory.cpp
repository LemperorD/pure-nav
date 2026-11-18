#include "pure_nav/controller.hpp"
#include "common/terrain_guard.hpp"
#include "config/yaml.hpp"
#include "pb_omni_pid_pursuit_controller/core/pid.hpp"
#include <optional>

namespace pure::controller {
namespace {
using namespace core;
using namespace navigation::detail;
using PID=pb_omni_pid_pursuit_controller::PID;
struct Config {
  double frequency,lookahead,tolerance;
  double kp,ki,kd,rkp,rki,rkd;
  Timestamp validity,cell_age;
};
class Controller final : public IControl {
 public:
  explicit Controller(Config config) : c_(config) {}
  void init() override { reset(); last_now_.reset(); task_.reset(); initialized_=true; }
  double getFreq() const noexcept override { return c_.frequency; }
  ControlAlgorithm getCtrlAlg() const noexcept override { return ControlAlgorithm::kPid; }
  ChassisCommand control(const ControlInput& in) override {
    if (!initialized_) throw std::logic_error("controller must be initialized");
    ChassisCommand out;
    out.header=in.state.header; out.header.stamp_ns=in.now_ns; out.header.frame=Frame::kBase;
    out.status=DataStatus::kInvalid;
    auto invalid=[&]() { reset(); return out; };
    const auto& route=in.trajectory;
    const auto& g=in.terrain.surface;
    if (!std::isfinite(in.dt_s) || in.dt_s<=0 || in.dt_s>1
        || !snapshotValid(in.state,in.terrain,in.robot,in.now_ns)
        || (last_now_ && in.now_ns<=*last_now_)
        || (route.status!=PlanStatus::kReady && route.status!=PlanStatus::kArrived)
        || !fresh(route.header,route.valid_until_ns,in.now_ns)
        || route.header.frame!=in.state.header.frame || route.terrain_sequence!=g.header.sequence
        || route.terrain_session!=g.header.session || route.waypoints.empty()) return invalid();
    last_now_=in.now_ns;
    if (!task_ || *task_!=route.task_id) { reset(); task_=route.task_id; }
    TerrainGuard guard(g,in.robot,in.now_ns,c_.cell_age);
    double previous_time=-1;
    for (std::size_t i=0;i<route.waypoints.size();++i) {
      const auto& p=route.waypoints[i];
      if (!poseValid(p.pose) || !p.linear_velocity.allFinite() || !std::isfinite(p.yaw_rate_rps)
          || !std::isfinite(p.time_from_start_s) || p.time_from_start_s<0
          || (i && p.time_from_start_s<=previous_time)
          || !guard.point(p.pose.position.x(),p.pose.position.y())) return invalid();
      if (i && !guard.segment(route.waypoints[i-1].pose.position,p.pose.position)) return invalid();
      previous_time=p.time_from_start_s;
    }
    const auto& pose=in.state.pose;
    if (!guard.point(pose.position.x(),pose.position.y())) return invalid();
    out.valid_until_ns=std::min({in.now_ns+c_.validity,in.state.valid_until_ns,
        route.valid_until_ns,g.valid_until_ns});
    if (route.status==PlanStatus::kArrived) { reset(); out.status=DataStatus::kValid; return out; }
    std::size_t nearest=0;
    for (std::size_t i=1;i<route.waypoints.size();++i)
      if ((route.waypoints[i].pose.position-pose.position).squaredNorm()
          <(route.waypoints[nearest].pose.position-pose.position).squaredNorm()) nearest=i;
    std::size_t target=nearest;
    while (target+1<route.waypoints.size()
        && (route.waypoints[target].pose.position-pose.position).head<2>().norm()<c_.lookahead) ++target;
    const auto delta=route.waypoints[target].pose.position-pose.position;
    if (!guard.segment(pose.position,route.waypoints[target].pose.position)) return invalid();
    translation_->setDt(in.dt_s); rotation_->setDt(in.dt_s);
    const double distance=(route.waypoints.back().pose.position-pose.position).head<2>().norm();
    Vec3d world=Vec3d::Zero();
    if (distance>c_.tolerance && delta.head<2>().norm()>1e-9) {
      const double speed=std::min(in.robot.max_speed_mps,
          translation_->calculate(std::min(distance,delta.head<2>().norm()),0));
      world.head<2>()=delta.head<2>().normalized()*speed;
    }
    const double error=std::remainder(yaw(route.waypoints[target].pose)-yaw(pose),2*std::acos(-1.0));
    out.yaw_rate_rps=std::clamp(rotation_->calculate(error,0),-in.robot.max_yaw_rate_rps,in.robot.max_yaw_rate_rps);
    const double heading=yaw(pose);
    out.linear_velocity={std::cos(heading)*world.x()+std::sin(heading)*world.y(),
        -std::sin(heading)*world.x()+std::cos(heading)*world.y(),0};
    // Sweep at least the command lifetime and the measured control interval.
    const double horizon=std::max({in.dt_s,c_.validity*1e-9,.3});
    if (!out.linear_velocity.allFinite() || !std::isfinite(out.yaw_rate_rps)
        || !guard.segment(pose.position,pose.position+world*horizon)) {
      out.linear_velocity.setZero(); out.yaw_rate_rps=0; out.valid_until_ns=0;
      return invalid();
    }
    out.status=DataStatus::kValid;
    return out;
  }
 private:
  void reset() {
    translation_=std::make_unique<PID>(1/c_.frequency,1e6,0,c_.kp,c_.kd,c_.ki);
    rotation_=std::make_unique<PID>(1/c_.frequency,1e6,-1e6,c_.rkp,c_.rkd,c_.rki);
  }
  Config c_;
  bool initialized_{false};
  std::unique_ptr<PID> translation_,rotation_;
  std::optional<Timestamp> last_now_;
  std::optional<std::uint64_t> task_;
};
}
std::filesystem::path defaultConfigPath(const std::string& algorithm) {
  if (algorithm!="omni_pid") throw std::invalid_argument("unknown controller algorithm: " + algorithm);
  return common::config::moduleFile(std::filesystem::path(PURE_NAV_CONTROLLER_ROOT) / algorithm);
}
std::unique_ptr<core::INavigationFactory> makeFactoryFor(const std::string& algorithm) {
  const auto path = defaultConfigPath(algorithm);
  const auto root = common::config::load(path);
  if (common::config::value<std::string>(root, "algorithm") != algorithm)
    throw std::invalid_argument("controller config belongs to another algorithm: " + path.string());
  return makeFactory(path);
}
std::unique_ptr<core::INavigationFactory> makeFactory(const std::filesystem::path& path) {
  using namespace common::config;
  try {
    const auto root=common::config::load(path);
    keys(root,{"version","algorithm","frequency_hz","validity_s","max_cell_age_s","lookahead_m",
        "position_tolerance_m","translation_kp","translation_ki","translation_kd",
        "rotation_kp","rotation_ki","rotation_kd"},"controller");
    if (value<int>(root,"version")!=1 || value<std::string>(root,"algorithm")!="omni_pid")
      throw std::invalid_argument("unsupported controller version or algorithm");
    const double validity=number(root,"validity_s"),age=number(root,"max_cell_age_s");
    if (validity<1e-9 || validity>1 || age<1e-9 || age>3600)
      throw std::invalid_argument("controller duration out of range");
    const Config config{number(root,"frequency_hz"),number(root,"lookahead_m"),number(root,"position_tolerance_m"),
        number(root,"translation_kp",true),number(root,"translation_ki",true),number(root,"translation_kd",true),
        number(root,"rotation_kp",true),number(root,"rotation_ki",true),number(root,"rotation_kd",true),
        static_cast<Timestamp>(validity*1e9),static_cast<Timestamp>(age*1e9)};
    return std::make_unique<NavigationFactory<Controller>>([config] { return std::make_unique<Controller>(config); });
  } catch (const YAML::Exception& e) { throw std::invalid_argument(path.string()+": "+e.what()); }
}
} // namespace pure::controller
