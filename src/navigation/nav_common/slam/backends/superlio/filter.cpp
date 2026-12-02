#include "filter.hpp"
#include "lio/ESKF.h"
namespace pure::slam::superlio {
using detail::Filter;
using detail::Observe;
namespace {
class SuperFilter final : public Filter {
  std::unique_ptr<LI2Sup::ESKF> filter_;
  double variance_{};
  double time_{};
public:
  void reset(const Config& c, const core::ImuSample& first) override {
    LI2Sup::ESKF::Options o; o.num_iterations_=c.iterations; o.quit_eps_=c.convergence_epsilon;
    o.gyro_var_=c.gyro_variance; o.acce_var_=c.acceleration_variance;
    o.bias_gyro_var_=c.gyro_bias_variance; o.bias_acce_var_=c.acceleration_bias_variance;
    filter_=std::make_unique<LI2Sup::ESKF>(o);
    filter_->SetInitialConditions(o,BASIC::V3::Zero(),BASIC::V3::Zero(),1,
                                BASIC::V3(0,0,-c.gravity_mps2));
    filter_->SetCov(LI2Sup::ESKF::COV::Identity()*c.initial_covariance);
    time_=first.header.stamp_ns*1e-9;
    filter_->SetX(LI2Sup::SysState(time_,BASIC::SO3(c.initial_pose.orientation.toRotationMatrix().cast<float>()),
                                 c.initial_pose.position.cast<float>()));
    filter_->SetLastObsTime(time_);
    filter_->SetObsTime(time_);
    LI2Sup::IMUData m; m.secs=time_; m.acc=first.acceleration.cast<float>();
    m.gyr=first.angular_velocity.cast<float>(); filter_->Predict(m);
    variance_=c.measurement_variance;
  }
  void predict(const core::ImuSample& sample, double dt) override {
    time_+=dt;
    LI2Sup::IMUData m; m.secs=time_; m.acc=sample.acceleration.cast<float>();
    m.gyr=sample.angular_velocity.cast<float>(); filter_->SetObsTime(time_); filter_->Predict(m);
  }
  bool update(const Observe& obs) override {
    bool matched=false;
    filter_->UpdateObserve([&](const LI2Sup::ESKF::KFState& s, BASIC::M6& a, BASIC::V6& b) {
      core::Pose3D p{s.pose.t().cast<double>(),core::Quaterniond(s.pose.R().cast<double>())};
      auto v=obs(p); matched=v.h.rows()>0; a.setZero(); b.setZero();
      if (!matched) return;
      Eigen::MatrixXd h(v.h.rows(),6); h.leftCols(3)=v.h.rightCols(3); h.rightCols(3)=v.h.leftCols(3);
      a=(h.transpose()*h/variance_).cast<float>();
      b=(h.transpose()*v.residual/variance_).cast<float>();
    });
    return matched;
  }
  core::Pose3D pose() const override {
    auto s=filter_->GetNavState();
    return {s.p.cast<double>(),core::Quaterniond(s.R.R().cast<double>())};
  }
  core::Vec3d velocity() const override { return filter_->GetNavState().v.cast<double>(); }
};
}
std::unique_ptr<Filter> makeFilter() { return std::make_unique<SuperFilter>(); }
}
