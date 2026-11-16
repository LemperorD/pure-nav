#include "filter.hpp"
#include "use-ikfom.hpp"
namespace pure::slam::fasterlio {
using detail::Filter;
using detail::Observe;
namespace {
class FasterFilter final : public Filter {
  esekfom::esekf<faster_lio::state_ikfom,12,faster_lio::input_ikfom> filter_;
  Eigen::Matrix<double,12,12> noise_;
  Observe observe_;
  double variance_{};
  bool matched_{};
public:
  static core::Pose3D toPose(const faster_lio::state_ikfom& s) {
    return {s.pos,core::Quaterniond(s.rot.toRotationMatrix())};
  }
  void reset(const Config& c, const core::ImuSample&) override {
    filter_=decltype(filter_)();
    faster_lio::state_ikfom s;
    s.pos=c.initial_pose.position;
    s.rot=faster_lio::SO3(c.initial_pose.orientation);
    // Configure this state instance's S2 radius as well as its direction.
    s.grav.length=c.gravity_mps2;
    s.grav.vec=core::Vec3d(0,0,-c.gravity_mps2);
    filter_.change_x(s);
    decltype(filter_)::cov initial=decltype(filter_)::cov::Identity()*c.initial_covariance;
    filter_.change_P(initial);
    noise_.setZero();
    noise_.block<3,3>(0,0).diagonal().setConstant(c.gyro_variance);
    noise_.block<3,3>(3,3).diagonal().setConstant(c.acceleration_variance);
    noise_.block<3,3>(6,6).diagonal().setConstant(c.gyro_bias_variance);
    noise_.block<3,3>(9,9).diagonal().setConstant(c.acceleration_bias_variance);
    variance_=c.measurement_variance;
    double eps[23]; std::fill_n(eps,23,c.convergence_epsilon);
    filter_.init_dyn_share(faster_lio::get_f,faster_lio::df_dx,faster_lio::df_dw,
      [this](faster_lio::state_ikfom& x, esekfom::dyn_share_datastruct<double>& d) {
        auto o=observe_(toPose(x)); d.valid=o.h.rows()>0;
        matched_=d.valid;
        if (!d.valid) return;
        d.h_x=Eigen::MatrixXd::Zero(o.h.rows(),12);
        d.h_x.leftCols(6)=o.h; d.h=o.residual;
      },c.iterations,eps);
  }
  void predict(const core::ImuSample& m, double dt) override {
    faster_lio::input_ikfom u; u.acc=m.acceleration; u.gyro=m.angular_velocity;
    filter_.predict(dt,noise_,u);
  }
  bool update(const Observe& obs) override {
    observe_=obs; matched_=false; double solve=0;
    filter_.update_iterated_dyn_share_modified(variance_,solve); return matched_;
  }
  core::Pose3D pose() const override { return toPose(filter_.get_x()); }
  core::Vec3d velocity() const override { return filter_.get_x().vel; }
};
}
std::unique_ptr<Filter> makeFilter() { return std::make_unique<FasterFilter>(); }
}
