// Input-state equations from Point-LIO/src/Estimator.cpp; see Point-LIO/LICENSE.
#include "filter.hpp"
#include "state_types.h"
namespace pure::slam::pointlio {
using detail::Filter;
using detail::Observe;
namespace {
Eigen::Matrix<double, 24, 1> get_f_input(state_input &s, const input_ikfom &in)
{
	Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
	vect3 omega;
	in.gyro.boxminus(omega, s.bg);
	vect3 a_inertial = s.rot * (in.acc-s.ba); // .normalized()
	for(int i = 0; i < 3; i++ ){
		res(i) = s.vel[i];
		res(i + 3) = omega[i]; 
		res(i + 12) = a_inertial[i] + s.gravity[i]; 
	}
	return res;
}

Eigen::Matrix<double, 24, 24> df_dx_input(state_input &s, const input_ikfom &in)
{
	Eigen::Matrix<double, 24, 24> cov = Eigen::Matrix<double, 24, 24>::Zero();
	cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
	vect3 acc_;
	in.acc.boxminus(acc_, s.ba);
	vect3 omega;
	in.gyro.boxminus(omega, s.bg);
	cov.template block<3, 3>(12, 3) = -s.rot*MTK::hat(acc_); // .normalized().toRotationMatrix()
	cov.template block<3, 3>(12, 18) = -s.rot; //.normalized().toRotationMatrix();
	// Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
	// Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
	// s.S2_Mx(grav_matrix, vec, 21);
	cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity(); // grav_matrix; 
	cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity(); 
	return cov;
}


class PointFilter final : public Filter {
  esekfom::esekf<state_input, 24, input_ikfom> filter_;
  Eigen::Matrix<double,24,24> noise_;
  Observe observe_;
  double variance_{};
public:
  void reset(const Config& c, const core::ImuSample&) override {
    filter_ = decltype(filter_)();
    state_input s;
    s.pos = c.initial_pose.position;
    s.rot = SO3(c.initial_pose.orientation.toRotationMatrix());
    s.gravity = core::Vec3d(0,0,-c.gravity_mps2);
    filter_.change_x(s);
    auto covariance=decltype(filter_)::cov::Identity().eval()*c.initial_covariance;
    decltype(filter_)::cov initial=covariance; filter_.change_P(initial);
    noise_.setZero();
    noise_.block<3,3>(3,3).diagonal().setConstant(c.gyro_variance);
    noise_.block<3,3>(12,12).diagonal().setConstant(c.acceleration_variance);
    noise_.block<3,3>(15,15).diagonal().setConstant(c.gyro_bias_variance);
    noise_.block<3,3>(18,18).diagonal().setConstant(c.acceleration_bias_variance);
    variance_ = c.measurement_variance;
    filter_.init_dyn_share_modified_2h(get_f_input, df_dx_input,
      [this](state_input& x, Eigen::Matrix3d, Eigen::Matrix3d, esekfom::dyn_share_modified<double>& d) {
        auto o = observe_(toPose(x));
        d.valid = o.h.rows() > 0;
        if (!d.valid) return;
        d.h_x = Eigen::MatrixXd::Zero(o.h.rows(),12);
        d.h_x.leftCols(6) = o.h;
        d.z = o.residual;
        // Native observation uses >=24 rows: upstream information-form branch uses precision.
        d.M_Noise = o.h.rows() >= 24 ? 1.0/variance_ : variance_;
      });
  }
  static core::Pose3D toPose(const state_input& s) {
    return {s.pos, core::Quaterniond(Eigen::Matrix3d(s.rot))};
  }
  void predict(const core::ImuSample& m, double dt) override {
    input_ikfom u; u.acc=m.acceleration; u.gyro=m.angular_velocity;
    filter_.predict(dt, noise_, u, true, true);
  }
  bool update(const Observe& obs) override {
    observe_=obs;
    return filter_.update_iterated_dyn_share_modified();
  }
  core::Pose3D pose() const override { return toPose(filter_.get_x()); }
  core::Vec3d velocity() const override { return filter_.get_x().vel; }
};
}
std::unique_ptr<Filter> makeFilter() { return std::make_unique<PointFilter>(); }
}
