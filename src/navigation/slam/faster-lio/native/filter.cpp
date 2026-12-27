#include "filter.hpp"
#include "faster_lio_state.hpp"

#include <array>

namespace pure::slam::fasterlio {
using detail::Filter;
using detail::Observe;
namespace {
class FasterFilter final : public Filter {
   public:
    static core::Pose3D toPose(const faster_lio::state_ikfom& state) {
        return {state.pos, core::Quaterniond(state.rot.toRotationMatrix())};
    }

    void reset(const Config& config, const core::ImuSample&) override {
        filter_ = decltype(filter_)();

        faster_lio::state_ikfom state;
        state.pos = config.initial_pose.position;
        state.rot = faster_lio::SO3(config.initial_pose.orientation);
        // Configure this state instance's S2 radius as well as its direction.
        state.grav.length = config.gravity_mps2;
        state.grav.vec = core::Vec3d(0, 0, -config.gravity_mps2);
        filter_.change_x(state);

        decltype(filter_)::cov initial = decltype(filter_)::cov::Identity() * config.initial_covariance;
        filter_.change_P(initial);

        noise_.setZero();
        noise_.block<3, 3>(0, 0).diagonal().setConstant(config.gyro_variance);
        noise_.block<3, 3>(3, 3).diagonal().setConstant(config.acceleration_variance);
        noise_.block<3, 3>(6, 6).diagonal().setConstant(config.gyro_bias_variance);
        noise_.block<3, 3>(9, 9).diagonal().setConstant(config.acceleration_bias_variance);
        variance_ = config.measurement_variance;

        std::array<double, 23> eps{};
        eps.fill(config.convergence_epsilon);
        filter_.init_dyn_share(faster_lio::get_f, faster_lio::df_dx, faster_lio::df_dw, &FasterFilter::observeCallback,
                               config.iterations, eps.data());
    }

    void predict(const core::ImuSample& sample, double dt) override {
        faster_lio::input_ikfom input;
        input.acc = sample.acceleration;
        input.gyro = sample.angular_velocity;
        filter_.predict(dt, noise_, input);
    }

    bool update(const Observe& observe) override {
        // IKFoM 的动态观测接口只接受普通函数指针，在同步更新期间绑定当前线程实例。
        struct ActiveGuard {
            FasterFilter* previous;
            ~ActiveGuard() { active_ = previous; }
        } guard{active_};

        observe_ = observe;
        matched_ = false;
        active_ = this;

        double solve_time = 0.0;
        filter_.update_iterated_dyn_share_modified(variance_, solve_time);
        return matched_;
    }

    core::Pose3D pose() const override { return toPose(filter_.get_x()); }
    core::Vec3d velocity() const override { return filter_.get_x().vel; }

   private:
    static void observeCallback(faster_lio::state_ikfom& state, ikfom::DynamicShareData<double>& data) {
        auto& self = *active_;
        auto observation = self.observe_(toPose(state));
        data.valid = observation.h.rows() > 0;
        self.matched_ = data.valid;
        if (!data.valid) {
            return;
        }
        data.h_x = Eigen::MatrixXd::Zero(observation.h.rows(), 12);
        data.h_x.leftCols(6) = observation.h;
        data.h = observation.residual;
    }

    static thread_local FasterFilter* active_;

    ikfom::IteratedEkf<faster_lio::state_ikfom, 12, faster_lio::input_ikfom> filter_;
    Eigen::Matrix<double, 12, 12> noise_{Eigen::Matrix<double, 12, 12>::Zero()};
    Observe observe_;
    double variance_{0.01};
    bool matched_{false};
};

thread_local FasterFilter* FasterFilter::active_ = nullptr;
}  // namespace

std::unique_ptr<Filter> makeFilter() { return std::make_unique<FasterFilter>(); }
}  // namespace pure::slam::fasterlio
