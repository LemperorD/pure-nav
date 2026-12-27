#include "filter.hpp"

#include <array>

#include "use-ikfom.hpp"

namespace pure::slam::fastlio2 {
  namespace {
    using detail::Filter;
    using detail::Observe;
    using IkfomFilter = ikfom::IteratedEkf<state_ikfom, 12, input_ikfom>;

    class FastLio2Filter final : public Filter {
    public:
      static core::Pose3D toPose(const state_ikfom& state) {
        return {state.pos, core::Quaterniond(state.rot.toRotationMatrix())};
      }

      void reset(const Config& config, const core::ImuSample&) override {
        filter_ = IkfomFilter();

        state_ikfom state;
        state.pos = config.initial_pose.position;
        state.rot = SO3(config.initial_pose.orientation);
        // 同步配置 S2 重力球面半径与方向，确保后续流形扰动保持配置重力模长。
        state.grav.length = config.gravity_mps2;
        state.grav.vec = core::Vec3d(0.0, 0.0, -config.gravity_mps2);
        filter_.change_x(state);

        IkfomFilter::cov initial = IkfomFilter::cov::Identity()
                                 * config.initial_covariance;
        filter_.change_P(initial);

        noise_.setZero();
        noise_.block<3, 3>(0, 0).diagonal().setConstant(config.gyro_variance);
        noise_.block<3, 3>(3, 3).diagonal().setConstant(
            config.acceleration_variance);
        noise_.block<3, 3>(6, 6).diagonal().setConstant(
            config.gyro_bias_variance);
        noise_.block<3, 3>(9, 9).diagonal().setConstant(
            config.acceleration_bias_variance);
        variance_ = config.measurement_variance;

        std::array<double, state_ikfom::DOF> eps{};
        eps.fill(config.convergence_epsilon);
        filter_.init_dyn_share(get_f, df_dx, df_dw,
                               &FastLio2Filter::observeCallback,
                               config.iterations, eps.data());
      }

      void predict(const core::ImuSample& sample, double dt) override {
        input_ikfom input;
        input.acc = sample.acceleration;
        input.gyro = sample.angular_velocity;
        filter_.predict(dt, noise_, input);
      }

      bool update(const Observe& observe) override {
        // IKFoM
        // 动态观测接口只接受普通函数指针，在同步更新期间绑定当前线程实例。
        struct ActiveGuard {
          FastLio2Filter* previous;
          ~ActiveGuard() {
            active_ = previous;
          }
        } guard{active_};

        observe_ = &observe;
        matched_ = false;
        active_ = this;

        const auto predicted = filter_.get_x();
        const auto prior = filter_.get_P();
        double solve_time = 0.0;
        filter_.update_iterated_dyn_share_modified(variance_, solve_time);
        observe_ = nullptr;

        if (!matched_) {
          // 某轮迭代丢失全部有效匹配时恢复先验，避免残留部分修正。
          auto x = predicted;
          auto p = prior;
          filter_.change_x(x);
          filter_.change_P(p);
        }
        return matched_;
      }

      core::Pose3D pose() const override {
        return toPose(filter_.get_x());
      }

      core::Vec3d velocity() const override {
        return filter_.get_x().vel;
      }

    private:
      static void observeCallback(state_ikfom& state,
                                  ikfom::DynamicShareData<double>& data) {
        auto& self = *active_;
        const auto observation = (*self.observe_)(toPose(state));
        data.valid = observation.h.rows() > 0;
        self.matched_ = data.valid;
        if (!data.valid) {
          return;
        }
        // 外参固定由公共 LioSlam 层在观测前施加，此处仅填充前 6 列位姿雅可比。
        data.h_x = Eigen::MatrixXd::Zero(observation.h.rows(), 12);
        data.h_x.leftCols(6) = observation.h;
        data.h = observation.residual;
      }

      static thread_local FastLio2Filter* active_;
      IkfomFilter filter_;
      Eigen::Matrix<double, 12, 12> noise_{
          Eigen::Matrix<double, 12, 12>::Zero()};
      const Observe* observe_{nullptr};
      double variance_{0.01};
      bool matched_{false};
    };

    thread_local FastLio2Filter* FastLio2Filter::active_ = nullptr;
  }  // namespace

  std::unique_ptr<Filter> makeFilter() {
    return std::make_unique<FastLio2Filter>();
  }
}  // namespace pure::slam::fastlio2
