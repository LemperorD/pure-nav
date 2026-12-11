#include "mpc.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "acados/utils/types.h"
#include "acados_c/ocp_qp_interface.h"

namespace pure::controller::mpc {
  namespace {
    constexpr int kPoseSize = 3;
    constexpr int kStateSize = 2 * kPoseSize;
    constexpr int kSpeedNormals = 16;
    using State = Eigen::Matrix<double, kStateSize, 1>;
    using StateMatrix = Eigen::Matrix<double, kStateSize, kStateSize>;
    using SpeedBounds = Eigen::Matrix<double, kSpeedNormals, 1>;

    template <class T, auto Free>
    using AcadosPtr = std::unique_ptr<T, decltype(Free)>;
  }  // namespace

  struct Solver::Problem {
    explicit Problem(const Options& options, bool fixed_heading)
        : c(options),
          input_size(fixed_heading ? 2 : 3),
          config(ocp_qp_xcond_solver_config_create({PARTIAL_CONDENSING_HPIPM}),
                 ocp_qp_xcond_solver_config_free),
          dims(ocp_qp_dims_create(c.horizon), ocp_qp_dims_free),
          solver_dims(nullptr, ocp_qp_xcond_solver_dims_free),
          opts(nullptr, ocp_qp_xcond_solver_opts_free),
          qp(nullptr, ocp_qp_in_free),
          result(nullptr, ocp_qp_out_free),
          solver(nullptr, ocp_qp_solver_destroy) {
      for (int k = 0; k <= c.horizon; ++k) {
        int nx = kStateSize;
        int nu = k == c.horizon ? 0 : input_size;
        int ng = k == c.horizon ? 0 : kSpeedNormals;
        int nbu = nu == 3 ? 1 : 0;
        ocp_qp_dims_set(config.get(), dims.get(), k, "nx", &nx);
        ocp_qp_dims_set(config.get(), dims.get(), k, "nu", &nu);
        ocp_qp_dims_set(config.get(), dims.get(), k, "ng", &ng);
        ocp_qp_dims_set(config.get(), dims.get(), k, "nbu", &nbu);
      }
      int nx = kStateSize;
      ocp_qp_dims_set(config.get(), dims.get(), 0, "nbx", &nx);
      ocp_qp_dims_set(config.get(), dims.get(), 0, "nbxe", &nx);

      qp.reset(ocp_qp_in_create(dims.get()));
      result.reset(ocp_qp_out_create(dims.get()));
      solver_dims.reset(ocp_qp_xcond_solver_dims_create_from_ocp_qp_dims(
          config.get(), dims.get()));
      opts.reset(static_cast<ocp_qp_xcond_solver_opts*>(
          ocp_qp_xcond_solver_opts_create(config.get(), solver_dims.get())));
      int iterations = c.iterations;
      double tolerance = std::min(c.tolerance, 1e-8);
      setOption("iter_max", &iterations);
      for (const auto* name : {"tol_stat", "tol_eq", "tol_ineq", "tol_comp"}) {
        setOption(name, &tolerance);
      }
      solver.reset(ocp_qp_create(config.get(), solver_dims.get(), opts.get()));

      configureModel();
    }

    Solution solve(const core::Vec3d& initial, const core::Vec3d& previous,
                   const std::vector<Reference>& reference, double max_speed,
                   double max_yaw_rate, std::optional<double> fixed_yaw_rate) {
      State start;
      start << initial, previous;
      d_ocp_qp_set_lbx(0, start.data(), qp.get());
      d_ocp_qp_set_ubx(0, start.data(), qp.get());

      // The 32-sided polygon lies inside the speed disk. Its vertices attain
      // the requested speed along the planar axes and the worst loss is 0.49%.
      const double speed_bound = max_speed
                               * std::cos(std::acos(-1.) / (2 * kSpeedNormals));
      SpeedBounds lower = SpeedBounds::Constant(-speed_bound);
      SpeedBounds upper = SpeedBounds::Constant(speed_bound);
      double min_yaw_rate = -max_yaw_rate;
      State bias = State::Zero();
      if (fixed_yaw_rate) {
        bias[2] = c.step_s * *fixed_yaw_rate;
        bias[5] = *fixed_yaw_rate;
      }
      for (int k = 0; k <= c.horizon; ++k) {
        State q = State::Zero();
        if (k > 0) {
          const double scale = k == c.horizon ? c.terminal_weight : 1.;
          q.head<3>() = -2 * scale
                      * trackingWeights().cwiseProduct(reference[k - 1].pose);
        }
        if (!q.allFinite()) {
          return {};
        }
        d_ocp_qp_set_q(k, q.data(), qp.get());
        if (k == c.horizon) {
          break;
        }
        core::Vec3d r = -2 * c.velocity_weight * reference[k].velocity;
        if (!r.allFinite()) {
          return {};
        }
        d_ocp_qp_set_r(k, r.data(), qp.get());
        d_ocp_qp_set_b(k, bias.data(), qp.get());
        d_ocp_qp_set_lg(k, lower.data(), qp.get());
        d_ocp_qp_set_ug(k, upper.data(), qp.get());
        if (input_size == 3) {
          d_ocp_qp_set_lbu(k, &min_yaw_rate, qp.get());
          d_ocp_qp_set_ubu(k, &max_yaw_rate, qp.get());
        }
      }
      if (ocp_qp_solve(solver.get(), qp.get(), result.get())
          != ACADOS_SUCCESS) {
        return {};
      }

      Solution solution;
      std::array<double, 4> residuals;
      ocp_qp_inf_norm_residuals(dims.get(), qp.get(), result.get(),
                                residuals.data());
      for (const double residual : residuals) {
        if (!std::isfinite(residual)) {
          return {};
        }
        solution.residual = std::max(solution.residual, residual);
      }
      solution.predicted.reserve(c.horizon);
      core::Vec3d pose = initial;
      for (int k = 0; k < c.horizon; ++k) {
        core::Vec3d input(0., 0., fixed_yaw_rate.value_or(0.));
        ocp_qp_out_get(result.get(), k, "u", input.data());
        if (!input.allFinite()) {
          return {};
        }
        // Remove numerical constraint slack before publishing a command.
        const double speed = input.head<2>().norm();
        if (speed > max_speed) {
          input.head<2>() *= max_speed / speed;
        }
        input.z() = std::clamp(input.z(), -max_yaw_rate, max_yaw_rate);
        pose += c.step_s * input;
        if (!pose.allFinite()) {
          return {};
        }
        solution.predicted.push_back(pose);
        if (k == 0) {
          solution.velocity = input;
        }
      }
      solution.valid = true;
      return solution;
    }

  private:
    core::Vec3d trackingWeights() const {
      return {c.position_weight, c.position_weight, c.heading_weight};
    }

    void setOption(const char* name, void* value) {
      ocp_qp_xcond_solver_opts_set(config.get(), opts.get(), name, value);
    }

    void configureModel() {
      // s = [pose, previous input]; s' = [pose + dt*u, u]. Keeping the
      // previous input in the state expresses the slew penalty as stage cost.
      StateMatrix a = StateMatrix::Zero();
      a.topLeftCorner<3, 3>().setIdentity();
      Eigen::MatrixXd b = Eigen::MatrixXd::Zero(kStateSize, input_size);
      b.topLeftCorner(3, input_size) = c.step_s
                                     * a.topLeftCorner(3, input_size);
      b.bottomLeftCorner(3, input_size) = a.topLeftCorner(3, input_size);
      Eigen::MatrixXd r = 2 * (c.velocity_weight + c.slew_weight)
                        * Eigen::MatrixXd::Identity(input_size, input_size);
      Eigen::MatrixXd s = Eigen::MatrixXd::Zero(input_size, kStateSize);
      s.rightCols<3>()
          .leftCols(input_size)
          .diagonal()
          .setConstant(-2 * c.slew_weight);
      Eigen::MatrixXd d = Eigen::MatrixXd::Zero(kSpeedNormals, input_size);
      for (int i = 0; i < kSpeedNormals; ++i) {
        const double angle = (i + .5) * std::acos(-1.) / kSpeedNormals;
        d(i, 0) = std::cos(angle);
        d(i, 1) = std::sin(angle);
      }
      std::array<int, kStateSize> initial_indices{0, 1, 2, 3, 4, 5};
      d_ocp_qp_set_idxbx(0, initial_indices.data(), qp.get());
      d_ocp_qp_set_idxbxe(0, initial_indices.data(), qp.get());
      int yaw_index = 2;
      for (int k = 0; k <= c.horizon; ++k) {
        StateMatrix q = StateMatrix::Zero();
        const double scale = k == c.horizon ? c.terminal_weight : 1.;
        q.diagonal().head<3>() = 2 * scale * trackingWeights();
        if (k < c.horizon) {
          q.diagonal().segment(3, input_size).setConstant(2 * c.slew_weight);
          d_ocp_qp_set_A(k, a.data(), qp.get());
          d_ocp_qp_set_B(k, b.data(), qp.get());
          d_ocp_qp_set_R(k, r.data(), qp.get());
          d_ocp_qp_set_S(k, s.data(), qp.get());
          d_ocp_qp_set_D(k, d.data(), qp.get());
          if (input_size == 3) {
            d_ocp_qp_set_idxbu(k, &yaw_index, qp.get());
          }
        }
        d_ocp_qp_set_Q(k, q.data(), qp.get());
      }
    }

    Options c;
    int input_size;
    AcadosPtr<ocp_qp_xcond_solver_config, ocp_qp_xcond_solver_config_free>
        config;
    AcadosPtr<ocp_qp_dims, ocp_qp_dims_free> dims;
    AcadosPtr<ocp_qp_xcond_solver_dims, ocp_qp_xcond_solver_dims_free>
        solver_dims;
    AcadosPtr<ocp_qp_xcond_solver_opts, ocp_qp_xcond_solver_opts_free> opts;
    AcadosPtr<ocp_qp_in, ocp_qp_in_free> qp;
    AcadosPtr<ocp_qp_out, ocp_qp_out_free> result;
    AcadosPtr<ocp_qp_solver, ocp_qp_solver_destroy> solver;
  };

  Solver::Solver(Options options) : options_(options) {
    const auto& c = options_;
    if (c.horizon < 2 || c.horizon > 100 || c.iterations < 1
        || c.iterations > 2000 || !std::isfinite(c.step_s) || c.step_s < .005
        || c.step_s > .5) {
      throw std::invalid_argument("invalid MPC horizon, iterations or step");
    }
    for (const auto v : {c.position_weight, c.heading_weight, c.velocity_weight,
                         c.slew_weight, c.terminal_weight, c.tolerance}) {
      if (!std::isfinite(v) || v <= 0 || v > 1e6) {
        throw std::invalid_argument(
            "MPC weights and tolerance must be positive");
      }
    }
  }

  Solver::~Solver() = default;

  void Solver::reset() {
    previous_.setZero();
  }

  void Solver::resetHeading() {
    previous_.z() = 0;
  }

  Solution Solver::solve(const core::Vec3d& initial,
                         const std::vector<Reference>& reference,
                         double max_speed, double max_yaw_rate,
                         std::optional<double> fixed_yaw_rate) {
    if (!initial.allFinite()
        || reference.size() != static_cast<std::size_t>(options_.horizon)
        || !std::isfinite(max_speed) || max_speed <= 0
        || !std::isfinite(max_yaw_rate) || max_yaw_rate <= 0
        || (fixed_yaw_rate
            && (!std::isfinite(*fixed_yaw_rate)
                || std::abs(*fixed_yaw_rate) > max_yaw_rate))) {
      reset();
      return {};
    }
    for (const auto& r : reference) {
      if (!r.pose.allFinite() || !r.velocity.allFinite()) {
        reset();
        return {};
      }
    }

    auto& problem = fixed_yaw_rate ? spin_problem_ : normal_problem_;
    if (!problem) {
      problem = std::make_unique<Problem>(options_, fixed_yaw_rate.has_value());
    }
    auto solution = problem->solve(initial, previous_, reference, max_speed,
                                   max_yaw_rate, fixed_yaw_rate);
    previous_ = solution.velocity;
    return solution;
  }
}  // namespace pure::controller::mpc
