#include "minco/minco.hpp"

#include <Eigen/SparseLU>
#include <algorithm>
#include <array>

namespace pure::planner::detail {
  namespace {
    using Point = Eigen::Vector2d;
    using PositionCurve = std::array<Point, 6>;
    using VelocityCurve = std::array<Point, 5>;

    constexpr std::size_t kMaxSamples = 10000;
    constexpr double kMinSegmentTime = .1;
    constexpr double kMaxNominalSegmentTime = .15;
    constexpr double kMaxSampleTime = .05;

    std::vector<PositionCurve> solve(const std::vector<Point>& knots,
                                     const std::vector<double>& durations,
                                     const Point& initial_velocity) {
      const int segments = static_cast<int>(durations.size());
      const int size = 6 * segments;
      std::vector<Eigen::Triplet<double>> entries;
      entries.reserve(6 * static_cast<std::size_t>(size));
      Eigen::Matrix<double, Eigen::Dynamic, 2> rhs(size, 2);
      rhs.setZero();

      // A Bernstein polynomial's endpoint derivatives are forward
      // differences of its control points, scaled by 1 / T^order and the
      // falling factorial of the degree. Common factors cancel at joins.
      constexpr int differences[5][5] = {
          {1},
          {-1, 1},
          {1, -2, 1},
          {-1, 3, -3, 1},
          {1, -4, 6, -4, 1}
      };
      const auto add = [&](int row, int column, int order, double scale) {
        for (int i = 0; i <= order; ++i) {
          entries.emplace_back(row, column + i, scale * differences[order][i]);
        }
      };
      add(0, 0, 0, 1.);
      add(1, 0, 1, 1.);
      add(2, 0, 2, 1.);
      rhs.row(1) = (durations.front() / 5. * initial_velocity).transpose();

      // With fixed knot positions and times, stationarity of the integrated
      // squared jerk adds continuity of jerk and snap to velocity and
      // acceleration continuity (Wang et al., arXiv:2103.00190, Theorem 2).
      for (int i = 0; i + 1 < segments; ++i) {
        const int end = 6 * i + 5;
        const int row = 6 * i + 3;
        add(row, end, 0, 1.);
        add(row + 1, end + 1, 0, 1.);
        rhs.row(row) = knots[i + 1].transpose();
        rhs.row(row + 1) = rhs.row(row);
        const double shortest = std::min(durations[i], durations[i + 1]);
        for (int order = 1; order <= 4; ++order) {
          add(row + 1 + order, end - order, order,
              std::pow(shortest / durations[i], order));
          add(row + 1 + order, end + 1, order,
              -std::pow(shortest / durations[i + 1], order));
        }
      }
      add(size - 3, size - 3, 2, 1.);
      add(size - 2, size - 2, 1, 1.);
      add(size - 1, size - 1, 0, 1.);
      rhs.row(size - 1) = knots.back().transpose();

      Eigen::SparseMatrix<double> matrix(size, size);
      matrix.setFromTriplets(entries.begin(), entries.end());
      Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
      solver.compute(matrix);
      if (solver.info() != Eigen::Success) {
        return {};
      }
      const Eigen::Matrix<double, Eigen::Dynamic, 2> result = solver.solve(rhs);
      if (solver.info() != Eigen::Success || !result.allFinite()
          || !(matrix * result).isApprox(rhs, 1e-8)) {
        return {};
      }
      std::vector<PositionCurve> pieces(segments);
      for (int i = 0; i < segments; ++i) {
        for (int j = 0; j < 6; ++j) {
          pieces[i][j] = result.row(6 * i + j).transpose();
        }
      }
      return pieces;
    }

    VelocityCurve velocityCurve(const PositionCurve& piece, double duration) {
      VelocityCurve velocity;
      for (std::size_t i = 0; i < velocity.size(); ++i) {
        velocity[i] = (5. / duration) * (piece[i + 1] - piece[i]);
      }
      return velocity;
    }

    // Convex hull of the derivative curve bounds speed between samples.
    // Subdivide at the midpoint to tighten the bound before retiming.
    double speedBound(VelocityCurve curve, int depth) {
      if (depth == 0) {
        double peak = 0.;
        for (const auto& v : curve) {
          peak = std::max(peak, v.norm());
        }
        return peak;
      }
      VelocityCurve left, right;
      left.front() = curve.front();
      right.back() = curve.back();
      for (std::size_t n = curve.size() - 1; n > 0; --n) {
        for (std::size_t i = 0; i < n; ++i) {
          curve[i] = .5 * (curve[i] + curve[i + 1]);
        }
        left[curve.size() - n] = curve.front();
        right[n - 1] = curve[n - 1];
      }
      return std::max(speedBound(left, depth - 1),
                      speedBound(right, depth - 1));
    }

    template <std::size_t N>
    Point evaluate(std::array<Point, N> curve, double u) {
      for (std::size_t n = N - 1; n > 0; --n) {
        for (std::size_t i = 0; i < n; ++i) {
          curve[i] = (1. - u) * curve[i] + u * curve[i + 1];
        }
      }
      return curve.front();
    }
  }  // namespace

  std::vector<core::TrajectoryPoint> sampleMinco(
      const std::vector<core::Vec3d>& guide, const core::Vec3d& velocity,
      double speed, double horizon, double step) {
    if (guide.empty()) {
      return {};
    }
    const Point origin = guide.front().head<2>();
    std::vector<Point> knots{Point::Zero()};
    std::vector<double> durations;
    for (const auto& p : guide) {
      const Point knot = p.head<2>() - origin;
      const Point from = knots.back();
      const Point delta = knot - from;
      const double length = delta.norm();
      if (length > 1e-9) {
        // JPS can return a long straight edge. Add intermediate time
        // constraints along that edge so a rest-to-rest fit does not spread
        // the acceleration phase across the whole controller lookahead.
        const double travel_time = length / speed;
        const double count = std::ceil(travel_time / kMaxNominalSegmentTime);
        if (!std::isfinite(count) || count > kMaxSamples - knots.size()) {
          return {};
        }
        const int n = std::max(1, static_cast<int>(count));
        const double duration = std::max(travel_time / n, kMinSegmentTime);
        for (int j = 1; j < n; ++j) {
          knots.push_back(from + (double(j) / n) * delta);
          durations.push_back(duration);
        }
        knots.push_back(knot);
        durations.push_back(duration);
      }
    }
    if (durations.empty()) {
      return {};
    }
    Point initial_velocity = velocity.head<2>();
    const double initial_speed = initial_velocity.stableNorm();
    if (initial_speed > speed) {
      initial_velocity *= speed / initial_speed;
    }

    // Retime and solve again so the measured boundary velocity stays fixed.
    // The terminal velocity and both boundary accelerations are zero.
    constexpr int kRetimingAttempts = 5;
    constexpr int kSpeedSubdivisionDepth = 4;
    for (int attempt = 0; attempt < kRetimingAttempts; ++attempt) {
      const auto pieces = solve(knots, durations, initial_velocity);
      if (pieces.empty()) {
        return {};
      }
      double peak = 0.;
      for (std::size_t i = 0; i < pieces.size(); ++i) {
        peak = std::max(peak, speedBound(velocityCurve(pieces[i], durations[i]),
                                         kSpeedSubdivisionDepth));
      }
      if (peak > speed * (1. + 1e-9)) {
        const double scale = std::max(1.05, peak / speed);
        for (auto& duration : durations) {
          duration *= scale;
          if (!std::isfinite(duration)) {
            return {};
          }
        }
        continue;
      }

      std::vector<core::TrajectoryPoint> samples(1);
      samples.front().pose.position = guide.front();
      samples.front().linear_velocity.head<2>() = initial_velocity;
      double elapsed = 0.;
      for (std::size_t i = 0; i < pieces.size() && elapsed < horizon; ++i) {
        const double duration = durations[i];
        const double span = std::min(duration, horizon - elapsed);
        const double count = std::ceil(
            std::max(span / kMaxSampleTime, peak * span / step));
        if (!std::isfinite(count) || count > kMaxSamples - samples.size()) {
          return {};
        }
        const int n = std::max(1, static_cast<int>(count));
        const auto derivative = velocityCurve(pieces[i], duration);
        for (int j = 1; j <= n; ++j) {
          const double t = span * (double(j) / n);
          const double u = t / duration;
          core::TrajectoryPoint sample;
          sample.time_from_start_s = elapsed + t;
          sample.pose.position.head<2>() = origin + evaluate(pieces[i], u);
          sample.linear_velocity.head<2>() = evaluate(derivative, u);
          samples.push_back(sample);
        }
        elapsed += span;
      }
      return samples;
    }
    return {};
  }
}  // namespace pure::planner::detail
