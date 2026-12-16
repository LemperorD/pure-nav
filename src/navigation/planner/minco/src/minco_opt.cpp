#include "minco/minco_opt.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "pb_minco_smoother/minco_optimizer.hpp"

namespace pure::planner::detail {
  namespace {
    using Vec2 = Eigen::Vector2d;

    struct DensePoint {
      Vec2 position{Vec2::Zero()};
      double distance_m{0};  ///< 沿引导线的累积弧长。
    };

    struct TimeAllocation {
      Eigen::Matrix2Xd waypoints;
      Eigen::VectorXd times;
    };

    bool finitePositive(double value) {
      return std::isfinite(value) && value > 0;
    }

    // 把折线按弧长细分，使速度剖面和均匀时间重采样不依赖 JPS 跳点间距。
    std::vector<DensePoint> denseGuide(const std::vector<core::Vec3d>& guide,
                                       double spacing) {
      std::vector<DensePoint> dense;
      dense.push_back({guide.front().head<2>(), 0});
      for (std::size_t i = 1; i < guide.size(); ++i) {
        const Vec2 from = guide[i - 1].head<2>();
        const Vec2 to = guide[i].head<2>();
        const Vec2 delta = to - from;
        const double length = delta.norm();
        if (!(length > 1e-12)) {
          continue;
        }
        const double count = std::ceil(length / spacing);
        if (!std::isfinite(count) || count > 100000) {
          return {};
        }
        const int steps = std::max(1, static_cast<int>(count));
        for (int step = 1; step <= steps; ++step) {
          DensePoint point;
          point.position = from + delta * (static_cast<double>(step) / steps);
          point.distance_m = dense.back().distance_m
                           + (point.position - dense.back().position).norm();
          dense.push_back(point);
        }
      }
      return dense;
    }

    // 参考 HERO 的路径预处理：前向受加速度与限速约束，后向保证末端停车。
    // 加速/减速限制后的到达时间决定路点的初始时间分配。
    bool allocateTime(const std::vector<core::Vec3d>& guide, double start_speed,
                      double max_speed, double max_accel,
                      double time_resolution, int max_waypoints,
                      TimeAllocation& out) {
      const auto dense = denseGuide(guide, 0.05);
      if (dense.size() < 2 || !(dense.back().distance_m > 1e-3)) {
        return false;
      }
      std::vector<double> speed(dense.size(), max_speed);
      speed.front() = std::clamp(start_speed, 0., max_speed);
      for (std::size_t i = 1; i < dense.size(); ++i) {
        const double delta = dense[i].distance_m - dense[i - 1].distance_m;
        const double reachable = std::sqrt(speed[i - 1] * speed[i - 1]
                                           + 2 * max_accel * delta);
        speed[i] = std::min(max_speed, reachable);
      }
      speed.back() = 0;
      for (std::size_t i = dense.size() - 1; i > 0; --i) {
        const double delta = dense[i].distance_m - dense[i - 1].distance_m;
        const double reachable = std::sqrt(speed[i] * speed[i]
                                           + 2 * max_accel * delta);
        speed[i - 1] = std::min(speed[i - 1], reachable);
      }

      std::vector<double> arrival(dense.size(), 0);
      for (std::size_t i = 1; i < dense.size(); ++i) {
        const double delta = dense[i].distance_m - dense[i - 1].distance_m;
        const double average = .5 * (speed[i - 1] + speed[i]);
        const double duration =
            average > 1e-4 ? delta / average
                           : std::sqrt(2 * delta / std::max(max_accel, 1e-6));
        if (!std::isfinite(duration) || duration < 0) {
          return false;
        }
        arrival[i] = arrival[i - 1] + std::max(duration, 1e-6);
      }
      double total_time = arrival.back();
      const double braking_time = speed.front() / max_accel;
      if (total_time < braking_time) {
        // 起点速度较高而引导线短：给优化器留出制动余量，而不是压缩首段。
        const double scale = braking_time * 1.2 / std::max(total_time, 1e-9);
        for (auto& time : arrival) {
          time *= scale;
        }
        total_time *= scale;
      }
      if (!finitePositive(total_time)) {
        return false;
      }

      const double requested = std::ceil(total_time / time_resolution) + 1;
      if (!std::isfinite(requested) || requested > 100000) {
        return false;
      }
      const int count = std::clamp(std::max(3, static_cast<int>(requested)), 3,
                                   max_waypoints);
      const double interval = total_time / (count - 1);
      out.waypoints.resize(2, count);
      out.times.resize(count - 1);
      out.times.setConstant(interval);

      std::size_t index = 0;
      for (int i = 0; i < count; ++i) {
        const double target = i * interval;
        while (index + 2 < arrival.size() && arrival[index + 1] < target) {
          ++index;
        }
        const double start = arrival[index];
        const double end = arrival[std::min(index + 1, arrival.size() - 1)];
        const double ratio =
            end > start ? std::clamp((target - start) / (end - start), 0., 1.)
                        : 0.;
        const Vec2 from = dense[index].position;
        const Vec2 to = dense[std::min(index + 1, dense.size() - 1)].position;
        out.waypoints.col(i) = from + ratio * (to - from);
      }
      out.waypoints.col(0) = dense.front().position;
      out.waypoints.col(count - 1) = dense.back().position;
      return true;
    }

    // 与 HERO costmap 适配器一致的二次插值，避免 ESDF 在等距线附近出现
    // 一阶差分导致的梯度跳变。距离数组的格子中心位于整数局部坐标。
    class DistanceFieldAdapter final : public pb_minco::ESDFInterface {
    public:
      explicit DistanceFieldAdapter(const MincoDistanceField& field)
          : field_(field) {
      }

      bool isInside(double x, double y) const override {
        if (!field_.valid()) {
          return false;
        }
        const double local_x = (x - field_.origin.x) / field_.resolution_m;
        const double local_y = (y - field_.origin.y) / field_.resolution_m;
        return local_x >= 1 && local_x < field_.width - 2 && local_y >= 1
            && local_y < field_.height - 2;
      }

      double getDistance(double x, double y) const override {
        double distance = 0;
        double gradient_x = 0;
        double gradient_y = 0;
        interpolate(x, y, distance, gradient_x, gradient_y, false);
        return distance;
      }

      Eigen::Vector2d getGradient(double x, double y) const override {
        double distance = 0;
        double gradient_x = 0;
        double gradient_y = 0;
        interpolate(x, y, distance, gradient_x, gradient_y, true);
        return {gradient_x, gradient_y};
      }

    private:
      void interpolate(double x, double y, double& distance, double& gradient_x,
                       double& gradient_y, bool compute_gradient) const {
        const double local_x = (x - field_.origin.x) / field_.resolution_m;
        const double local_y = (y - field_.origin.y) / field_.resolution_m;
        const int ix = static_cast<int>(std::round(local_x));
        const int iy = static_cast<int>(std::round(local_y));
        if (ix < 1 || iy < 1 || ix >= field_.width - 1
            || iy >= field_.height - 1) {
          const int safe_x = std::clamp(ix, 0, field_.width - 1);
          const int safe_y = std::clamp(iy, 0, field_.height - 1);
          distance =
              field_.distance_m[static_cast<std::size_t>(safe_y) * field_.width
                                + safe_x];
          gradient_x = 0;
          gradient_y = 0;
          return;
        }
        const double tx = local_x - ix;
        const double ty = local_y - iy;
        const std::size_t row_up = static_cast<std::size_t>(iy - 1)
                                 * field_.width;
        const std::size_t row_mid = static_cast<std::size_t>(iy) * field_.width;
        const std::size_t row_down = static_cast<std::size_t>(iy + 1)
                                   * field_.width;
        const double v00 = field_.distance_m[row_up + ix - 1];
        const double v01 = field_.distance_m[row_up + ix];
        const double v02 = field_.distance_m[row_up + ix + 1];
        const double v10 = field_.distance_m[row_mid + ix - 1];
        const double v11 = field_.distance_m[row_mid + ix];
        const double v12 = field_.distance_m[row_mid + ix + 1];
        const double v20 = field_.distance_m[row_down + ix - 1];
        const double v21 = field_.distance_m[row_down + ix];
        const double v22 = field_.distance_m[row_down + ix + 1];

        const auto quadratic = [](double a, double b, double c, double t) {
          const double coefficient = .5 * (a + c - 2 * b);
          const double linear = .5 * (c - a);
          return coefficient * t * t + linear * t + b;
        };
        const auto derivative = [](double a, double b, double c, double t) {
          return (a + c - 2 * b) * t + .5 * (c - a);
        };
        const double row0 = quadratic(v00, v01, v02, tx);
        const double row1 = quadratic(v10, v11, v12, tx);
        const double row2 = quadratic(v20, v21, v22, tx);
        distance = quadratic(row0, row1, row2, ty);
        if (!compute_gradient) {
          return;
        }
        gradient_y = derivative(row0, row1, row2, ty) / field_.resolution_m;
        const double d0 = derivative(v00, v01, v02, tx);
        const double d1 = derivative(v10, v11, v12, tx);
        const double d2 = derivative(v20, v21, v22, tx);
        gradient_x = quadratic(d0, d1, d2, ty) / field_.resolution_m;
      }

      const MincoDistanceField& field_;
    };

    pb_minco::MincoOptimizerConfig optimizerConfig(const MincoOptConfig& config,
                                                   double speed,
                                                   bool shape_stage) {
      pb_minco::MincoOptimizerConfig result;
      result.weight_smooth = 1.0;
      result.weight_obstacle = shape_stage ? .5 * config.obstacle_weight
                                           : config.obstacle_weight;
      result.weight_feasibility = shape_stage ? .5 * config.feasibility_weight
                                              : config.feasibility_weight;
      result.weight_time = config.time_weight;
      result.weight_mean_time = 10.0;
      // HERO 的速度约束是软惩罚；预留 5% 余量后仍按巡航上限复核输出，
      // 超限或形状不可行的候选由调用方回退到固定引导点 MINCO。
      result.max_vel = .95 * speed;
      result.max_acc = config.max_acceleration_mps2;
      result.safe_distance = config.safe_distance_m;
      result.integral_resolution = config.integral_samples;
      result.max_iterations = shape_stage ? config.shape_iterations
                                          : config.refine_iterations;
      result.g_epsilon = 1e-4;
      result.min_time = .1;
      return result;
    }

  }  // namespace

  bool MincoDistanceField::valid() const noexcept {
    if (width <= 0 || height <= 0 || !std::isfinite(resolution_m)
        || resolution_m <= 0 || !std::isfinite(origin.x)
        || !std::isfinite(origin.y)) {
      return false;
    }
    return static_cast<std::size_t>(width)
            <= std::numeric_limits<std::size_t>::max()
                   / static_cast<std::size_t>(height)
        && distance_m.size() == static_cast<std::size_t>(width) * height;
  }

  std::vector<core::TrajectoryPoint> sampleMincoOptimized(
      const std::vector<core::Vec3d>& guide, const core::Vec3d& velocity,
      double speed, double horizon, double step, const MincoOptConfig& config,
      const MincoDistanceField* distance) {
    if (guide.empty() || !guide.front().allFinite() || !velocity.allFinite()
        || !finitePositive(speed) || !finitePositive(horizon)
        || !finitePositive(step)
        || !finitePositive(config.max_acceleration_mps2)
        || !std::isfinite(config.safe_distance_m) || config.safe_distance_m < 0
        || config.shape_iterations < 1 || config.refine_iterations < 1
        || config.integral_samples < 1
        || !finitePositive(config.time_resolution_s) || config.max_waypoints < 3
        || !std::isfinite(config.obstacle_weight) || config.obstacle_weight < 0
        || !std::isfinite(config.feasibility_weight)
        || config.feasibility_weight < 0 || !std::isfinite(config.time_weight)
        || config.time_weight < 0 || (distance && !distance->valid())) {
      return {};
    }
    for (const auto& point : guide) {
      if (!point.allFinite()) {
        return {};
      }
    }

    Vec2 initial_velocity = velocity.head<2>();
    const double initial_speed = initial_velocity.norm();
    if (initial_speed > speed) {
      initial_velocity *= speed / initial_speed;
    }

    TimeAllocation allocation;
    if (!allocateTime(guide, initial_velocity.norm(), speed,
                      config.max_acceleration_mps2, config.time_resolution_s,
                      config.max_waypoints, allocation)) {
      return {};
    }
    const int points = static_cast<int>(allocation.waypoints.cols());
    const int pieces = points - 1;
    if (pieces < 2) {
      return {};
    }

    Eigen::Matrix<double, 2, 3> head;
    Eigen::Matrix<double, 2, 3> tail;
    head.col(0) = allocation.waypoints.col(0);
    head.col(1) = initial_velocity;
    // 纯速度接口拿不到真实加速度。局部重规划时若每次从零加速度重新生成
    // 最小 jerk 曲线，控制周期只会看到缓慢的起步段。这里在低速时给起点
    // 一个沿引导线方向的加速度前馈，高速时归零；它不超过配置的加速度上限。
    // 这是对 HERO 热启动边界条件的无状态近似。
    Vec2 initial_acceleration = Vec2::Zero();
    const double speed_fraction = speed > 0 ? initial_velocity.norm() / speed
                                            : 1.;
    if (speed_fraction < .5) {
      Vec2 tangent = Vec2::Zero();
      for (const auto& point : guide) {
        const Vec2 delta = point.head<2>() - guide.front().head<2>();
        if (delta.norm() > 1e-9) {
          tangent = delta.normalized();
          break;
        }
      }
      initial_acceleration = tangent * config.max_acceleration_mps2
                           * (1 - speed_fraction);
    }
    head.col(2) = initial_acceleration;
    tail.col(0) = allocation.waypoints.col(points - 1);
    tail.col(1) = Vec2::Zero();
    tail.col(2) = Vec2::Zero();
    Eigen::Matrix2Xd inner = allocation.waypoints.middleCols(1, points - 2);
    Eigen::VectorXd times = allocation.times;

    std::shared_ptr<pb_minco::ESDFInterface> query;
    if (distance) {
      query = std::make_shared<DistanceFieldAdapter>(*distance);
    }

    // 形状阶段使用放宽的避障/动力学权重快速确定拓扑，第二阶段再收紧。
    pb_minco::MincoOptimizer optimizer;
    for (const bool shape : {true, false}) {
      auto parameters = optimizerConfig(config, speed, shape);
      optimizer.setConfig(parameters);
      if (query) {
        optimizer.setESDFInterface(query);
      }
      optimizer.initialize(head, tail, pieces);
      if (!optimizer.optimize(inner, times)) {
        if (shape) {
          continue;
        }
        return {};
      }
      if (shape) {
        inner = optimizer.getOptimizedPoints();
        times = optimizer.getOptimizedTimes();
      }
    }
    ::Trajectory<5, 2> trajectory;
    optimizer.getTrajectory(trajectory);
    const double duration = trajectory.getTotalDuration();
    if (!finitePositive(duration)) {
      return {};
    }

    const double end_time = std::min(horizon, duration);
    const double sample_step = std::min(.05, step / speed);
    if (!finitePositive(sample_step)) {
      return {};
    }
    std::vector<core::TrajectoryPoint> samples;
    core::TrajectoryPoint start;
    start.pose.position = guide.front();
    start.linear_velocity.head<2>() = trajectory.getVel(0).head<2>();
    samples.push_back(start);
    const double count = std::ceil(end_time / sample_step);
    if (!std::isfinite(count) || count > 100000) {
      return {};
    }
    for (int i = 1; i <= static_cast<int>(count); ++i) {
      const double time = std::min(end_time,
                                   static_cast<double>(i) * sample_step);
      const Eigen::VectorXd position = trajectory.getPos(time).head<2>();
      const Eigen::VectorXd sample_velocity = trajectory.getVel(time).head<2>();
      if (!position.allFinite() || !sample_velocity.allFinite()) {
        return {};
      }
      core::TrajectoryPoint point;
      point.time_from_start_s = time;
      point.pose.position.head<2>() = position;
      point.linear_velocity.head<2>() = sample_velocity;
      samples.push_back(point);
    }
    if (samples.back().time_from_start_s < end_time) {
      return {};
    }
    for (std::size_t i = 0; i < samples.size(); ++i) {
      if (samples[i].linear_velocity.head<2>().norm() > speed + 1e-6
          || (i
              && samples[i].time_from_start_s
                     <= samples[i - 1].time_from_start_s)) {
        return {};
      }
    }
    return samples;
  }
}  // namespace pure::planner::detail
