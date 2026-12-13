#include "mppi/mppi.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>

namespace pure::planner::detail {
  namespace {
    using XY = Eigen::Vector2d;
    constexpr std::size_t kSteps = 20;
    constexpr double kDt = .1;
    // 末段采用 0.5 s 的接近时间常数，避免按巡航速度冲入停车容差。
    constexpr double kApproachTime = .5;
    using Sequence = std::array<XY, kSteps>;

    struct Rollout {
      Sequence controls;
      double cost;
    };

    // 参考线和采样轨迹采用相同的末段限速，确保无扰动序列可执行。
    double speedLimit(const XY& position, const XY& target, double speed) {
      return std::min(speed, (target - position).norm() / kApproachTime);
    }

    // 按平面弧长推进，每段可跨多个短边。
    Sequence referencePath(const std::vector<core::Vec3d>& guide,
                           double speed) {
      Sequence path;
      XY position = guide.front().head<2>();
      std::size_t next = 1;
      for (auto& target : path) {
        double remaining = speedLimit(position, guide.back().head<2>(), speed)
                         * kDt;
        while (next < guide.size()) {
          const XY delta = guide[next].head<2>() - position;
          const double distance = delta.norm();
          if (distance > remaining) {
            position += delta * (remaining / distance);
            break;
          }
          remaining -= distance;
          position = guide[next++].head<2>();
        }
        target = position;
      }
      return path;
    }

    // 减去最小代价后，至少有一项权重为 1。只读取完整通过栅格筛选的序列。
    Sequence weightedMean(const std::vector<Rollout>& batch, double minimum,
                          double temperature) {
      Sequence mean;
      mean.fill(XY::Zero());
      double total = 0.;
      for (const auto& sample : batch) {
        if (!std::isfinite(sample.cost)) {
          continue;
        }
        const double weight = std::exp((minimum - sample.cost) / temperature);
        total += weight;
        for (std::size_t i = 0; i < kSteps; ++i) {
          mean[i] += weight * sample.controls[i];
        }
      }
      for (auto& v : mean) {
        v /= total;
      }
      return mean;
    }
  }  // namespace

  std::vector<core::TrajectoryPoint> sampleMppi(
      const std::vector<core::Vec3d>& guide, const core::Vec3d& velocity,
      double speed, const MppiConfig& config,
      const std::function<double(double, double)>& obstacleCost) {
    if (guide.size() < 2) {
      return {};
    }
    const XY start = guide.front().head<2>();
    const XY target = guide.back().head<2>();
    const auto path = referencePath(guide, speed);
    Sequence prior;
    for (std::size_t i = 0; i < kSteps; ++i) {
      prior[i] = (path[i] - (i ? path[i - 1] : start)) / kDt;
    }
    Sequence nominal = prior;
    const XY axis = (path.back() - start).normalized();
    if (axis.isZero()) {
      return {};
    }
    const XY lateral(-axis.y(), axis.x());

    const auto rollout = [&](Rollout& sample, const Sequence& noise) {
      XY position = start;
      XY previous = velocity.head<2>();
      double cost = 0.;
      for (std::size_t i = 0; i < kSteps; ++i) {
        XY v = nominal[i] + config.noise_std_mps * noise[i];
        const double limit = speedLimit(position, target, speed);
        const double norm = v.norm();
        if (norm > limit) {
          v *= limit / norm;
        }
        position += kDt * v;
        cost += obstacleCost(position.x(), position.y());
        if (!std::isfinite(cost)) {
          return std::numeric_limits<double>::infinity();
        }
        sample.controls[i] = v;
        // 经验权重分别惩罚位置误差（m²）和相邻速度差（m²/s²）。
        // 末点额外加权，防止限速投影后整体进度偏慢。
        cost += 8. * (position - path[i]).squaredNorm()
              + .15 * (v - previous).squaredNorm();
        previous = v;
        // 引导速度为高斯先验均值。采样中心移到 nominal 后，用投影前
        // 的扰动修正对数概率比，省略本轮所有样本共有的常数项。
        cost += config.temperature * (nominal[i] - prior[i]).dot(noise[i])
              / config.noise_std_mps;
      }
      return cost + 24. * (position - path.back()).squaredNorm();
    };

    // 固定种子使相同快照可复现。沿引导方向镜像配对，消除直线路径
    // 上有限采样造成的横向偏移。单侧有障碍时各自独立筛选和计分。
    std::mt19937 rng(42);
    std::normal_distribution<double> normal;
    std::vector<Rollout> batch(config.samples);
    for (int iteration = 0; iteration < config.iterations; ++iteration) {
      double minimum = std::numeric_limits<double>::infinity();
      Sequence noise, mirror;
      noise.fill(XY::Zero());
      for (std::size_t k = 0; k < batch.size(); ++k) {
        if (k % 2 == 1) {
          for (std::size_t i = 0; i < kSteps; ++i) {
            const XY forward = normal(rng) * axis;
            const XY sideways = normal(rng) * lateral;
            noise[i] = forward + sideways;
            mirror[i] = forward - sideways;
          }
        }
        auto& sample = batch[k];
        sample.cost = rollout(sample, k == 0 || k % 2 == 1 ? noise : mirror);
        if (std::isfinite(sample.cost)) {
          minimum = std::min(minimum, sample.cost);
        }
      }
      if (!std::isfinite(minimum)) {
        return {};
      }
      nominal = weightedMean(batch, minimum, config.temperature);
    }

    // 同一组分段常速既用于预测也用于执行，末点仅标记区间结束。
    std::vector<core::TrajectoryPoint> points(kSteps + 1);
    points.front().pose.position = guide.front();
    for (std::size_t i = 0; i < kSteps; ++i) {
      points[i].linear_velocity.head<2>() = nominal[i];
      points[i + 1].pose.position = points[i].pose.position
                                  + kDt * points[i].linear_velocity;
      points[i + 1].time_from_start_s = (i + 1) * kDt;
    }
    return points;
  }
}  // namespace pure::planner::detail
