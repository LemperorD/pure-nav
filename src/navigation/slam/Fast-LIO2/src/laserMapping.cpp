// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include "laserMapping.hpp"

#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fastlio {
  namespace {
    constexpr double kMarginFactor = 1.5;
    constexpr double kTimeTolerance = 1e-6;
    constexpr float kMaxNeighborSquared = 5;
    constexpr float kPlaneTolerance = 0.1;

    PointType pointBodyToWorld(const PointType& point, const state_ikfom& s) {
      const V3D p = point.getVector3fMap().cast<double>();
      const V3D world = s.rot * (s.offset_R_L_I * p + s.offset_T_L_I) + s.pos;
      PointType result = point;
      result.getVector3fMap() = world.cast<float>();
      return result;
    }
  }  // namespace

  void Synchronizer::pushImu(FastLioImu::ConstPtr sample) {
    if (!sample || !std::isfinite(imuTime(*sample))
        || (last_sample_time_ && imuTime(*sample) < *last_sample_time_)) {
      throw std::invalid_argument("无效 IMU 时间或时钟回退");
    }
    if (last_sample_time_ && imuTime(*sample) == *last_sample_time_) {
      return;
    }
    last_sample_time_ = imuTime(*sample);
    samples_.push_back(std::move(sample));
  }

  void Synchronizer::pushScan(double begin, PointCloudXYZI::Ptr cloud,
                              std::optional<double> end) {
    if (!cloud || cloud->empty() || !std::isfinite(begin)) {
      throw std::invalid_argument("无效点云或扫描起点");
    }
    // 提取特征后点序可能按扫描线排列，最后一个点不一定最晚。
    double maximum_ms = 0;
    for (const auto& point : *cloud) {
      if (!std::isfinite(point.curvature) || point.curvature < 0) {
        throw std::invalid_argument("无效的逐点时间");
      }
      maximum_ms = std::max(maximum_ms, double(point.curvature));
    }
    const double latest = begin + maximum_ms / 1000;
    const double finish = end.value_or(latest);
    if (!std::isfinite(finish) || finish < begin
        || finish + kTimeTolerance < latest
        || (last_scan_end_
            && (begin < *last_scan_end_ - kTimeTolerance
                || finish <= *last_scan_end_))) {
      throw std::invalid_argument("扫描重叠、回退或帧末早于采样点");
    }
    auto& packet = scans_.emplace_back();
    packet.lidar_beg_time = begin;
    packet.lidar_end_time = finish;
    packet.lidar = std::move(cloud);
    last_scan_end_ = finish;
  }

  bool Synchronizer::sync_packages(MeasureGroup& packet) {
    if (scans_.empty() || samples_.empty()
        || imuTime(*samples_.back()) < scans_.front().lidar_end_time) {
      return false;
    }
    packet = std::move(scans_.front());
    scans_.pop_front();
    // 右侧插值样本只借用，留在队首供下一帧使用。恰好落在帧末的样本消费一次。
    while (!samples_.empty()) {
      const double time = imuTime(*samples_.front());
      packet.imu.push_back(samples_.front());
      if (time > packet.lidar_end_time) {
        break;
      }
      samples_.pop_front();
      if (time == packet.lidar_end_time) {
        break;
      }
    }
    return true;
  }

  thread_local LaserMapping* LaserMapping::active_ = nullptr;

  LaserMapping::LaserMapping(MappingConfig config) : config_(config) {
    if (!(config.scan_leaf > 0 && config.map_leaf > 0 && config.variance > 0
          && config.detection_range > 0
          && config.cube_length > 2 * kMarginFactor * config.detection_range)
        || !std::isfinite(config.scan_leaf + config.map_leaf
                          + config.cube_length + config.detection_range
                          + config.variance)
        || config.iterations < 1) {
      throw std::invalid_argument("体素、窗口、观测方差或迭代参数无效");
    }
    tree_ = std::make_unique<KD_TREE<PointType>>();
    tree_->set_downsample_param(config.map_leaf);
    std::array<double, state_ikfom::DOF> limits;
    limits.fill(0.001);
    filter_.init_dyn_share(get_f, df_dx, df_dw, h_share_model,
                           config.iterations, limits.data());
  }

  FrameStatus LaserMapping::process(const MeasureGroup& packet) {
    matches_ = 0;
    if (!imu_.Process(packet, filter_, *cloud_)) {
      return FrameStatus::Initializing;
    }
    const auto& state = filter_.get_x();
    lasermap_fov_segment(state.pos + state.rot * state.offset_T_L_I);

    pcl::VoxelGrid<PointType> voxel;
    const float leaf = config_.scan_leaf;
    voxel.setLeafSize(leaf, leaf, leaf);
    voxel.setInputCloud(cloud_);
    voxel.filter(downsampled_);
    if (downsampled_.size() < NUM_MATCH_POINTS) {
      return FrameStatus::Predicted;
    }
    if (!tree_->Root_Node || tree_->validnum() == 0) {
      PointVector initial;
      initial.reserve(downsampled_.size());
      for (const auto& point : downsampled_) {
        initial.push_back(pointBodyToWorld(point, state));
      }
      tree_->Build(std::move(initial));
      return FrameStatus::MapBuilt;
    }

    // IKFoM 的接口只接受普通函数指针。仅在同步求解期间借用本线程的当前实例。
    nearest_.assign(downsampled_.size(), {});
    struct Restore {
      LaserMapping* previous;
      ~Restore() {
        active_ = previous;
      }
    } restore{active_};
    active_ = this;
    double solve_time = 0;
    const auto predicted = filter_.get_x();
    const auto prior = filter_.get_P();
    filter_.update_iterated_dyn_share_modified(config_.variance, solve_time);
    if (matches_ == 0) {
      // 某轮迭代丢失全部匹配时撤销部分修正，避免把没有约束的点写入地图。
      auto x = predicted;
      auto p = prior;
      filter_.change_x(x);
      filter_.change_P(p);
      return FrameStatus::Predicted;
    }
    map_incremental();
    return FrameStatus::Updated;
  }

  void LaserMapping::h_share_model(state_ikfom& state,
                                   ikfom::DynamicShareData<double>& data) {
    auto& self = *active_;
    self.matches_ = 0;
    const auto count = self.downsampled_.size();
    data.h_x.setZero(count, 12);
    data.h.resize(count);
    std::vector<float> squared;

    for (std::size_t i = 0; i < count; ++i) {
      const auto& point = self.downsampled_[i];
      const auto world = pointBodyToWorld(point, state);
      auto& neighbors = self.nearest_[i];
      // 首轮及收敛后重新找邻点，其他轮次仍需按当前姿态重算残差。
      if (data.converge) {
        self.tree_->Nearest_Search(world, NUM_MATCH_POINTS, neighbors, squared);
        if (neighbors.size() < NUM_MATCH_POINTS
            || squared.back() > kMaxNeighborSquared) {
          neighbors.clear();
        }
      }
      Eigen::Vector4f plane;
      if (neighbors.empty() || !esti_plane(plane, neighbors, kPlaneTolerance)
          || !plane.allFinite()) {
        continue;
      }
      const V3D p_l = point.getVector3fMap().cast<double>();
      const V3D normal = plane.head<3>().cast<double>();
      const double distance = normal.dot(world.getVector3fMap().cast<double>())
                            + plane.w();
      // 沿用参考实现的距离相关质量评分，排除零距离和离平面过远的点。
      if (p_l.norm() == 0
          || 1 - 0.9 * std::abs(distance) / std::sqrt(p_l.norm()) <= 0.9) {
        continue;
      }

      // 右扰动下，nᵀ R [δθ]× p 等于 (p × Rᵀn)ᵀ δθ。
      // 先把法向量从世界系变回 IMU 系，外参旋转列还需再变回雷达系。
      const auto row = self.matches_++;
      const V3D p_i = state.offset_R_L_I * p_l + state.offset_T_L_I;
      const V3D n_i = state.rot.conjugate() * normal;
      data.h_x.block<1, 3>(row, 0) = normal.transpose();
      data.h_x.block<1, 3>(row, 3) = p_i.cross(n_i).transpose();
      if (self.config_.estimate_extrinsics) {
        data.h_x.block<1, 3>(row, 6) =
            p_l.cross(state.offset_R_L_I.conjugate() * n_i).transpose();
        data.h_x.block<1, 3>(row, 9) = n_i.transpose();
      }
      // 观测目标是零距离，故创新为 0 减当前有符号距离。
      data.h[row] = -distance;
    }
    data.valid = self.matches_ > 0;
    data.h_x.conservativeResize(self.matches_, 12);
    data.h.conservativeResize(self.matches_);
  }

  void LaserMapping::lasermap_fov_segment(const V3D& lidar_position) {
    const double half = config_.cube_length / 2;
    if (!bounds_) {
      bounds_.emplace();
      for (int axis = 0; axis < 3; ++axis) {
        bounds_->vertex_min[axis] = lidar_position[axis] - half;
        bounds_->vertex_max[axis] = lidar_position[axis] + half;
      }
      return;
    }
    const double margin = kMarginFactor * config_.detection_range;
    const double shift = std::max(
        (half - margin) * 0.9, config_.detection_range * (kMarginFactor - 1));
    std::vector<BoxPointType> removed;
    for (int axis = 0; axis < 3; ++axis) {
      auto strip = *bounds_;
      auto& low = bounds_->vertex_min[axis];
      auto& high = bounds_->vertex_max[axis];
      // 窗口向一侧移动，另一侧等宽的旧地图退出窗口。
      if (lidar_position[axis] - low <= margin) {
        low -= shift;
        high -= shift;
        strip.vertex_min[axis] = high;
      } else if (high - lidar_position[axis] <= margin) {
        low += shift;
        high += shift;
        strip.vertex_max[axis] = low;
      } else {
        continue;
      }
      removed.push_back(strip);
    }
    if (!removed.empty() && tree_->Root_Node) {
      PointVector discarded;
      tree_->acquire_removed_points(discarded);
      tree_->Delete_Point_Boxes(removed);
    }
  }

  void LaserMapping::map_incremental() {
    PointVector filtered;
    PointVector direct;
    const double leaf = config_.map_leaf;
    for (std::size_t i = 0; i < downsampled_.size(); ++i) {
      const auto point = pointBodyToWorld(downsampled_[i], filter_.get_x());
      const auto& neighbors = nearest_[i];
      // 保留更靠近体素中心的代表点。三个轴均远离中心时沿用原版直接插入路径。
      PointType center{};
      center.getVector3fMap() =
          ((point.getVector3fMap().array() / leaf).floor() + 0.5) * leaf;
      if (!neighbors.empty()
          && ((neighbors.front().getVector3fMap() - center.getVector3fMap())
                  .array()
                  .abs()
              > 0.5 * leaf)
                 .all()) {
        direct.push_back(point);
        continue;
      }
      const float distance = calc_dist(point, center);
      if (std::none_of(neighbors.begin(), neighbors.end(),
                       [&](const PointType& p) {
                         return calc_dist(p, center) < distance;
                       })) {
        filtered.push_back(point);
      }
    }
    tree_->Add_Points(filtered, true);
    tree_->Add_Points(direct, false);
  }
}  // namespace fastlio
