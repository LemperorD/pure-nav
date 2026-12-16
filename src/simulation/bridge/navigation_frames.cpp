#include "navigation_frames.hpp"

#include <cmath>
#include <stdexcept>

namespace pure::simulation {
  NavigationFrames::NavigationFrames(double base_height_m)
      : base_height_m_(base_height_m) {
    if (!std::isfinite(base_height_m) || base_height_m < 0) {
      throw std::invalid_argument("invalid navigation base height");
    }
  }

  core::Pose3D NavigationFrames::basePose(
      const core::SimulationState& truth) const {
    auto pose = truth.pose;
    if (!pose.position.allFinite() || !pose.orientation.coeffs().allFinite()
        || std::abs(pose.orientation.norm() - 1.) > 1e-6) {
      throw std::invalid_argument("invalid simulation truth pose");
    }
    pose.orientation.normalize();
    pose.position.z() -= base_height_m_;
    return pose;
  }

  void NavigationFrames::initialize(const core::SimulationState& truth) {
    initialized_ = false;
    initial_base_ = basePose(truth);
    initialized_ = true;
  }

  core::Pose3D NavigationFrames::mapFromOdom() const {
    if (!initialized_) {
      throw std::logic_error("initialize simulation navigation frames first");
    }
    // 两个参考系共同以 World 为原点，不将出生点当作 odom 原点。
    return {};
  }

  core::NavigationState NavigationFrames::odometry(
      const core::SimulationState& truth,
      const core::DataHeader& header) const {
    (void)mapFromOdom();
    const auto current = basePose(truth);
    if (!truth.linear_velocity.allFinite()
        || !truth.angular_velocity.allFinite()) {
      throw std::invalid_argument("invalid simulation truth velocity");
    }

    // T_odom_base(t) = T_odom_base(0) * inverse(T_world_base(0))
    //                  * T_world_base(t)。初值使用已知出生位姿而不是单位位姿，
    // 保留蓝方出生点的 yaw；只计算相对运动，不每帧重新估计 map->odom。
    const auto initial_inverse = initial_base_.orientation.conjugate();
    const core::Vec3d displacement =
        initial_inverse * (current.position - initial_base_.position);
    core::NavigationState state;
    state.header = header;
    state.header.frame = core::Frame::kOdom;
    state.scan_sequence = header.sequence;
    state.scan_session = header.session;
    state.pose.position = initial_base_.position
                        + initial_base_.orientation * displacement;
    state.pose.orientation = initial_base_.orientation
                           * (initial_inverse * current.orientation);
    state.pose.orientation.normalize();
    state.linear_velocity = truth.linear_velocity;
    state.angular_velocity = current.orientation.conjugate()
                           * truth.angular_velocity;
    state.state = core::LocalizationState::kTracking;
    state.valid_until_ns = header.stamp_ns + 300000000;
    return state;
  }

  core::NavigationState NavigationFrames::mapState(
      const core::NavigationState& odom) const {
    (void)mapFromOdom();
    if (odom.header.frame != core::Frame::kOdom) {
      throw std::invalid_argument("simulation map alignment requires Odom");
    }
    // 此处仅因显式初始化保证 T_map_odom = I 才可保留数值。
    auto state = odom;
    state.header.frame = core::Frame::kMap;
    return state;
  }
}  // namespace pure::simulation
