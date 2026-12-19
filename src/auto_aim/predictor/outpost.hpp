#pragma once

#include <Eigen/Core>
#include <array>
#include <vector>

#include "predictor/vehicle_ekf.hpp"

namespace pure::autoaim::predictor {
  /** @brief 前哨站固定中心、三板等间隔模型；参数单位为 m、rad、s。 */
  struct OutpostOptions {
    double radius_m{0.2765};  ///< 固定几何先验，不宣称在线估计半径。
    double position_std_m{0.04}, yaw_std_rad{0.15};  ///< 量测标准差。
    double center_process_std{0.002};    ///< 中心随机游走 m/sqrt(s)。
    double angular_acceleration_std{3};  ///< 角加速度谱幅。
    double gate_distance_m{0.5}, gate_yaw_rad{0.8};  ///< 关联硬门限。
    double max_speed_rps{20};  ///< 允许加速回放，绝对角速度上限。
    double height_offset_std_m{
        0.15};  ///< 面 1、2 相对面 0 高差的初始标准差，0 固定等高。
  };

  /**
   * @brief 七维前哨站 EKF [cx,cy,z0,theta,omega,dz1,dz2]，相邻装甲板相隔
   * 2pi/3。
   * @note 位置/法向须在连续重力对齐参考系；固定中心允许小量随机游走。
   * 实例由调用线程独占，每次 predict 开始新帧，每面最多更新一次。
   */
  class OutpostFilter {
  public:
    /** @brief 校验参数，非法数值抛 invalid_argument。 */
    explicit OutpostFilter(OutpostOptions options = {});
    /** @brief 清空状态与颜色身份。 */
    void clear();
    /** @brief 用一块彩色前哨板建轨，首次观测定义为面 0。 */
    void initialize(const ArmorObservation& observation);
    /** @brief 推进非负有限 dt 秒，未初始化时抛 logic_error。 */
    void predict(double dt);
    /** @brief 对同帧真实量测做门控一对一关联；返回接受量测数。 */
    int update(const std::vector<ArmorObservation>& observations);
    /** @brief 当前是否已建轨。 */
    bool initialized() const noexcept;
    /** @brief 返回指定面在 dt 秒后的 [x,y,z,yaw]，面编号为 0..2。 */
    Eigen::Vector4d armor(int face, double dt = 0) const;
    /// @brief 指定面的当前量测雅可比，行顺序为 x,y,z,yaw。
    Eigen::Matrix<double, 4, 7> observationJacobian(int face) const;
    /** @brief 当前某面速度，m/s，包含旋转运动。 */
    Eigen::Vector3d velocity(int face) const;
    /** @brief 状态只读引用 [cx,cy,z0,theta,omega,dz1,dz2]。 */
    const Eigen::Matrix<double, 7, 1>& state() const noexcept;
    /** @brief 状态协方差，与 state 同序。 */
    const Eigen::Matrix<double, 7, 7>& covariance() const noexcept;
    /** @brief 本帧实际接受量测的面位图。 */
    unsigned observedMask() const noexcept;
    /** @brief 最近最高置信度已匹配面。 */
    int selectedFace() const noexcept;

  private:
    OutpostOptions options_;
    Eigen::Matrix<double, 7, 1> state_{Eigen::Matrix<double, 7, 1>::Zero()};
    Eigen::Matrix<double, 7, 7> covariance_{
        Eigen::Matrix<double, 7, 7>::Zero()};
    bool initialized_{false};
    int color_{-1}, selected_{0};
    unsigned mask_{0};
  };
}  // namespace pure::autoaim::predictor
