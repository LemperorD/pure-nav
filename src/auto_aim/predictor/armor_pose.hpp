#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <optional>
#include <vector>

namespace pure::autoaim::predictor {

  /** @brief 四点平面 PnP 的相机系结果，不含滤波和参考系变换。 */
  struct ArmorPose {
    Eigen::Vector3d position{
        Eigen::Vector3d::Zero()};  ///< 光轴 +z 的相机系，m。
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
    ///< 板坐标到相机坐标的旋转；板 +x 向右、+y 向下、+z 指向车内。
    double reprojection_rmse_px{0};  ///< 四角点欧氏重投影误差的 RMS，px。
  };

  /**
   * @brief 用四角点及真实板宽高估计位姿，选择正深度的最小误差 IPPE 解。
   * @param corners 原图 [左上,左下,右下,右上]，单位 px；必须为有限凸四边形。
   * @param intrinsics 针孔内参，fx/fy 为正，末行为 [0,0,1]。
   * @param distortion OpenCV 畸变系数，空或长度 4/5/8/12/14。
   * @param size_m 装甲板宽高，单位 m，均为正。
   * @param max_reprojection_error_px 最大允许 RMS，正有限数。
   * @return 最佳位姿；标定、点序、深度或误差不合法时返回 nullopt。
   * @note 不使用外接框替代角点。平面姿态存在二义性，最小重投影误差不保证
   * 真实朝向；下游还须结合连续帧与朝向创新门限拒绝跳解。
   */
  std::optional<ArmorPose> estimateArmorPose(
      const std::array<Eigen::Vector2d, 4>& corners,
      const Eigen::Matrix3d& intrinsics, const std::vector<double>& distortion,
      const std::array<double, 2>& size_m, double max_reprojection_error_px);

}  // namespace pure::autoaim::predictor
