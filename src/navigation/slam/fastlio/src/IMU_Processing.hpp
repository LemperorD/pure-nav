#pragma once

#include "common_lib.h"
#include "use-ikfom.hpp"

namespace fastlio {

  using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;

  /** @brief 返回与点云共用时基的 IMU 时间，单位为秒。 */
  inline double imuTime(const FastLioImu& sample) {
#ifdef FASTLIO_USE_ROS1
    return sample.header.stamp.toSec();
#else
    return sample.timestamp_sec;
#endif
  }

  /**
   * @brief 以静止样本初始化重力和陀螺零偏，随后按 IMU 时间顺序预测，
   * 再把扫描中的点统一变换到帧末雷达系。每条轨迹独占一个实例。
   */
  class ImuProcess {
  public:
    /** @brief 设置雷达系到 IMU 系的平移（米）和旋转，在初始化前调用。 */
    void set_extrinsic(const V3D& translation,
                       const M3D& rotation = M3D::Identity()) {
      translation_ = translation;
      rotation_ = rotation;
    }

    /** @brief 按陀螺、加速度计、陀螺零偏、加计零偏的顺序设置各轴方差。 */
    void setNoise(const V3D& gyro, const V3D& acc, const V3D& bg,
                  const V3D& ba) {
      noise_.diagonal() << gyro, acc, bg, ba;
    }

    /**
     * @brief 消费一个同步包。初始化阶段输出为空，完成初始化的下一帧开始输出。
     * @pre 首批样本静止，滤波器已绑定过程模型。各帧按时间顺序串行传入。
     * @param[in] meas 点时间字段为距帧首的毫秒数，帧首和帧末为绝对秒。
     * @param[in,out] filter 保留预测状态与协方差，后续由雷达观测修正。
     * @param[out] output 帧末雷达坐标系中的点云，不得与输入共用对象。
     * @return 是否完成本帧传播。初始化期间返回 false。
     * @throws std::invalid_argument 输入为空、时间倒退或静止比力无效。
     */
    bool Process(const MeasureGroup& meas, Filter& filter,
                 PointCloudXYZI& output);

  private:
    /** @brief 由静止比力的反方向确定重力，由角速度均值估计陀螺零偏。 */
    void IMU_init(const MeasureGroup& meas, Filter& filter);
    /** @brief 在 IMU 区间上积分，并保存逐点插值需要的运动量。 */
    void UndistortPcl(const MeasureGroup& meas, Filter& filter,
                      PointCloudXYZI& output);
    /** @brief 逆序遍历时间有序的点和姿态，避免对每个点重新搜索插值区间。 */
    void compensate(const state_ikfom& end, PointCloudXYZI& cloud) const;

    V3D translation_ = V3D::Zero();
    M3D rotation_ = M3D::Identity();
    Filter::processnoisecovariance noise_ = process_noise_cov();
    V3D mean_acc_ = V3D::Zero();
    V3D mean_gyro_ = V3D::Zero();
    std::size_t count_ = 0;
    FastLioImu::ConstPtr last_imu_;
    double last_end_ = 0;
    std::vector<Pose6D> poses_;
  };

}  // namespace fastlio
