#pragma once

#include <Eigen/Core>

namespace pure::autoaim::predictor {

  /// @brief 用针孔模型与目标已知尺寸恢复相机系三维位置。
  /// @param[in] fx,fy,cx,cy 相机内参，fx/fy 为正。
  /// @param[in] width_px,height_px 检测框宽高，像素。
  /// @param[in] u,v 检测框中心，像素。
  /// @param[in] target_width,target_height 目标实际宽高，m，为正。
  /// @param[out] point 相机系三维位置（光轴 +z、向右 +x、向下 +y）。
  /// @return 能否恢复有限正深度。
  bool triangulate(double fx, double fy, double cx, double cy, double width_px,
                   double height_px, double u, double v, double target_width,
                   double target_height, Eigen::Vector3d& point);

  /// @brief 六维恒速卡尔曼滤波器，状态为位置与速度。
  /// @note 位置与速度处于同一参考系；单目标单测线程使用，不承诺线程安全。
  class Filter {
  public:
    /// @brief 持有噪声参数，初始为未初始化状态。
    /// @param[in] process_noise 加速度过程噪声，m/s²。
    /// @param[in] measurement_noise 位置测量噪声，m。
    Filter(double process_noise, double measurement_noise);

    /// @brief 以观测位置重置滤波，速度置零，协方差取先验。
    void reset(const Eigen::Vector3d& position);

    /// @brief 按恒速模型外推 dt 秒；未初始化时不产生状态。
    void predict(double dt);

    /// @brief 用位置观测执行卡尔曼量测更新。
    void update(const Eigen::Vector3d& position);

    /**
     * @brief 用速度观测执行卡尔曼量测更新。
     * @param[in] velocity 同一参考系中的目标速度，m/s。
     * @param[in] variance 速度量测噪声方差，m²/s²，必须为有限正数。
     * @note 只用于视觉丢失时的雷达动态航迹辅助保持；视觉量测仍是主观测。
     */
    void updateVelocity(const Eigen::Vector3d& velocity, double variance);

    /// @brief 当前位置估计。
    Eigen::Vector3d position() const;

    /// @brief 当前速度估计。
    Eigen::Vector3d velocity() const;

    /// @brief 是否已初始化（完成过 reset 或首次观测）。
    bool initialized() const noexcept;

  private:
    double process_noise_;
    double measurement_noise_;
    bool initialized_{false};
    Eigen::Matrix<double, 6, 1> state_;
    Eigen::Matrix<double, 6, 6> covariance_;
  };

}  // namespace pure::autoaim::predictor
