#pragma once

#include <Eigen/Core>
#include <deque>

namespace pure::autoaim::predictor {
  /** @brief 大小符相位拟合配置；频率需按目标赛季和实物核对。 */
  struct RuneMotionOptions {
    bool large{false};  ///< 大符拟合积分正弦，小符拟合线性相位。
    double window_s{4}, min_span_s{2};  ///< 滚动窗口、完整拟合最少跨度，s。
    double min_frequency_rps{1.6}, max_frequency_rps{2.3};  ///< 大符频率范围。
    double max_residual_rad{0.1}, max_speed_rps{6};  ///< 拟合与输入门限。
  };
  /**
   * @brief 按 2pi/5 解缠相位，在角度域拟合，避免对像素差分放大噪声。
   * @note 大符 theta=c+b*t+C*cos(w*t)+D*sin(w*t)；对候选 w 做网格
   * 搜索和稳健最小二乘，不预设旋转方向。时间由调用者提供，实例线程独占。
   */
  class RuneMotion {
  public:
    /** @brief 校验配置；非法参数抛 invalid_argument。 */
    explicit RuneMotion(RuneMotionOptions options = {});
    /** @brief 清空窗口和运动模型。 */
    void clear();
    /** @brief 加入严格递增的秒时间和相位；拒绝离群值且不污染历史。 */
    bool update(double time_s, double phase_rad);
    /** @brief 在绝对 time_s 求连续转子相位，未建立样本时抛 logic_error。 */
    double phase(double time_s) const;
    /** @brief 在绝对 time_s 求瞬时角速度，rad/s。 */
    double speed(double time_s) const;
    /** @brief 完整模型已达到跨度、样本数及残差要求。 */
    bool ready() const noexcept;
    /** @brief 拟合 RMS，rad；样本不足时为无穷。 */
    double residual() const noexcept;
    /** @brief 最近实测扇叶相对连续转子的整扇区偏移，rad。 */
    double bladeOffset() const noexcept;
    /** @brief 是否已有样本。 */
    bool initialized() const noexcept;

  private:
    void fit();
    struct Sample {
      double time, phase;
    };
    RuneMotionOptions options_;
    std::deque<Sample> samples_;
    Eigen::Vector4d coefficients_{Eigen::Vector4d::Zero()};
    double origin_{0}, frequency_{0}, offset_{0};
    double residual_{0};
    bool ready_{false};
  };
}  // namespace pure::autoaim::predictor
