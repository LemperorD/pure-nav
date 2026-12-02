#pragma once

#include <Eigen/Core>
#include <array>
#include <cstdint>
#include <vector>

namespace pure::autoaim::predictor {

  using VehicleVector = Eigen::Matrix<double, 11, 1>;       ///< 11 维整车状态。
  using VehicleCovariance = Eigen::Matrix<double, 11, 11>;  ///< 状态协方差。

  /** @brief 已变换至固定参考系的单块装甲板量测，不包含虚构遮挡面。 */
  struct ArmorObservation {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};  ///< 板中心位置，m。
    double yaw_rad{0};     ///< 板指向车心的水平法向，rad，允许跨越 +-pi。
    double confidence{1};  ///< [0,1]，仅用于首次选车和输出面选择。
    int class_id{-1}, color_id{-1};  ///< 车辆类别及颜色，-1 代表未知。
  };

  /** @brief 整车 EKF 的噪声、几何先验、关联与就绪门限。 */
  struct VehicleEkfOptions {
    double initial_radius_m{0.25};        ///< 两组半径初值，m。
    double initial_radius_std_m{0.08};    ///< 半径先验标准差，m。
    double initial_height_std_m{0.08};    ///< 高度差先验标准差，m。
    double acceleration_std{3};           ///< 平移白噪声加速度谱幅，m/s^(3/2)。
    double angular_acceleration_std{10};  ///< 角加速度谱幅，rad/s^(3/2)。
    double geometry_process_std{0.0005};  ///< 几何随机游走谱幅，m/sqrt(s)。
    double position_std_m{0.03};          ///< 各轴位置量测标准差，m。
    double yaw_std_rad{0.08};             ///< 法向 yaw 量测标准差，rad。
    double gate_distance_m{0.7};          ///< 位置残差硬门限，m。
    double gate_yaw_rad{0.9};             ///< yaw 残差硬门限，rad，小于 pi/2。
    double gate_mahalanobis_sq{18.47};    ///< 四维创新马氏距离平方门限。
    double min_radius_m{0.08}, max_radius_m{0.5};  ///< 两组半径允许范围，m。
    double max_height_difference_m{0.25};          ///< 高度差绝对值上限，m。
    double radius_ready_std_m{0.025};              ///< 半径就绪标准差上限，m。
    double height_ready_std_m{0.025};            ///< 高度差就绪标准差上限，m。
    std::uint64_t min_geometry_observations{5};  ///< 每组最少有效量测数。
  };

  /**
   * @brief 11 维整车 EKF：运动预测、四面一对一关联及几何协方差。
   * @note 状态为 [cx,vx,cy,vy,z_A,vz,theta,omega,r_A,r_B,delta_h]。
   * 面 i 的内向法向为 theta+i*pi/2；偶数面用 r_A/z_A，奇数面用
   * r_B/z_A+delta_h。参考系必须连续、重力对齐；仅支持直立四板刚体。
   * 调用线程独占；无输入缓存和时钟，时间与来源校验由接入层负责。
   */
  class VehicleEkf {
  public:
    /** @brief 校验配置并构造未初始化滤波器；非法配置抛 invalid_argument。 */
    explicit VehicleEkf(VehicleEkfOptions options = {});

    /** @brief 清空状态、关联身份及观测计数；配置保持不变。 */
    void clear();

    /**
     * @brief 以真实观测建立面 0，保留半径与车心的先验相关性。
     * @note 本次量测已被使用，不得在同一帧再次 update 同一观测。
     * @throws std::invalid_argument 量测非有限或置信度不在 [0,1]。
     */
    void initialize(const ArmorObservation& observation);

    /**
     * @brief 按恒速/恒角速度预测一次，清空本帧观测位图。
     * @param dt 非负有限秒数；接入层应在丢失超期后重新初始化。
     * @throws std::logic_error 未初始化。
     */
    void predict(double dt);

    /**
     * @brief 基于同一先验全局关联，再逐量测更新；每面最多接受一个观测。
     * @param observations 同一时刻真实观测，最多 16 个；坏值或其他类别被忽略。
     * @return 各观测匹配的面索引，未匹配或更新被拒为 -1。
     * @note 不推进时间，角度残差归一化到 [-pi,pi)。Joseph 形式更新协方差；
     * 导致非物理半径/高度的量测不提交，不靠裁剪伪造低不确定度。
     */
    std::vector<int> update(const std::vector<ArmorObservation>& observations);

    /** @brief 是否已用真实量测完成初始化。 */
    bool initialized() const noexcept;
    /** @brief 当前状态只读引用；直到下一次修改有效。 */
    const VehicleVector& state() const noexcept;
    /** @brief 完整状态协方差只读引用，与 state 同序。 */
    const VehicleCovariance& covariance() const noexcept;
    /** @brief 由状态生成某个面的 [x,y,z,内向 yaw]；索引必须为 0..3。 */
    Eigen::Vector4d armor(int face) const;
    /** @brief 由状态生成某个面的线速度，包含旋转分量，m/s。 */
    Eigen::Vector3d armorVelocity(int face) const;
    /** @brief 某个面 [x,y,z,yaw] 的协方差 H*P*H^T。 */
    Eigen::Matrix4d armorCovariance(int face) const;
    /** @brief 累计 A/B 两组有效观测数，不因短时遮挡清零。 */
    const std::array<std::uint64_t, 2>& observationCounts() const noexcept;
    /** @brief [r_A,r_B,delta_h] 是否满足标准差与真实观测次数门限。 */
    std::array<bool, 3> geometryReady() const;
    /** @brief 本帧真实接受观测的面位图。 */
    std::uint8_t observedFaceMask() const noexcept;
    /** @brief 最近更新中置信度最高的已匹配面；预测时保留上一面。 */
    int selectedFace() const noexcept;

  private:
    using MeasurementJacobian = Eigen::Matrix<double, 4, 11>;
    MeasurementJacobian jacobian(int face) const;
    bool correct(const ArmorObservation& observation, int face);
    bool physical(const VehicleVector& state) const;
    Eigen::Matrix4d measurementCovariance() const;

    VehicleEkfOptions options_;
    VehicleVector state_{VehicleVector::Zero()};
    VehicleCovariance covariance_{VehicleCovariance::Zero()};
    bool initialized_{false};
    int class_id_{-1}, color_id_{-1}, selected_face_{0};
    std::uint8_t observed_mask_{0};
    std::array<std::uint64_t, 2> observation_counts_{};
  };

}  // namespace pure::autoaim::predictor
