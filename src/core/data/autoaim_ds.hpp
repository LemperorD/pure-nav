#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

#include "data/nav_ds.hpp"
#include "data/type_alias.hpp"

namespace pure::core {
  /// @brief 相机像素布局；应用层负责厂商缓冲转换。
  enum class PixelFormat : std::uint8_t { kUnknown, kMono8, kBgr8, kRgb8 };
  /// @brief 拥有像素数据的图像；不借用已经归还的相机缓冲。
  struct Image {
    DataHeader header;  ///< 曝光中点时刻，坐标系为相机。
    std::uint32_t width{0}, height{0}, stride_bytes{0};  ///< 图像尺寸及行跨度。
    PixelFormat format{PixelFormat::kUnknown};           ///< 像素格式。
    std::vector<std::uint8_t> pixels;  ///< 至少 stride_bytes * height 字节。
  };
  /// @brief 图像中的矩形区域，以左上角为原点。
  struct ImageRect {
    double x{0}, y{0}, width{0}, height{0};  ///< 像素单位。
  };
  /// @brief 图像关键点，用于目标几何与位姿估计。
  struct ImagePoint {
    double x{0}, y{0};  ///< 像素坐标，顺序由检测模型契约定义。
  };
  /** @brief 模型任务域，防止符激活类别与装甲板数字类别混用。 */
  enum class DetectionKind : std::uint8_t { kArmor, kRune };
  /// @brief 一次比赛目标检测，尚不代表已经获得三维位置。
  struct DetectResult {
    ImageRect bounding_box;  ///< 图像框。
    double confidence{0};    ///< [0,1]。
    int class_id{-1};        ///< 模型类别，-1 表示未知。
    int color_id{-1};        ///< -1 未知；装甲板模型为 0 蓝、1 红、2 白、3 紫。
    std::vector<ImagePoint>
        keypoints;  ///< 可选几何关键点，缺失时估计器应降级。
    DetectionKind kind{DetectionKind::kArmor};  ///< 分类编号所属模型任务域。
  };
  using DetectResults = std::vector<DetectResult>;  ///< 单帧检测集合。
  /// @brief 带来源与状态的单帧检测，空结果可表示有效的未检出。
  struct DetectionFrame {
    DataHeader header;  ///< 原图时刻、序号和相机坐标系。
    DataStatus status{DataStatus::kUnavailable};  ///< 检测是否成功执行。
    DetectResults detections;                     ///< 检测集合。
  };
  /// @brief 云台反馈，角度方向为右手系，零位与外参由标定定义。
  struct GimbalState {
    DataHeader header;                            ///< 反馈时刻，参考系为车体。
    double pitch{0}, yaw{0}, roll{0};             ///< rad。
    double pitch_rate_rps{0}, yaw_rate_rps{0};    ///< rad/s。
    DataStatus status{DataStatus::kUnavailable};  ///< 是否有效。
  };
  /// @brief 已标定的相机参数，矩阵和畸变模型由估计器解释。
  struct CameraModel {
    bool calibrated{false};  ///< 是否完成本相机标定。
    Eigen::Matrix3d intrinsics{Eigen::Matrix3d::Identity()};  ///< 像素内参。
    std::vector<double> distortion;  ///< 模型约定的畸变系数。
    Pose3D camera_in_gimbal;         ///< 相机到云台的外参。
  };
  /// @brief 目标跟踪状态。
  enum class TrackingState : std::uint8_t {
    kLost,
    kAcquiring,
    kTracking,
    kPredicting
  };
  /// @brief 同步后的观察者状态，防止历史图像配上最新位姿。
  struct ObserverState {
    DataHeader header;   ///< 参考系与曝光时刻。
    Pose3D base_pose;    ///< 车体在参考系中的姿态，含坡面俯仰横滚。
    GimbalState gimbal;  ///< 插值到曝光时刻的云台反馈。
    DataStatus status{DataStatus::kUnavailable};  ///< 同步是否有效。
  };
  /**
   * @brief 两组对向装甲板的几何估计，不表示四块板均已被实际观测。
   * @note A 组为面 0/2，B 组为面 1/3；高度差为 B 组减 A 组。
   */
  struct VehicleGeometry {
    std::array<double, 2> radii_m{};  ///< A/B 组半径，m。
    double height_difference_m{0};    ///< B-A 高度差，m。
    Eigen::Matrix3d covariance{Eigen::Matrix3d::Zero()};
    ///< 参数顺序 [r_A,r_B,delta_h]，元素单位 m²，保留交叉协方差。
    std::array<double, 3> stddev_m{};  ///< 上述协方差对角线的平方根，m。
    std::array<std::uint64_t, 2> observation_count{};  ///< A/B 有效量测数。
    std::array<bool, 3> ready{};  ///< 各参数满足观测次数及标准差门限。
    bool all_ready{false};        ///< ready 全为真；不等同于实车精度保证。
  };
  /** @brief 由整车模型生成的单面状态；坐标系、时刻继承 TargetState。 */
  struct ArmorState {
    Pose3D pose;  ///< 板中心位姿；局部 +x 指向车辆中心，+z 为参考系向上。
    Vec3d velocity{Vec3d::Zero()};  ///< 包括整车平移和绕中心转动，m/s。
    Eigen::Matrix4d covariance{Eigen::Matrix4d::Zero()};
    ///< [x,y,z,yaw] 协方差，单位依次为 m、m、m、rad 的乘积。
  };
  /**
   * @brief 11 维、两组半径/高度的四装甲板整车状态。
   * @note covariance 顺序为 [cx,vx,cy,vy,z_A,vz,theta,omega,r_A,r_B,
   * delta_h]；各维单位依次为 m,m/s,m,m/s,m,m/s,rad,rad/s,m,m,m。
   * 面索引在一次 track_id 内固定，以首次观测面为 0，逆时针每面增加 pi/2；
   * 不对应裁判系统编号。目标假定直立，四面水平法向相隔 pi/2。
   */
  struct VehicleState {
    Vec3d center_position{Vec3d::Zero()};  ///< xy 为中心，z 为 A 组板高，m。
    Vec3d linear_velocity{Vec3d::Zero()};  ///< 中心平移速度，m/s。
    double yaw_rad{0}, yaw_rate_rps{0};    ///< 面 0 内向法向及角速度。
    VehicleGeometry geometry;              ///< 几何参数及不确定度。
    Eigen::Matrix<double, 11, 11> covariance{
        Eigen::Matrix<double, 11, 11>::Zero()};  ///< 完整状态协方差。
    std::array<ArmorState, 4> armors;    ///< 含遮挡面的模型估计，不是伪量测。
    std::uint8_t observed_face_mask{0};  ///< 本帧接受量测的面，bit i 对应面 i。
    int selected_face_index{0};  ///< TargetState.pose/velocity 对应的面。
  };
  /** @brief 三板前哨站状态，坐标、时间继承 TargetState。 */
  struct OutpostState {
    Vec3d center_position{Vec3d::Zero()};  ///< 固定旋转中心，m。
    double radius_m{0}, phase_rad{0},
        angular_speed_rps{0};  ///< 几何先验与运动。
    Eigen::Matrix<double, 5, 5> covariance{Eigen::Matrix<double, 5, 5>::Zero()};
    ///< [cx,cy,z,phase,omega] 协方差，不含固定半径的标定误差。
    std::array<ArmorState, 3> armors;          ///< 当前三面，非实际检测结果。
    std::array<Vec3d, 3> predicted_positions;  ///< horizon_s 后的三面位置，m。
    double horizon_s{0};                       ///< 预测时长，s。
    unsigned observed_face_mask{0};            ///< 当前真实接受量测面位图。
    int selected_face{0};                      ///< TargetState 对应面。
  };
  /** @brief 能量机关状态，世界参考系中三维圆周与连续运动拟合。 */
  struct RuneState {
    bool large{false}, motion_ready{false};  ///< 大符标识、完整运动拟合就绪。
    Vec3d center_position{Vec3d::Zero()};    ///< R 中心，m。
    Vec3d plane_normal{Vec3d::UnitX()};      ///< 有向旋转轴，单位向量。
    double radius_m{0}, phase_rad{0}, angular_speed_rps{0};  ///< 被选扇叶运动。
    double fit_rms_rad{0};  ///< 角度域拟合误差；未就绪时可为 inf。
    double horizon_s{0};    ///< 预测时长，s。
    Vec3d predicted_position{Vec3d::Zero()};  ///< horizon_s 后靶心，m。
  };
  /// @brief 三维目标状态，用于比赛目标观测和云台跟随。
  struct TargetState {
    DataHeader header;                             ///< 估计时间和位置参考系。
    std::uint64_t track_id{0};                     ///< 会话内跟踪标识。
    Pose3D pose;                                   ///< 目标位姿。
    Vec3d velocity{Vec3d::Zero()};                 ///< 同一参考系速度，m/s。
    TrackingState tracking{TrackingState::kLost};  ///< 跟踪状态。
    double confidence{0};                          ///< [0,1]。
    Timestamp valid_until_ns{0};                   ///< 预测有效期限。
    std::optional<VehicleState> vehicle;  ///< 整车后端的扩展输出，旧后端为空。
    std::optional<OutpostState> outpost;  ///< 前哨站专用输出。
    std::optional<RuneState> rune;        ///< 大小能量机关专用输出。
    bool lidar_assisted{false};  ///< 当前估计是否依赖雷达动态航迹保持。
  };
  /** @brief 控制器向预测器请求的采样网格，包含控制时刻本身。 */
  struct TargetPredictionRequest {
    Timestamp start_ns{0};        ///< 首元素的绝对单调时间，ns。
    Timestamp step_ns{10000000};  ///< 相邻元素间隔，ns，必须为正。
    std::size_t count{1};  ///< 含首元素的样本数，[1,201]，总跨度不超过 2 s。
  };
  /** @brief 某个绝对时刻、固定参考系内的被选目标状态。 */
  struct TargetPredictionPoint {
    Timestamp stamp_ns{0};          ///< 样本绝对时间，ns。
    Pose3D pose;                    ///< 该时刻的靶位和朝向。
    Vec3d velocity{Vec3d::Zero()};  ///< 该时刻同参考系中的瞬时速度，m/s。
  };
  /**
   * @brief 预测器生成的目标状态序列，控制器只做几何变换，不重建运动模型。
   * @note header 保留估计快照的时间/参考系/来源，不能用未来样本刷新其年龄。
   * points.front() 为请求的当前控制时刻；后续点严格按请求网格排列。
   * 序列不跨 track_id、面或扇叶；超过 valid_until_ns 的尾部截断。
   * 失效、获取中或过期输出为空；消费者须检查覆盖范围，禁止补造预测点。
   */
  struct TargetPrediction {
    DataHeader header;          ///< 原始估计时刻与样本共用的参考系。
    std::uint64_t track_id{0};  ///< 整个序列的目标身份。
    TrackingState tracking{TrackingState::kLost};
    double confidence{0};                       ///< 估计快照置信度。
    Timestamp valid_until_ns{0};                ///< 整个序列的有效期限。
    std::vector<TargetPredictionPoint> points;  ///< 当前状态及模型预测状态。
    bool lidar_assisted{false};  ///< 序列是否来自雷达辅助的视觉丢失保持。
  };
  /** @brief 由设备/操作手显式选择，分类器不推断大小符工作模式。 */
  enum class AutoAimMode : std::uint8_t {
    kVehicle,
    kOutpost,
    kSmallRune,
    kLargeRune
  };
  /// @brief 单帧自瞄输入快照，标定与同步由应用层提供。
  struct AutoAimInput {
    Image image;                              ///< 当前图像。
    CameraModel camera;                       ///< 对应相机标定。
    ObserverState observer;                   ///< 曝光时刻的姿态和云台反馈。
    AutoAimMode mode{AutoAimMode::kVehicle};  ///< 本帧需输出的目标类型。
    std::vector<DynamicObstacle> lidar_obstacles;
    ///< 可选雷达动态航迹，参考系须与 observer 相同；仅用于视觉丢失辅助。
  };
  /** @brief 云台输出语义；设备后端必须按此字段选择位置环或速度环。 */
  enum class AimControlMode : std::uint8_t { kPosition, kVelocity };
  /// @brief 云台跟随解算结果，不代表驱动已经执行。
  struct AimSolution {
    DataHeader header;                ///< 生成时刻，相对车体的云台角度。
    std::uint64_t track_id{0};        ///< 对应目标。
    double yaw_rad{0}, pitch_rad{0};  ///< 标定零位下的目标参考角，rad。
    Timestamp valid_until_ns{0};      ///< 解算有效期限。
    DataStatus status{DataStatus::kUnavailable};             ///< 有效性。
    AimControlMode control_mode{AimControlMode::kPosition};  ///< 执行模式。
    double yaw_rate_rps{0}, pitch_rate_rps{0};  ///< 速度模式的指令，rad/s。
    double flight_time_s{0};      ///< 弹丸预计飞行时间，s；0 表示未做弹道解算。
    bool fire_authorized{false};  ///< 当前云台对准与预测均满足发射条件。
  };
}  // namespace pure::core
