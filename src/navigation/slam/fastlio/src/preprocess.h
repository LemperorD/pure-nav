#pragma once

#include "common_lib.h"

#ifdef FASTLIO_USE_ROS1
#include <livox_ros_driver/CustomMsg.h>
#include <sensor_msgs/PointCloud2.h>
#endif

namespace fastlio {
  /** @brief 输入点格式。MARSIM 表示整帧瞬时采样。 */
  enum LID_TYPE { AVIA = 1, VELO16, OUST64, MARSIM };
  /** @brief 标准点云中逐点时间的单位。Livox CustomMsg 固定为纳秒。 */
  enum TIME_UNIT { SEC, MS, US, NS };

  /** @brief 从驱动解码出的单点，坐标为雷达系米，offset 为相对首点的时间。 */
  struct RawPoint {
    float x{}, y{}, z{}, intensity{};
    double offset{};
    std::uint16_t ring{};
    std::uint8_t tag{};  ///< Livox 回波质量标志。
  };

  /** @brief 按原版规则过滤回波、换算时间并可选地按扫描线提取特征。 */
  class Preprocess {
  public:
    /** @brief 将原始点转换为以 curvature 保存毫秒偏移的雷达点云。
     * @throws std::invalid_argument 参数越界或时间单位无效。
     * @note 每次调用覆盖 corners，调用方须串行使用。
     */
    PointCloudXYZI::Ptr process(const std::vector<RawPoint>& points);
#ifdef FASTLIO_USE_ROS1
    /** @brief 解码 Livox 自定义消息后调用统一预处理。 */
    PointCloudXYZI::Ptr process(const livox_ros_driver::CustomMsg& msg);
    /** @brief 解码 Ouster、Velodyne 或仿真点云。 */
    PointCloudXYZI::Ptr process(const sensor_msgs::PointCloud2& msg);
#endif
    LID_TYPE lidar_type = AVIA;
    TIME_UNIT time_unit = US;
    int N_SCANS = 6;           ///< 可用线数，范围为 1 到 128。
    double SCAN_RATE = 10;     ///< 无逐点时间的旋转雷达估计频率，赫兹。
    double blind = 0.01;       ///< 排除近场点的半径，米。
    int point_filter_num = 1;  ///< 有效点抽稀步长。
    bool feature_enabled = false;
    PointCloudXYZI corners;  ///< 特征模式识别的边缘点，点面更新只消费面点。

  private:
    /** @brief 扫描线上的局部几何分类。 */
    enum Feature { Nor, Poss_Plane, Real_Plane, Edge_Jump, Edge_Plane, Wire };
    /** @brief 邻点位于当前点之前或之后。 */
    enum Surround { Prev, Next };
    /** @brief 邻点与视线的夹角或缺失类别。 */
    enum E_jump { Nr_nor, Nr_zero, Nr_180, Nr_inf, Nr_blind };
    /** @brief 单条扫描线上每个点的几何量。 */
    struct orgtype {
      double range{};  ///< 水平距离，米。
      double dista{};  ///< 与后继点的距离平方，平方米。
      double angle[2]{};
      double intersect = 2;  ///< 夹角余弦，2 代表尚未计算。
      E_jump edj[2]{Nr_nor, Nr_nor};
      Feature ftype = Nor;
    };
    /** @brief 依次分类长平面、跳变边缘、小平面，向输出追加面点和边缘点。 */
    void give_feature(const PointCloudXYZI& pl, PointCloudXYZI& surfaces);
    /** @brief 从起点扩展线段，用长宽比和点距分布判断平面。返回 1 为通过、2
     * 为盲区、0 为拒绝。 */
    int plane_judge(const PointCloudXYZI& pl, const std::vector<orgtype>& types,
                    std::size_t start, std::size_t& end, V3D& direction) const;
    /** @brief 检查突变点平滑侧的两个相邻间距，排除孤立噪点。 */
    bool edge_jump_judge(const std::vector<orgtype>& types, std::size_t i,
                         Surround side) const;
  };
}  // namespace fastlio
