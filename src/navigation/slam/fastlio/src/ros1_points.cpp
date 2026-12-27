// 仅 ROS 1 目标需要 PCL 字段注册，离线学习直接从 RawPoint 开始。
#include <pcl_conversions/pcl_conversions.h>

#include "preprocess.h"

namespace velodyne_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity{};
    float time{};
    uint16_t ring{};
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace velodyne_ros
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point,
                                  (float, x, x)(float, y, y)(float, z, z)(
                                      float, intensity,
                                      intensity)(float, time, time)(uint16_t,
                                                                    ring, ring))

namespace ouster_ros {
  struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity{};
    uint32_t t{};
    uint16_t reflectivity;
    uint8_t ring{};
    uint16_t ambient;
    uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };
}  // namespace ouster_ros

// clang-format off
POINT_CLOUD_REGISTER_POINT_STRUCT(ouster_ros::Point,
    (float, x, x)
    (float, y, y)
    (float, z, z)
    (float, intensity, intensity)
    // 明确使用标准库的定宽整数类型。
    (std::uint32_t, t, t)
    (std::uint16_t, reflectivity, reflectivity)
    (std::uint8_t, ring, ring)
    (std::uint16_t, ambient, ambient)
    (std::uint32_t, range, range)
)
// clang-format on
namespace fastlio {
  PointCloudXYZI::Ptr Preprocess::process(
      const livox_ros_driver::CustomMsg& msg) {
    std::vector<RawPoint> points;
    points.reserve(msg.points.size());
    for (const auto& p : msg.points) {
      points.push_back({p.x, p.y, p.z, float(p.reflectivity),
                        double(p.offset_time), p.line, p.tag});
    }
    return process(points);
  }

  PointCloudXYZI::Ptr Preprocess::process(const sensor_msgs::PointCloud2& msg) {
    std::vector<RawPoint> points;
    if (lidar_type == OUST64) {
      pcl::PointCloud<ouster_ros::Point> input;
      pcl::fromROSMsg(msg, input);
      for (const auto& p : input) {
        points.push_back({p.x, p.y, p.z, p.intensity, double(p.t), p.ring});
      }
    } else if (lidar_type == VELO16) {
      pcl::PointCloud<velodyne_ros::Point> input;
      pcl::fromROSMsg(msg, input);
      for (const auto& p : input) {
        points.push_back({p.x, p.y, p.z, p.intensity, p.time, p.ring});
      }
    } else if (lidar_type == MARSIM) {
      pcl::PointCloud<pcl::PointXYZI> input;
      pcl::fromROSMsg(msg, input);
      for (const auto& p : input) {
        points.push_back({p.x, p.y, p.z, p.intensity});
      }
    } else {
      throw std::invalid_argument("Livox 输入应使用 CustomMsg");
    }
    return process(points);
  }
}  // namespace fastlio
