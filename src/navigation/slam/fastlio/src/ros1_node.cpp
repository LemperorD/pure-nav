// 只在原版 ROS 1 依赖可用时构建。回调与滤波串行执行，不共享可变点云。
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>

#include "laserMapping.hpp"
#include "preprocess.h"

namespace fastlio {
  namespace {
    MappingConfig readConfig(ros::NodeHandle& nh) {
      MappingConfig cfg;
      nh.getParam("filter_size_surf", cfg.scan_leaf);
      nh.getParam("filter_size_map", cfg.map_leaf);
      nh.getParam("mapping/det_range", cfg.detection_range);
      nh.getParam("max_iteration", cfg.iterations);
      nh.getParam("mapping/extrinsic_est_en", cfg.estimate_extrinsics);
      // 触发边距为 1.5 倍探测距离，窗口两侧须留有移动空间。
      nh.param("cube_side_length", cfg.cube_length,
               std::max(200.0, 4 * cfg.detection_range));
      return cfg;
    }

    class Node {
    public:
      explicit Node(ros::NodeHandle& nh) : mapping_(readConfig(nh)) {
        int type = nh.param<int>("preprocess/lidar_type", AVIA);
        int unit = nh.param<int>("preprocess/timestamp_unit", US);
        if (type < AVIA || type > MARSIM || unit < SEC || unit > NS) {
          throw std::invalid_argument("雷达类型或逐点时间单位非法");
        }
        decoder_.lidar_type = static_cast<LID_TYPE>(type);
        decoder_.time_unit = static_cast<TIME_UNIT>(unit);
        nh.getParam("preprocess/blind", decoder_.blind);
        nh.getParam("preprocess/scan_line", decoder_.N_SCANS);
        nh.getParam("preprocess/scan_rate", decoder_.SCAN_RATE);
        nh.getParam("point_filter_num", decoder_.point_filter_num);
        nh.getParam("feature_extract_enable", decoder_.feature_enabled);
        nh.getParam("common/time_offset_lidar_to_imu", offset_);
        if (nh.param<bool>("common/time_sync_en", false)) {
          throw std::invalid_argument("学习版仅支持标定后的固定时间偏差");
        }
        std::vector<double> t{0, 0, 0}, r{1, 0, 0, 0, 1, 0, 0, 0, 1};
        nh.getParam("mapping/extrinsic_T", t);
        nh.getParam("mapping/extrinsic_R", r);
        if (t.size() != 3 || r.size() != 9) {
          throw std::invalid_argument("外参应含 3 个平移值和 9 个行主序旋转值");
        }
        mapping_.imu().set_extrinsic(
            Eigen::Map<const V3D>(t.data()),
            Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(
                r.data()));
        auto noise = [&](const char* key, double fallback) -> V3D {
          return V3D::Constant(nh.param<double>(key, fallback));
        };
        mapping_.imu().setNoise(
            noise("mapping/gyr_cov", 0.1), noise("mapping/acc_cov", 0.1),
            noise("mapping/b_gyr_cov", 1e-4), noise("mapping/b_acc_cov", 1e-4));
        nh.getParam("publish/path_en", path_enabled_);
        nh.getParam("publish/scan_publish_en", scan_enabled_);
        nh.getParam("publish/scan_bodyframe_pub_en", body_enabled_);
        nh.getParam("pcd_save/pcd_save_en", save_);
        nh.getParam("pcd_save/interval", interval_);
        nh.getParam("map_file_path", prefix_);
        auto topic = nh.param<std::string>("common/lid_topic", "/livox/lidar");
        if (type == AVIA) {
          scan_ = nh.subscribe(topic, 100, &Node::livox, this);
        } else {
          scan_ = nh.subscribe(topic, 100, &Node::standard, this);
        }
        imu_ = nh.subscribe(
            nh.param<std::string>("common/imu_topic", "/livox/imu"), 2000,
            &Node::imu, this);
        odometry_ = nh.advertise<nav_msgs::Odometry>("/Odometry", 10);
        path_pub_ = nh.advertise<nav_msgs::Path>("/path", 2);
        world_pub_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered",
                                                            2);
        body_pub_ = nh.advertise<sensor_msgs::PointCloud2>(
            "/cloud_registered_body", 2);
      }

      void flush() {
        if (!saved_.empty()) {
          const auto file = prefix_ + "_" + std::to_string(++file_number_)
                          + ".pcd";
          if (pcl::io::savePCDFileBinary(file, saved_) < 0) {
            throw std::runtime_error("点云保存失败 " + file);
          }
          saved_.clear();
          frames_ = 0;
        }
      }

    private:
      void imu(const sensor_msgs::Imu::ConstPtr& msg) {
        sensor_msgs::Imu::Ptr adjusted(new sensor_msgs::Imu(*msg));
        adjusted->header.stamp.fromSec(msg->header.stamp.toSec() - offset_);
        queue_.pushImu(adjusted);
        drain();
      }
      void livox(const livox_ros_driver::CustomMsg::ConstPtr& msg) {
        const double start = msg->header.stamp.toSec();
        double duration = 0;
        for (const auto& point : msg->points) {
          duration = std::max(duration, point.offset_time * 1e-9);
        }
        enqueue(start, decoder_.process(*msg), start + duration);
      }
      void standard(const sensor_msgs::PointCloud2::ConstPtr& msg) {
        enqueue(msg->header.stamp.toSec(), decoder_.process(*msg),
                std::nullopt);
      }
      void enqueue(double start, PointCloudXYZI::Ptr cloud,
                   std::optional<double> end) {
        if (!cloud->empty()) {
          queue_.pushScan(start, cloud, end);
          drain();
        }
      }
      void drain() {
        MeasureGroup packet;
        while (queue_.sync_packages(packet)) {
          if (mapping_.process(packet) != FrameStatus::Initializing) {
            ros::Time stamp;
            stamp.fromSec(packet.lidar_end_time);
            publish(stamp);
          }
        }
      }
      void publish(ros::Time stamp) {
        const auto& state = mapping_.filter().get_x();
        nav_msgs::Odometry odom;
        odom.header.stamp = stamp;
        odom.header.frame_id = "camera_init";
        odom.child_frame_id = "body";
        auto& pose = odom.pose.pose;
        pose.position.x = state.pos.x();
        pose.position.y = state.pos.y();
        pose.position.z = state.pos.z();
        const tf::Quaternion q(state.rot.x(), state.rot.y(), state.rot.z(),
                               state.rot.w());
        tf::quaternionTFToMsg(q, pose.orientation);
        // 右扰动在 IMU 系表达，先转到固定坐标系再写入 ROS 位姿协方差。
        Eigen::Matrix<double, 6, 6> transform =
            Eigen::Matrix<double, 6, 6>::Identity();
        transform.bottomRightCorner<3, 3>() = state.rot.toRotationMatrix();
        Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> covariance(
            odom.pose.covariance.data());
        covariance = transform * mapping_.filter().get_P().topLeftCorner<6, 6>()
                   * transform.transpose();
        odometry_.publish(odom);
        tf::Transform tf_pose(
            q, tf::Vector3(state.pos.x(), state.pos.y(), state.pos.z()));
        broadcaster_.sendTransform(
            tf::StampedTransform(tf_pose, stamp, "camera_init", "body"));
        if (path_enabled_ && ++poses_ % 10 == 0) {
          geometry_msgs::PoseStamped entry;
          entry.header = odom.header;
          entry.pose = pose;
          path_.header = odom.header;
          path_.poses.push_back(entry);
          path_pub_.publish(path_);
        }
        if (!scan_enabled_ && !save_) {
          return;
        }
        PointCloudXYZI cloud = mapping_.cloud();
        auto send = [&](ros::Publisher& publisher, const char* frame) {
          sensor_msgs::PointCloud2 msg;
          pcl::toROSMsg(cloud, msg);
          msg.header.stamp = stamp;
          msg.header.frame_id = frame;
          publisher.publish(msg);
        };
        for (auto& p : cloud) {
          const V3D local = p.getVector3fMap().cast<double>();
          p.getVector3fMap() =
              (state.offset_R_L_I * local + state.offset_T_L_I).cast<float>();
        }
        if (scan_enabled_ && body_enabled_) {
          send(body_pub_, "body");
        }
        for (auto& p : cloud) {
          const V3D local = p.getVector3fMap().cast<double>();
          p.getVector3fMap() = (state.rot * local + state.pos).cast<float>();
        }
        if (scan_enabled_) {
          send(world_pub_, "camera_init");
        }
        if (save_) {
          saved_ += cloud;
          if (interval_ > 0 && ++frames_ >= interval_) {
            flush();
          }
        }
      }
      LaserMapping mapping_;
      Preprocess decoder_;
      Synchronizer queue_;
      double offset_ = 0;
      bool path_enabled_ = true, scan_enabled_ = true, body_enabled_ = true,
           save_ = false;
      int interval_ = -1, frames_ = 0, file_number_ = 0, poses_ = 0;
      std::string prefix_ = "scans";
      PointCloudXYZI saved_;
      ros::Subscriber scan_, imu_;
      ros::Publisher odometry_, path_pub_, world_pub_, body_pub_;
      tf::TransformBroadcaster broadcaster_;
      nav_msgs::Path path_;
    };
  }  // namespace
}  // namespace fastlio

int main(int argc, char** argv) {
  ros::init(argc, argv, "fastlio_learning");
  ros::NodeHandle nh;
  try {
    fastlio::Node node(nh);
    ros::spin();
    node.flush();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
  return 0;
}
