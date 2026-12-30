#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>
#include <string>
#include <tf2_msgs/msg/tf_message.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace pure::ui::ros2_bridge {

  /**
   * @brief ROS 2 显示转发桥运行选项。
   * @note 仅用于将仓库现有共享内存与处理后的调试快照转发为 ROS 2 话题供 RViz2
   *       显示；不向仓库其他模块引入任何 ROS 2 依赖。
   */
  struct BridgeOptions {
    bool enable_shm{true};       ///< 是否转发驱动 POSIX 共享内存通道。
    bool enable_snapshot{true};  ///< 是否转发导航/仿真处理结果快照。
    std::string livox_shm{"/pure_nav_livox"};      ///< Livox 共享内存名称。
    std::size_t livox_capacity{1024};              ///< Livox 共享内存槽数。
    std::string hik_shm{"/pure_nav_hik"};          ///< Hik 相机共享内存名称。
    std::size_t hik_max_bytes{24U * 1024 * 1024};  ///< Hik 共享内存最大字节数。
    std::string serial_shm{"/pure_nav_serial"};    ///< 串口接收共享内存名称。
    std::size_t serial_capacity{256};              ///< 串口共享内存槽数。
    std::filesystem::path snapshot_path;           ///< 导航调试快照 JSON 路径。
    std::string default_frame{"map"};              ///< 默认固定坐标系名称。
    std::string lidar_frame{"lidar"};              ///< 原始雷达点云坐标系名称。
    std::string imu_frame{"imu"};                  ///< 原始 IMU 坐标系名称。
    std::string camera_frame{"camera"};            ///< 原始相机坐标系名称。
    int shm_poll_ms{5};                            ///< 共享内存轮询周期，ms。
    int snapshot_poll_ms{50};                      ///< 快照轮询周期，ms。
    bool help{false};                              ///< 是否仅打印帮助信息。
  };

  /**
   * @brief 将 Pure Nav 共享内存消息与处理后的导航快照转发为 ROS 2 RViz2 话题。
   * @note 本节点严格单向只读消费共享内存（不创建、不销毁生产者共享内存），并
   *       额外订阅 RViz2 的 `/goal_pose` 写入 `.goal.json` 邮箱实现点选目标。
   */
  class Ros2DisplayBridge final : public rclcpp::Node {
  public:
    /**
     * @brief 构造并初始化 ROS 2 发布者、订阅者与定时器。
     * @param[in] options 转发桥通道名称、快照路径与轮询频率配置。
     */
    explicit Ros2DisplayBridge(BridgeOptions options);

    /** @brief 停止转发并释放共享内存只读映射。 */
    ~Ros2DisplayBridge() override;

    Ros2DisplayBridge(const Ros2DisplayBridge&) = delete;
    Ros2DisplayBridge& operator=(const Ros2DisplayBridge&) = delete;

  private:
    struct ShmState;
    struct SnapshotCache;

    void pollSharedMemory();
    void pollSnapshot();
    void publishSnapshot(const SnapshotCache& cache);
    void onGoalPose(const geometry_msgs::msg::PoseStamped::SharedPtr msg);

    BridgeOptions options_;
    std::unique_ptr<ShmState> shm_;
    std::unique_ptr<SnapshotCache> cached_snapshot_;
    std::chrono::steady_clock::time_point last_heartbeat_{};

    // 共享内存原始传感器发布者
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
        pub_livox_cloud_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_livox_imu_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_hik_image_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr pub_serial_rx_;

    // 导航/仿真处理后数据发布者
    rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr pub_tf_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_map_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_mdetector_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_occupancy_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_surface_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_esdf_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_global_path_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_path_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
        pub_obstacles_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr
        pub_robot_box_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_goal_;

    // RViz2 2D Goal Pose 回写订阅者
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_;

    rclcpp::TimerBase::SharedPtr shm_timer_;
    rclcpp::TimerBase::SharedPtr snapshot_timer_;

    std::filesystem::file_time_type last_snapshot_mtime_{};
    bool has_snapshot_mtime_{false};
    std::int64_t last_published_ms_{-1};
    std::string last_session_;
    int last_frame_id_{1};
    int last_state_status_{0};
    bool last_accepts_goals_{false};
    double last_robot_z_{0.0};
    std::int64_t last_goal_id_{0};
  };

}  // namespace pure::ui::ros2_bridge
