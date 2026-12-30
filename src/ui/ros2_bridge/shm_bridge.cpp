#include "shm_bridge.hpp"

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <vector>

#ifdef PURE_NAV_ROS2_BRIDGE_USE_QT_JSON
#include <QByteArray>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#endif

#ifdef PURE_NAV_ROS2_BRIDGE_WITH_DRIVER_SHM
#include "hik_driver/hik_shared_memory.hpp"
#include "livox_driver/livox_types.hpp"
#include "serial_driver.hpp"
#include "shared_ring_buffer.hpp"
#endif

#include "log/log.hpp"

namespace pure::ui::ros2_bridge {
  namespace {
    using SteadyClock = std::chrono::steady_clock;

    constexpr std::size_t kMaxShmBatch = 512;
    constexpr std::size_t kMaxAssemblerPoints = 200000;

    struct Vec3 {
      double x{0.0};
      double y{0.0};
      double z{0.0};
    };

    struct Quat {
      double x{0.0};
      double y{0.0};
      double z{0.0};
      double w{1.0};
    };

    struct ObstacleData {
      std::uint64_t id{0};
      Vec3 pos{};
      Vec3 vel{};
      double radius{0.35};
      std::string source;
    };

    struct FramePoseData {
      std::string name;
      Vec3 pos{};
      Quat rot{};
    };

    struct ParsedSnapshot {
      bool valid{false};
      std::int64_t published_ms{0};
      int state_status{0};
      int state_frame{1};
      std::string session;
      bool accepts_goals{false};
      Vec3 pos{};
      Quat rot{};
      Vec3 vel{};
      double robot_l{0.60};
      double robot_w{0.55};
      double robot_h{0.50};
      int goal_task{0};
      Vec3 goal_target{};
      int global_status{0};
      int local_status{0};
      std::vector<Vec3> map_pts;
      std::vector<Vec3> scan_pts;
      std::vector<Vec3> mdetector_pts;
      std::vector<Vec3> occupancy_pts;
      std::vector<Vec3> surface_pts;
      std::vector<float> surface_types;
      std::vector<Vec3> esdf_pts;
      std::vector<float> esdf_dists;
      std::vector<Vec3> global_route;
      std::vector<Vec3> local_traj;
      std::vector<ObstacleData> obstacles;
      std::vector<FramePoseData> frames;
    };

    const char* frameNameFromId(int id, const std::string& fallback) {
      switch (id) {
        case 1:
          return "map";
        case 2:
          return "odom";
        case 3:
          return "base_footprint";
        case 4:
          return "lidar";
        case 5:
          return "camera";
        case 6:
          return "gimbal";
        case 7:
          return "imu";
        default:
          return fallback.c_str();
      }
    }

    sensor_msgs::msg::PointCloud2 makeXyzCloud(const std::vector<Vec3>& points,
                                               const std::string& frame_id,
                                               const rclcpp::Time& stamp) {
      sensor_msgs::msg::PointCloud2 msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = frame_id;
      msg.height = 1;
      msg.width = static_cast<std::uint32_t>(points.size());
      msg.is_bigendian = false;
      msg.is_dense = true;
      msg.point_step = 12;
      msg.row_step = msg.point_step * msg.width;

      msg.fields.resize(3);
      const std::array<const char*, 3> names = {"x", "y", "z"};
      for (std::size_t i = 0; i < 3; ++i) {
        msg.fields[i].name = names[i];
        msg.fields[i].offset = static_cast<std::uint32_t>(i * 4);
        msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
        msg.fields[i].count = 1;
      }

      msg.data.resize(static_cast<std::size_t>(msg.row_step));
      auto* dst = msg.data.data();
      for (std::size_t i = 0; i < points.size(); ++i) {
        const float xyz[3] = {static_cast<float>(points[i].x),
                              static_cast<float>(points[i].y),
                              static_cast<float>(points[i].z)};
        std::memcpy(dst + i * 12, xyz, 12);
      }
      return msg;
    }

    sensor_msgs::msg::PointCloud2 makeXyziCloud(
        const std::vector<Vec3>& points, const std::vector<float>& intensities,
        const std::string& frame_id, const rclcpp::Time& stamp) {
      sensor_msgs::msg::PointCloud2 msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = frame_id;
      msg.height = 1;
      msg.width = static_cast<std::uint32_t>(points.size());
      msg.is_bigendian = false;
      msg.is_dense = true;
      msg.point_step = 16;
      msg.row_step = msg.point_step * msg.width;

      msg.fields.resize(4);
      const std::array<const char*, 4> names = {"x", "y", "z", "intensity"};
      for (std::size_t i = 0; i < 4; ++i) {
        msg.fields[i].name = names[i];
        msg.fields[i].offset = static_cast<std::uint32_t>(i * 4);
        msg.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
        msg.fields[i].count = 1;
      }

      msg.data.resize(static_cast<std::size_t>(msg.row_step));
      auto* dst = msg.data.data();
      for (std::size_t i = 0; i < points.size(); ++i) {
        const float xyzi[4] = {static_cast<float>(points[i].x),
                               static_cast<float>(points[i].y),
                               static_cast<float>(points[i].z),
                               i < intensities.size() ? intensities[i] : 0.0f};
        std::memcpy(dst + i * 16, xyzi, 16);
      }
      return msg;
    }

    nav_msgs::msg::Path makePathMsg(const std::vector<Vec3>& points,
                                    const std::string& frame_id,
                                    const rclcpp::Time& stamp) {
      nav_msgs::msg::Path msg;
      msg.header.stamp = stamp;
      msg.header.frame_id = frame_id;
      msg.poses.reserve(points.size());
      for (const auto& pt : points) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg.header;
        pose.pose.position.x = pt.x;
        pose.pose.position.y = pt.y;
        pose.pose.position.z = pt.z;
        pose.pose.orientation.w = 1.0;
        msg.poses.push_back(std::move(pose));
      }
      return msg;
    }

    bool writeAtomicJson(const std::filesystem::path& target,
                         const std::string& payload) {
      if (!target.parent_path().empty()) {
        std::filesystem::create_directories(target.parent_path());
      }
      const auto tmp = target.string() + ".tmp." + std::to_string(::getpid());
      std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
      if (!out) {
        return false;
      }
      out << payload;
      out.flush();
      if (!out) {
        return false;
      }
      out.close();
      std::error_code ec;
      std::filesystem::rename(tmp, target, ec);
      return !ec;
    }

#ifdef PURE_NAV_ROS2_BRIDGE_USE_QT_JSON
    bool parseJsonVec3(const QJsonValue& val, Vec3& out) {
      if (!val.isArray()) {
        return false;
      }
      const auto arr = val.toArray();
      if (arr.size() != 3) {
        return false;
      }
      const double x = arr[0].toDouble(
          std::numeric_limits<double>::quiet_NaN());
      const double y = arr[1].toDouble(
          std::numeric_limits<double>::quiet_NaN());
      const double z = arr[2].toDouble(
          std::numeric_limits<double>::quiet_NaN());
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return false;
      }
      out = {x, y, z};
      return true;
    }

    bool parseJsonQuat(const QJsonValue& val, Quat& out) {
      if (!val.isArray()) {
        return false;
      }
      const auto arr = val.toArray();
      if (arr.size() != 4) {
        return false;
      }
      const double x = arr[0].toDouble(0.0);
      const double y = arr[1].toDouble(0.0);
      const double z = arr[2].toDouble(0.0);
      const double w = arr[3].toDouble(1.0);
      const double norm = std::sqrt(x * x + y * y + z * z + w * w);
      if (!std::isfinite(norm) || norm < 1e-6) {
        return false;
      }
      out = {x / norm, y / norm, z / norm, w / norm};
      return true;
    }

    void parseJsonPoints(const QJsonObject& obj, std::vector<Vec3>& out) {
      out.clear();
      const auto arr = obj.value("points").toArray();
      out.reserve(static_cast<std::size_t>(arr.size()));
      Vec3 pt;
      for (const auto& item : arr) {
        if (parseJsonVec3(item, pt)) {
          out.push_back(pt);
        }
      }
    }

    bool parseSnapshotFile(const std::filesystem::path& path,
                           ParsedSnapshot& out) {
      QFile file(QString::fromStdString(path.string()));
      if (!file.open(QIODevice::ReadOnly)) {
        return false;
      }
      const qint64 size = file.size();
      if (size <= 0 || size > 16 * 1024 * 1024) {
        return false;
      }
      const QByteArray bytes = file.readAll();
      QJsonParseError err{};
      const QJsonDocument doc = QJsonDocument::fromJson(bytes, &err);
      if (err.error != QJsonParseError::NoError || !doc.isObject()) {
        return false;
      }
      const QJsonObject root = doc.object();
      if (root.value("version").toInt(0) != 1) {
        return false;
      }
      const QJsonObject state = root.value("state").toObject();
      if (!parseJsonVec3(state.value("position"), out.pos)
          || !parseJsonQuat(state.value("orientation"), out.rot)) {
        return false;
      }
      parseJsonVec3(state.value("velocity"), out.vel);
      out.published_ms = static_cast<std::int64_t>(
          root.value("published_ms").toDouble(0.0));
      out.state_status = state.value("status").toInt(0);
      out.state_frame = state.value("frame").toInt(1);
      out.session = state.value("session").toString().toStdString();
      out.accepts_goals = root.value("accepts_goals").toBool(false);

      if (root.value("robot_footprint").isObject()) {
        const auto fp = root.value("robot_footprint").toObject();
        out.robot_l = fp.value("length_m").toDouble(0.60);
        out.robot_w = fp.value("width_m").toDouble(0.55);
        out.robot_h = fp.value("height_m").toDouble(0.50);
      }
      if (root.value("goal").isObject()) {
        const auto g = root.value("goal").toObject();
        out.goal_task = g.value("task").toInt(0);
        parseJsonVec3(g.value("target"), out.goal_target);
      }

      parseJsonPoints(root.value("map").toObject(), out.map_pts);
      parseJsonPoints(root.value("scan").toObject(), out.scan_pts);
      parseJsonPoints(root.value("m_detector_points").toObject(),
                      out.mdetector_pts);
      parseJsonPoints(root.value("occupancy").toObject(), out.occupancy_pts);

      if (root.value("surface").isObject()) {
        const auto surf = root.value("surface").toObject();
        parseJsonPoints(surf, out.surface_pts);
        const auto types = surf.value("types").toArray();
        out.surface_types.reserve(static_cast<std::size_t>(types.size()));
        for (const auto& t : types) {
          out.surface_types.push_back(static_cast<float>(t.toInt(0)));
        }
      }
      if (root.value("esdf").isObject()) {
        const auto esdf = root.value("esdf").toObject();
        parseJsonPoints(esdf, out.esdf_pts);
        const auto dists = esdf.value("distances_m").toArray();
        out.esdf_dists.reserve(static_cast<std::size_t>(dists.size()));
        for (const auto& d : dists) {
          out.esdf_dists.push_back(static_cast<float>(d.toDouble(0.0)));
        }
      }
      if (root.value("global_route").isObject()) {
        const auto gr = root.value("global_route").toObject();
        out.global_status = gr.value("status").toInt(0);
        parseJsonPoints(gr, out.global_route);
      }
      if (root.value("trajectory").isObject()) {
        const auto tr = root.value("trajectory").toObject();
        out.local_status = tr.value("status").toInt(0);
        parseJsonPoints(tr, out.local_traj);
      }
      for (const auto& item : root.value("dynamic_obstacles").toArray()) {
        const auto obj = item.toObject();
        ObstacleData obs;
        if (!parseJsonVec3(obj.value("position"), obs.pos)) {
          continue;
        }
        parseJsonVec3(obj.value("velocity"), obs.vel);
        obs.id = static_cast<std::uint64_t>(obj.value("id").toDouble(0.0));
        obs.radius = obj.value("radius_m").toDouble(0.35);
        obs.source = obj.value("source").toString().toStdString();
        out.obstacles.push_back(std::move(obs));
      }
      for (const auto& item : root.value("frames").toArray()) {
        const auto obj = item.toObject();
        FramePoseData fp;
        if (!parseJsonVec3(obj.value("position"), fp.pos)
            || !parseJsonQuat(obj.value("orientation"), fp.rot)) {
          continue;
        }
        fp.name = obj.value("name").toString().toStdString();
        out.frames.push_back(std::move(fp));
      }
      out.valid = true;
      return true;
    }
#else
    bool parseYamlVec3(const YAML::Node& node, Vec3& out) {
      if (!node || !node.IsSequence() || node.size() != 3) {
        return false;
      }
      const double x = node[0].as<double>(
          std::numeric_limits<double>::quiet_NaN());
      const double y = node[1].as<double>(
          std::numeric_limits<double>::quiet_NaN());
      const double z = node[2].as<double>(
          std::numeric_limits<double>::quiet_NaN());
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return false;
      }
      out = {x, y, z};
      return true;
    }

    bool parseYamlQuat(const YAML::Node& node, Quat& out) {
      if (!node || !node.IsSequence() || node.size() != 4) {
        return false;
      }
      const double x = node[0].as<double>(0.0);
      const double y = node[1].as<double>(0.0);
      const double z = node[2].as<double>(0.0);
      const double w = node[3].as<double>(1.0);
      const double norm = std::sqrt(x * x + y * y + z * z + w * w);
      if (!std::isfinite(norm) || norm < 1e-6) {
        return false;
      }
      out = {x / norm, y / norm, z / norm, w / norm};
      return true;
    }

    void parseYamlPoints(const YAML::Node& node, std::vector<Vec3>& out) {
      out.clear();
      if (!node || !node["points"] || !node["points"].IsSequence()) {
        return;
      }
      out.reserve(node["points"].size());
      Vec3 pt;
      for (const auto& item : node["points"]) {
        if (parseYamlVec3(item, pt)) {
          out.push_back(pt);
        }
      }
    }

    bool parseSnapshotFile(const std::filesystem::path& path,
                           ParsedSnapshot& out) {
      std::ifstream file(path, std::ios::binary);
      if (!file) {
        return false;
      }
      const auto root = YAML::Load(file);
      if (!root || root["version"].as<int>(0) != 1) {
        return false;
      }
      const auto state = root["state"];
      if (!state || !parseYamlVec3(state["position"], out.pos)
          || !parseYamlQuat(state["orientation"], out.rot)) {
        return false;
      }
      parseYamlVec3(state["velocity"], out.vel);
      out.published_ms = root["published_ms"].as<std::int64_t>(0);
      out.state_status = state["status"].as<int>(0);
      out.state_frame = state["frame"].as<int>(1);
      out.session = state["session"].as<std::string>("");
      out.accepts_goals = root["accepts_goals"].as<bool>(false);
      parseYamlPoints(root["map"], out.map_pts);
      parseYamlPoints(root["scan"], out.scan_pts);
      parseYamlPoints(root["m_detector_points"], out.mdetector_pts);
      parseYamlPoints(root["occupancy"], out.occupancy_pts);
      if (const auto gr = root["global_route"]) {
        out.global_status = gr["status"].as<int>(0);
        parseYamlPoints(gr, out.global_route);
      }
      if (const auto tr = root["trajectory"]) {
        out.local_status = tr["status"].as<int>(0);
        parseYamlPoints(tr, out.local_traj);
      }
      out.valid = true;
      return true;
    }
#endif
  }  // namespace

  struct Ros2DisplayBridge::ShmState {
#ifdef PURE_NAV_ROS2_BRIDGE_WITH_DRIVER_SHM
    std::unique_ptr<common::SharedRingBuffer<driver::LivoxMessage>> livox_ring;
    driver::FrameAssembler assembler;
    std::uint64_t livox_frames{0};
    SteadyClock::time_point livox_retry{};

    std::unique_ptr<driver::HikSharedMemory> hik_shm;
    driver::HikFrame hik_frame;
    SteadyClock::time_point hik_retry{};

    std::unique_ptr<common::SharedRingBuffer<driver::SerialMessage>>
        serial_ring;
    SteadyClock::time_point serial_retry{};
#endif
  };

  struct Ros2DisplayBridge::SnapshotCache {
    ParsedSnapshot snapshot;
  };

  Ros2DisplayBridge::Ros2DisplayBridge(BridgeOptions options)
      : rclcpp::Node("pure_nav_ros2_bridge"),
        options_(std::move(options)),
        shm_(std::make_unique<ShmState>()),
        cached_snapshot_(std::make_unique<SnapshotCache>()) {
    const auto sensor_qos = rclcpp::SensorDataQoS();
    const auto default_qos = rclcpp::QoS(rclcpp::KeepLast(10));

    if (options_.enable_shm) {
      pub_livox_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/livox/points", sensor_qos);
      pub_livox_imu_ = create_publisher<sensor_msgs::msg::Imu>(
          "/pure_nav/livox/imu", sensor_qos);
      pub_hik_image_ = create_publisher<sensor_msgs::msg::Image>(
          "/pure_nav/camera/image_raw", sensor_qos);
      pub_serial_rx_ = create_publisher<std_msgs::msg::UInt8MultiArray>(
          "/pure_nav/serial/rx", default_qos);
      shm_timer_ = create_wall_timer(
          std::chrono::milliseconds(std::max(1, options_.shm_poll_ms)),
          [this] { pollSharedMemory(); });
    }

    if (options_.enable_snapshot) {
      pub_tf_ = create_publisher<tf2_msgs::msg::TFMessage>("/tf", default_qos);
      pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("/pure_nav/odom",
                                                            default_qos);
      pub_map_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/map", default_qos);
      pub_scan_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/scan", sensor_qos);
      pub_mdetector_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/m_detector_points", sensor_qos);
      pub_occupancy_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/occupancy", default_qos);
      pub_surface_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/surface", default_qos);
      pub_esdf_ = create_publisher<sensor_msgs::msg::PointCloud2>(
          "/pure_nav/esdf", default_qos);
      pub_global_path_ = create_publisher<nav_msgs::msg::Path>(
          "/pure_nav/global_path", default_qos);
      pub_local_path_ = create_publisher<nav_msgs::msg::Path>(
          "/pure_nav/local_trajectory", default_qos);
      pub_obstacles_ = create_publisher<visualization_msgs::msg::MarkerArray>(
          "/pure_nav/dynamic_obstacles", default_qos);
      pub_robot_box_ = create_publisher<visualization_msgs::msg::Marker>(
          "/pure_nav/robot_footprint", default_qos);
      pub_goal_ = create_publisher<geometry_msgs::msg::PoseStamped>(
          "/pure_nav/goal", default_qos);

      sub_goal_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          "/goal_pose", default_qos,
          [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            onGoalPose(msg);
          });

      snapshot_timer_ = create_wall_timer(
          std::chrono::milliseconds(std::max(10, options_.snapshot_poll_ms)),
          [this] { pollSnapshot(); });
    }

    PN_LOG_INFO(
        "ros2_bridge", "started (shm=", options_.enable_shm ? "on" : "off",
        ", snapshot=",
        options_.enable_snapshot ? options_.snapshot_path.string() : "off",
        ")");
  }

  Ros2DisplayBridge::~Ros2DisplayBridge() = default;

  void Ros2DisplayBridge::pollSharedMemory() {
#ifdef PURE_NAV_ROS2_BRIDGE_WITH_DRIVER_SHM
    const auto now_steady = SteadyClock::now();
    const auto stamp = this->now();

    // 1. 转发 Livox 共享内存（点云组帧 + SI IMU）
    if (!shm_->livox_ring && now_steady >= shm_->livox_retry) {
      shm_->livox_retry = now_steady + std::chrono::milliseconds(500);
      try {
        shm_->livox_ring =
            std::make_unique<common::SharedRingBuffer<driver::LivoxMessage>>(
                options_.livox_shm, options_.livox_capacity, false);
        shm_->assembler.reset();
        PN_LOG_INFO("ros2_bridge", "attached Livox SHM ", options_.livox_shm);
      } catch (const std::exception&) {
        // 驱动尚未启动时静默等待下一次重试。
      }
    }
    if (shm_->livox_ring) {
      for (std::size_t i = 0; i < kMaxShmBatch; ++i) {
        driver::LivoxMessage msg;
        std::uint64_t missed = 0;
        if (!shm_->livox_ring->read(msg, &missed)) {
          break;
        }
        if (missed != 0) {
          shm_->assembler.reset();
        }
        if (msg.kind == driver::LivoxMessageKind::kPointPacket) {
          const auto& pkt = msg.packet;
          const auto pt_size = driver::livoxPointSize(pkt.data_type);
          if (!pt_size || pkt.data_type == driver::kDataTypeImu || !pkt.dot_num
              || pkt.data_len > sizeof(pkt.payload)
              || static_cast<std::size_t>(pkt.dot_num) * pt_size
                     != pkt.data_len) {
            shm_->assembler.reset();
            continue;
          }
          if (shm_->assembler.currentPointNum() + pkt.dot_num
              > kMaxAssemblerPoints) {
            shm_->assembler.reset();
          }
          driver::PointCloudFrame frame;
          bool ready = shm_->assembler.push(pkt, frame);
          if (!ready && shm_->livox_frames == 0) {
            driver::decodePointPacket(pkt, frame);
            ready = !frame.empty();
          }
          if (ready && !frame.empty()) {
            ++shm_->livox_frames;
            sensor_msgs::msg::PointCloud2 cloud;
            cloud.header.stamp = stamp;
            cloud.header.frame_id = options_.lidar_frame;
            cloud.height = 1;
            cloud.width = static_cast<std::uint32_t>(frame.points.size());
            cloud.is_bigendian = false;
            cloud.is_dense = true;
            cloud.point_step = 20;
            cloud.row_step = cloud.point_step * cloud.width;
            cloud.fields.resize(5);
            const std::array<const char*, 4> fnames = {"x", "y", "z",
                                                       "intensity"};
            for (std::size_t f = 0; f < 4; ++f) {
              cloud.fields[f].name = fnames[f];
              cloud.fields[f].offset = static_cast<std::uint32_t>(f * 4);
              cloud.fields[f].datatype = sensor_msgs::msg::PointField::FLOAT32;
              cloud.fields[f].count = 1;
            }
            cloud.fields[4].name = "tag";
            cloud.fields[4].offset = 16;
            cloud.fields[4].datatype = sensor_msgs::msg::PointField::UINT8;
            cloud.fields[4].count = 1;
            cloud.data.resize(static_cast<std::size_t>(cloud.row_step));
            for (std::size_t idx = 0; idx < frame.points.size(); ++idx) {
              const auto& p = frame.points[idx];
              auto* dst = cloud.data.data() + idx * 20;
              const float vals[4] = {p.x, p.y, p.z, p.intensity};
              std::memcpy(dst, vals, 16);
              dst[16] = p.tag;
              dst[17] = dst[18] = dst[19] = 0;
            }
            pub_livox_cloud_->publish(cloud);
          }
        } else if (msg.kind == driver::LivoxMessageKind::kImuSample) {
          const auto& s = msg.imu;
          if (std::isfinite(s.acc_x) && std::isfinite(s.acc_y)
              && std::isfinite(s.acc_z) && std::isfinite(s.gyro_x)
              && std::isfinite(s.gyro_y) && std::isfinite(s.gyro_z)) {
            sensor_msgs::msg::Imu imu_msg;
            imu_msg.header.stamp = stamp;
            imu_msg.header.frame_id = options_.imu_frame;
            imu_msg.orientation_covariance[0] = -1.0;
            imu_msg.linear_acceleration.x = s.acc_x;
            imu_msg.linear_acceleration.y = s.acc_y;
            imu_msg.linear_acceleration.z = s.acc_z;
            imu_msg.angular_velocity.x = s.gyro_x;
            imu_msg.angular_velocity.y = s.gyro_y;
            imu_msg.angular_velocity.z = s.gyro_z;
            pub_livox_imu_->publish(imu_msg);
          }
        }
      }
    }

    // 2. 转发 Hik 相机共享内存（RGB8 完整帧）
    if (!shm_->hik_shm && now_steady >= shm_->hik_retry) {
      shm_->hik_retry = now_steady + std::chrono::milliseconds(500);
      try {
        shm_->hik_shm = std::make_unique<driver::HikSharedMemory>(
            options_.hik_shm, options_.hik_max_bytes, false);
        PN_LOG_INFO("ros2_bridge", "attached Hik SHM ", options_.hik_shm);
      } catch (const std::exception&) {
      }
    }
    if (shm_->hik_shm) {
      std::uint64_t missed = 0;
      try {
        if (shm_->hik_shm->read(shm_->hik_frame, &missed)) {
          sensor_msgs::msg::Image img;
          img.header.stamp = stamp;
          img.header.frame_id = options_.camera_frame;
          img.width = shm_->hik_frame.info.width;
          img.height = shm_->hik_frame.info.height;
          img.encoding = "rgb8";
          img.is_bigendian = 0;
          img.step = shm_->hik_frame.info.stride;
          img.data = shm_->hik_frame.pixels;
          pub_hik_image_->publish(img);
        }
      } catch (const std::exception&) {
      }
    }

    // 3. 转发串口接收共享内存（仅在有订阅者时搬运字节）
    if (!shm_->serial_ring && now_steady >= shm_->serial_retry) {
      shm_->serial_retry = now_steady + std::chrono::milliseconds(500);
      try {
        shm_->serial_ring =
            std::make_unique<common::SharedRingBuffer<driver::SerialMessage>>(
                options_.serial_shm, options_.serial_capacity, false);
        PN_LOG_INFO("ros2_bridge", "attached Serial SHM ", options_.serial_shm);
      } catch (const std::exception&) {
      }
    }
    if (shm_->serial_ring) {
      for (std::size_t i = 0; i < 64; ++i) {
        driver::SerialMessage smsg;
        std::uint64_t missed = 0;
        if (!shm_->serial_ring->read(smsg, &missed)) {
          break;
        }
        if (pub_serial_rx_->get_subscription_count() > 0 && smsg.size > 0
            && smsg.size <= smsg.bytes.size()) {
          std_msgs::msg::UInt8MultiArray raw;
          raw.data.assign(smsg.bytes.begin(), smsg.bytes.begin() + smsg.size);
          pub_serial_rx_->publish(raw);
        }
      }
    }
#endif
  }

  void Ros2DisplayBridge::pollSnapshot() {
    if (options_.snapshot_path.empty()) {
      return;
    }
    const auto now_steady = SteadyClock::now();
    std::error_code ec;
    const auto mtime = std::filesystem::last_write_time(options_.snapshot_path,
                                                        ec);
    if (ec) {
      return;
    }
    if (has_snapshot_mtime_ && mtime == last_snapshot_mtime_) {
      // 快照未更新时按 1 Hz 广播缓存帧，确保后打开的 RViz2 也能立刻看到 TF
      // 与图层。
      if (cached_snapshot_->snapshot.valid
          && now_steady - last_heartbeat_ >= std::chrono::seconds(1)) {
        last_heartbeat_ = now_steady;
        publishSnapshot(*cached_snapshot_);
      }
      return;
    }

    ParsedSnapshot snap;
    if (!parseSnapshotFile(options_.snapshot_path, snap) || !snap.valid) {
      return;
    }
    last_snapshot_mtime_ = mtime;
    has_snapshot_mtime_ = true;
    if (snap.published_ms == last_published_ms_) {
      if (cached_snapshot_->snapshot.valid
          && now_steady - last_heartbeat_ >= std::chrono::seconds(1)) {
        last_heartbeat_ = now_steady;
        publishSnapshot(*cached_snapshot_);
      }
      return;
    }
    last_published_ms_ = snap.published_ms;
    last_session_ = snap.session;
    last_frame_id_ = snap.state_frame;
    last_state_status_ = snap.state_status;
    last_accepts_goals_ = snap.accepts_goals;
    last_robot_z_ = snap.pos.z;
    cached_snapshot_->snapshot = std::move(snap);
    last_heartbeat_ = now_steady;
    publishSnapshot(*cached_snapshot_);
  }

  void Ros2DisplayBridge::publishSnapshot(const SnapshotCache& cache) {
    const auto& snap = cache.snapshot;
    const auto stamp = this->now();
    const std::string world_frame = frameNameFromId(snap.state_frame,
                                                    options_.default_frame);

    // 1. 发布 TF 树（世界系 -> base_footprint + 快照中全部子坐标系）
    tf2_msgs::msg::TFMessage tf_msg;
    {
      geometry_msgs::msg::TransformStamped base_tf;
      base_tf.header.stamp = stamp;
      base_tf.header.frame_id = world_frame;
      base_tf.child_frame_id = "base_footprint";
      base_tf.transform.translation.x = snap.pos.x;
      base_tf.transform.translation.y = snap.pos.y;
      base_tf.transform.translation.z = snap.pos.z;
      base_tf.transform.rotation.x = snap.rot.x;
      base_tf.transform.rotation.y = snap.rot.y;
      base_tf.transform.rotation.z = snap.rot.z;
      base_tf.transform.rotation.w = snap.rot.w;
      tf_msg.transforms.push_back(std::move(base_tf));
    }
    for (const auto& f : snap.frames) {
      if (f.name.empty() || f.name == world_frame
          || f.name == "base_footprint") {
        continue;
      }
      geometry_msgs::msg::TransformStamped item;
      item.header.stamp = stamp;
      item.header.frame_id = world_frame;
      item.child_frame_id = f.name;
      item.transform.translation.x = f.pos.x;
      item.transform.translation.y = f.pos.y;
      item.transform.translation.z = f.pos.z;
      item.transform.rotation.x = f.rot.x;
      item.transform.rotation.y = f.rot.y;
      item.transform.rotation.z = f.rot.z;
      item.transform.rotation.w = f.rot.w;
      tf_msg.transforms.push_back(std::move(item));
    }
    pub_tf_->publish(tf_msg);

    // 2. 里程计与车体三维包络
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame;
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = snap.pos.x;
    odom.pose.pose.position.y = snap.pos.y;
    odom.pose.pose.position.z = snap.pos.z;
    odom.pose.pose.orientation.x = snap.rot.x;
    odom.pose.pose.orientation.y = snap.rot.y;
    odom.pose.pose.orientation.z = snap.rot.z;
    odom.pose.pose.orientation.w = snap.rot.w;
    odom.twist.twist.linear.x = snap.vel.x;
    odom.twist.twist.linear.y = snap.vel.y;
    odom.twist.twist.linear.z = snap.vel.z;
    pub_odom_->publish(odom);

    visualization_msgs::msg::Marker robot_box;
    robot_box.header.stamp = stamp;
    robot_box.header.frame_id = world_frame;
    robot_box.ns = "robot_footprint";
    robot_box.id = 0;
    robot_box.type = visualization_msgs::msg::Marker::CUBE;
    robot_box.action = visualization_msgs::msg::Marker::ADD;
    robot_box.pose.position.x = snap.pos.x;
    robot_box.pose.position.y = snap.pos.y;
    robot_box.pose.position.z = snap.pos.z + snap.robot_h * 0.5;
    robot_box.pose.orientation.x = snap.rot.x;
    robot_box.pose.orientation.y = snap.rot.y;
    robot_box.pose.orientation.z = snap.rot.z;
    robot_box.pose.orientation.w = snap.rot.w;
    robot_box.scale.x = snap.robot_l;
    robot_box.scale.y = snap.robot_w;
    robot_box.scale.z = snap.robot_h;
    robot_box.color.r = 0.22f;
    robot_box.color.g = 0.74f;
    robot_box.color.b = 0.97f;
    robot_box.color.a = 0.45f;
    pub_robot_box_->publish(robot_box);

    // 3. 点云地图、实时扫描、M-Detector 前景点、占据、地形、ESDF
    if (!snap.map_pts.empty()) {
      pub_map_->publish(makeXyzCloud(snap.map_pts, world_frame, stamp));
    }
    if (!snap.scan_pts.empty()) {
      pub_scan_->publish(makeXyzCloud(snap.scan_pts, world_frame, stamp));
    }
    pub_mdetector_->publish(
        makeXyzCloud(snap.mdetector_pts, world_frame, stamp));
    if (!snap.occupancy_pts.empty()) {
      pub_occupancy_->publish(
          makeXyzCloud(snap.occupancy_pts, world_frame, stamp));
    }
    if (!snap.surface_pts.empty()) {
      pub_surface_->publish(makeXyziCloud(snap.surface_pts, snap.surface_types,
                                          world_frame, stamp));
    }
    if (!snap.esdf_pts.empty()) {
      pub_esdf_->publish(
          makeXyziCloud(snap.esdf_pts, snap.esdf_dists, world_frame, stamp));
    }

    // 4. 全局路径与局部轨迹
    pub_global_path_->publish(makePathMsg(
        snap.global_status == 1 ? snap.global_route : std::vector<Vec3>{},
        world_frame, stamp));
    pub_local_path_->publish(makePathMsg(
        snap.local_status == 1 ? snap.local_traj : std::vector<Vec3>{},
        world_frame, stamp));

    // 5. 动态障碍物（圆柱 + 速度矢量箭头 + ID/速度文字）
    visualization_msgs::msg::MarkerArray obs_array;
    {
      visualization_msgs::msg::Marker clear_all;
      clear_all.action = visualization_msgs::msg::Marker::DELETEALL;
      obs_array.markers.push_back(std::move(clear_all));
    }
    int mid = 1;
    for (const auto& obs : snap.obstacles) {
      const double r = std::max(0.15, obs.radius);
      const double speed = std::sqrt(obs.vel.x * obs.vel.x
                                     + obs.vel.y * obs.vel.y);
      const bool from_mdet = obs.source == "hybrid"
                          || obs.source == "m_detector";

      visualization_msgs::msg::Marker cyl;
      cyl.header.stamp = stamp;
      cyl.header.frame_id = world_frame;
      cyl.ns = "dynamic_obstacles";
      cyl.id = mid++;
      cyl.type = visualization_msgs::msg::Marker::CYLINDER;
      cyl.action = visualization_msgs::msg::Marker::ADD;
      cyl.pose.position.x = obs.pos.x;
      cyl.pose.position.y = obs.pos.y;
      cyl.pose.position.z = obs.pos.z + 0.35;
      cyl.pose.orientation.w = 1.0;
      cyl.scale.x = r * 2.0;
      cyl.scale.y = r * 2.0;
      cyl.scale.z = 0.70;
      cyl.color.r = from_mdet ? 0.96f : 0.98f;
      cyl.color.g = from_mdet ? 0.25f : 0.56f;
      cyl.color.b = from_mdet ? 0.62f : 0.20f;
      cyl.color.a = 0.68f;
      obs_array.markers.push_back(std::move(cyl));

      if (speed > 0.08) {
        visualization_msgs::msg::Marker arrow;
        arrow.header.stamp = stamp;
        arrow.header.frame_id = world_frame;
        arrow.ns = "dynamic_velocity";
        arrow.id = mid++;
        arrow.type = visualization_msgs::msg::Marker::ARROW;
        arrow.action = visualization_msgs::msg::Marker::ADD;
        geometry_msgs::msg::Point p0, p1;
        p0.x = obs.pos.x;
        p0.y = obs.pos.y;
        p0.z = obs.pos.z + 0.45;
        p1.x = obs.pos.x + obs.vel.x * 0.8;
        p1.y = obs.pos.y + obs.vel.y * 0.8;
        p1.z = obs.pos.z + 0.45;
        arrow.points = {p0, p1};
        arrow.scale.x = 0.05;
        arrow.scale.y = 0.11;
        arrow.scale.z = 0.14;
        arrow.color.r = 1.0f;
        arrow.color.g = 0.85f;
        arrow.color.b = 0.24f;
        arrow.color.a = 0.95f;
        obs_array.markers.push_back(std::move(arrow));
      }

      visualization_msgs::msg::Marker label;
      label.header.stamp = stamp;
      label.header.frame_id = world_frame;
      label.ns = "dynamic_labels";
      label.id = mid++;
      label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.action = visualization_msgs::msg::Marker::ADD;
      label.pose.position.x = obs.pos.x;
      label.pose.position.y = obs.pos.y;
      label.pose.position.z = obs.pos.z + 0.95;
      label.scale.z = 0.22;
      label.color.r = 1.0f;
      label.color.g = 0.95f;
      label.color.b = 0.95f;
      label.color.a = 0.95f;
      std::ostringstream ss;
      ss << "ID#" << obs.id << " " << std::fixed << std::setprecision(2)
         << speed << "m/s";
      label.text = ss.str();
      obs_array.markers.push_back(std::move(label));
    }
    pub_obstacles_->publish(obs_array);

    // 6. 当前导航目标点
    if (snap.goal_task != 0) {
      geometry_msgs::msg::PoseStamped goal_msg;
      goal_msg.header.stamp = stamp;
      goal_msg.header.frame_id = world_frame;
      goal_msg.pose.position.x = snap.goal_target.x;
      goal_msg.pose.position.y = snap.goal_target.y;
      goal_msg.pose.position.z = snap.goal_target.z;
      goal_msg.pose.orientation.w = 1.0;
      pub_goal_->publish(goal_msg);
    }
  }

  void Ros2DisplayBridge::onGoalPose(
      const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    if (!last_accepts_goals_ || last_state_status_ != 1 || last_session_.empty()
        || options_.snapshot_path.empty()) {
      PN_LOG_WARN("ros2_bridge",
                  "ignored /goal_pose: navigation snapshot not ready or not "
                  "accepting goals");
      return;
    }
    const auto& q = msg->pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count();
    const auto now_ms = now_ns / 1000000;
    last_goal_id_ = std::max(now_ns, last_goal_id_ + 1);
    std::ostringstream out;
    out << std::setprecision(10) << "{\"version\":1,\"task_id\":\""
        << last_goal_id_
        << "\",\"action\":\"go\",\"x\":" << msg->pose.position.x
        << ",\"y\":" << msg->pose.position.y << ",\"z\":" << last_robot_z_
        << ",\"yaw\":" << yaw << ",\"frame\":" << last_frame_id_
        << ",\"session\":\"" << last_session_ << "\",\"issued_ms\":" << now_ms
        << ",\"expires_ms\":" << now_ms + 300000 << "}\n";
    if (writeAtomicJson(options_.snapshot_path.string() + ".goal.json",
                        out.str())) {
      PN_LOG_INFO("ros2_bridge", "forwarded RViz2 /goal_pose -> (",
                  msg->pose.position.x, ", ", msg->pose.position.y, ")");
    }
  }

}  // namespace pure::ui::ros2_bridge
