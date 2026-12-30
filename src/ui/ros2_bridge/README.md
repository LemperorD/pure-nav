# Pure Nav ROS 2 显示转发桥 (`src/ui/ros2_bridge`)

本目录是仓库中**唯一使用 ROS 2 API 的独立可视化桥接模块**。除本目录将现有共享内存与导航/仿真处理结果转发为 ROS 2 标准消息供 RViz2 显示外，仓库其余模块（`core`、`common`、`driver`、`navigation`、`auto_aim`、`simulation`、`app`）不引入任何 ROS 2 依赖。

## 转发话题清单

### 1. 驱动 POSIX 共享内存（只读无侵入连接，自动重试）

| 共享内存源 | ROS 2 话题 | 消息类型 | 坐标系 |
|---|---|---|---|
| `/pure_nav_livox`（点云包经 `FrameAssembler` 组帧） | `/pure_nav/livox/points` | `sensor_msgs/msg/PointCloud2` | `lidar` |
| `/pure_nav_livox`（SI 惯性样本） | `/pure_nav/livox/imu` | `sensor_msgs/msg/Imu` | `imu` |
| `/pure_nav_hik`（RGB8 完整帧） | `/pure_nav/camera/image_raw` | `sensor_msgs/msg/Image` | `camera` |
| `/pure_nav_serial`（原始接收字节块） | `/pure_nav/serial/rx` | `std_msgs/msg/UInt8MultiArray` | — |

### 2. 导航/仿真处理结果（快照 JSON 实时同步）

| ROS 2 话题 | 消息类型 | 说明 |
|---|---|---|
| `/tf` | `tf2_msgs/msg/TFMessage` | 世界系到 `base_footprint` 及 `chassis`/`gimbal`/`lidar`/`imu`/`camera` 等子坐标系 |
| `/pure_nav/odom` | `nav_msgs/msg/Odometry` | 车体实时位姿与线速度 |
| `/pure_nav/map` | `sensor_msgs/msg/PointCloud2` | 点云地图 |
| `/pure_nav/scan` | `sensor_msgs/msg/PointCloud2` | 配准扫描点云 |
| `/pure_nav/m_detector_points` | `sensor_msgs/msg/PointCloud2` | M-Detector 动态前景点 |
| `/pure_nav/occupancy` | `sensor_msgs/msg/PointCloud2` | 三维占据体素 |
| `/pure_nav/surface` | `sensor_msgs/msg/PointCloud2` | 可通行地形表面（`intensity` 为地形类型） |
| `/pure_nav/esdf` | `sensor_msgs/msg/PointCloud2` | ESDF 距离切片（`intensity` 为障碍距离 m） |
| `/pure_nav/global_path` | `nav_msgs/msg/Path` | 全局规划路径 |
| `/pure_nav/local_trajectory` | `nav_msgs/msg/Path` | 局部优化轨迹 |
| `/pure_nav/dynamic_obstacles` | `visualization_msgs/msg/MarkerArray` | 动态障碍物圆柱、速度矢量箭头及 ID/速度标注 |
| `/pure_nav/robot_footprint` | `visualization_msgs/msg/Marker` | 车体三维包络框 |
| `/pure_nav/goal` | `geometry_msgs/msg/PoseStamped` | 当前导航目标点 |
| `/goal_pose`（订阅） | `geometry_msgs/msg/PoseStamped` | 接收 RViz2 `2D Goal Pose` 工具点击并回写 `.goal.json` |

## 构建与使用

默认完整构建在检测到本机 ROS 2（如 `/opt/ros/humble`）时自动生成 `bin/pure_nav_ros2_bridge`：

```bash
bash scripts/autoBuild.sh project
```

启动转发桥与 RViz2：

```bash
# 终端 1：启动仿真或实车（任选其一）
bash scripts/runSimulation.sh --world rmul_2026 --no-gui
# 或：./bin/pure_nav

# 终端 2：启动 ROS 2 显示转发桥（自动检测 run/match/navigation.json 与驱动共享内存）
./bin/pure_nav_ros2_bridge
# 如需显式指定快照：./bin/pure_nav_ros2_bridge --snapshot run/match/navigation.json

# 终端 3：打开预配置 RViz2
source /opt/ros/humble/setup.bash
rviz2 -d src/ui/ros2_bridge/pure_nav.rviz
```

> 仅调试驱动共享内存（未运行导航/SLAM）时，在 RViz2 左上角将 `Global Options -> Fixed Frame` 切为 `lidar` 即可直接查看 `/pure_nav/livox/points` 与 `/pure_nav/camera/image_raw`。
