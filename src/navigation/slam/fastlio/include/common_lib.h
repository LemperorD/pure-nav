#ifndef COMMON_LIB_H
#define COMMON_LIB_H

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <so3_math.h>

#include <Eigen/Eigen>
#include <array>
#include <deque>
#include <memory>
#include <vector>

// 在带有原版消息生成目标的 ROS 1 工程中，可定义 FASTLIO_USE_ROS1。
#ifdef FASTLIO_USE_ROS1
#include <fast_lio/Pose6D.h>
#include <sensor_msgs/Imu.h>
using Pose6D = fast_lio::Pose6D;
using FastLioImu = sensor_msgs::Imu;
#else
/** @brief 对应 Pose6D.msg 的帧内轨迹采样。数组按 x、y、z 顺序保存。 */
struct Pose6D {
  double offset_time{};                ///< 相对首点时间，秒。
  std::array<double, 3> acc{}, gyr{};  ///< 世界系加速度和机体系去偏角速度。
  std::array<double, 3> vel{}, pos{};  ///< 世界系速度和位置。
  std::array<double, 9> rot{};         ///< 机体到世界的旋转，按行存放。
};
/** @brief 离线学习用的 IMU 样本，只保存积分所需的物理量。 */
struct FastLioImu {
  using ConstPtr = std::shared_ptr<const FastLioImu>;
  double timestamp_sec{};  ///< 与雷达同一时基的采样时间，秒。
  Eigen::Vector3d linear_acceleration =
      Eigen::Vector3d::Zero();  ///< 比力，米每二次方秒。
  Eigen::Vector3d angular_velocity =
      Eigen::Vector3d::Zero();  ///< 角速度，弧度每秒。
};
#endif

using namespace std;
using namespace Eigen;

#define USE_IKFOM

// DIM_STATE 只给下面的旧版 StatesGroup 使用。IKFoM 的误差维度由
// state_ikfom::DOF 决定。
#define PI_M (3.14159265358)
#define G_m_s2 (9.81)
#define DIM_STATE (18)
#define DIM_PROC_N (12)
#define CUBE_LEN (6.0)
#define LIDAR_SP_LEN (2)
#define INIT_COV (1)
#define NUM_MATCH_POINTS (5)
#define MAX_MEAS_DIM (10000)

#define VEC_FROM_ARRAY(v) v[0], v[1], v[2]
#define MAT_FROM_ARRAY(v) v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8]
#define CONSTRAIN(v, min, max) ((v > min) ? ((v < max) ? v : max) : min)
#define ARRAY_FROM_EIGEN(mat) mat.data(), mat.data() + mat.rows() * mat.cols()
#define STD_VEC_FROM_EIGEN(mat)                                       \
  vector<decltype(mat)::Scalar>(mat.data(),                           \
                                mat.data() + mat.rows() * mat.cols())
#define DEBUG_FILE_DIR(name) (string(string(ROOT_DIR) + "Log/" + name))

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;
typedef vector<PointType, Eigen::aligned_allocator<PointType>> PointVector;
typedef Vector3d V3D;
typedef Matrix3d M3D;
typedef Vector3f V3F;
typedef Matrix3f M3F;

#define MD(a, b) Matrix<double, (a), (b)>
#define VD(a) Matrix<double, (a), 1>
#define MF(a, b) Matrix<float, (a), (b)>
#define VF(a) Matrix<float, (a), 1>

inline M3D Eye3d(M3D::Identity());
inline M3F Eye3f(M3F::Identity());
inline V3D Zero3d(0, 0, 0);
inline V3F Zero3f(0, 0, 0);

/**
 * @brief 一帧雷达点云和覆盖该扫描时段的 IMU 队列。起止时间均为秒。
 */
struct MeasureGroup {
  /**
   * @brief 构造空点云，IMU 数据由外部按时间递增放入。
   */
  MeasureGroup() {
    lidar_beg_time = 0.0;
    this->lidar.reset(new PointCloudXYZI());
  };
  double lidar_beg_time;
  double lidar_end_time{};
  PointCloudXYZI::Ptr lidar;
  deque<FastLioImu::ConstPtr> imu;
};

/**
 * @brief 原版保留的 18 维状态，使用三维重力且不估计外参。新滤波器见
 * use-ikfom.hpp。
 */
struct StatesGroup {
  /**
   * @brief 以单位旋转和零向量初始化，后三个三维块采用较小先验方差。
   */
  StatesGroup() {
    this->rot_end = M3D::Identity();
    this->pos_end = Zero3d;
    this->vel_end = Zero3d;
    this->bias_g = Zero3d;
    this->bias_a = Zero3d;
    this->gravity = Zero3d;
    this->cov = MD(DIM_STATE, DIM_STATE)::Identity() * INIT_COV;
    this->cov.block<9, 9>(9, 9) = MD(9, 9)::Identity() * 0.00001;
  };

  /**
   * @brief 复制状态与协方差。
   */
  StatesGroup(const StatesGroup& b) {
    this->rot_end = b.rot_end;
    this->pos_end = b.pos_end;
    this->vel_end = b.vel_end;
    this->bias_g = b.bias_g;
    this->bias_a = b.bias_a;
    this->gravity = b.gravity;
    this->cov = b.cov;
  };

  /**
   * @brief 用另一个完整状态覆盖当前值。
   */
  StatesGroup& operator=(const StatesGroup& b) {
    this->rot_end = b.rot_end;
    this->pos_end = b.pos_end;
    this->vel_end = b.vel_end;
    this->bias_g = b.bias_g;
    this->bias_a = b.bias_a;
    this->gravity = b.gravity;
    this->cov = b.cov;
    return *this;
  };

  /**
   * @brief 右乘姿态增量，其余五组量直接相加，返回修正后的副本。
   */
  StatesGroup operator+(const Matrix<double, DIM_STATE, 1>& state_add) {
    StatesGroup a;
    a.rot_end = this->rot_end
              * Exp(state_add(0, 0), state_add(1, 0), state_add(2, 0));
    a.pos_end = this->pos_end + state_add.block<3, 1>(3, 0);
    a.vel_end = this->vel_end + state_add.block<3, 1>(6, 0);
    a.bias_g = this->bias_g + state_add.block<3, 1>(9, 0);
    a.bias_a = this->bias_a + state_add.block<3, 1>(12, 0);
    a.gravity = this->gravity + state_add.block<3, 1>(15, 0);
    a.cov = this->cov;
    return a;
  };

  /**
   * @brief 就地施加 18 维误差，保持当前协方差。
   */
  StatesGroup& operator+=(const Matrix<double, DIM_STATE, 1>& state_add) {
    this->rot_end = this->rot_end
                  * Exp(state_add(0, 0), state_add(1, 0), state_add(2, 0));
    this->pos_end += state_add.block<3, 1>(3, 0);
    this->vel_end += state_add.block<3, 1>(6, 0);
    this->bias_g += state_add.block<3, 1>(9, 0);
    this->bias_a += state_add.block<3, 1>(12, 0);
    this->gravity += state_add.block<3, 1>(15, 0);
    return *this;
  };

  /**
   * @brief 以参数 b 为参考求局部差，旋转取相对旋转的对数。
   */
  Matrix<double, DIM_STATE, 1> operator-(const StatesGroup& b) {
    Matrix<double, DIM_STATE, 1> a;
    M3D rotd(b.rot_end.transpose() * this->rot_end);
    a.block<3, 1>(0, 0) = Log(rotd);
    a.block<3, 1>(3, 0) = this->pos_end - b.pos_end;
    a.block<3, 1>(6, 0) = this->vel_end - b.vel_end;
    a.block<3, 1>(9, 0) = this->bias_g - b.bias_g;
    a.block<3, 1>(12, 0) = this->bias_a - b.bias_a;
    a.block<3, 1>(15, 0) = this->gravity - b.gravity;
    return a;
  };

  /**
   * @brief 只重置位姿与速度，保留零偏、重力及协方差。
   */
  void resetpose() {
    this->rot_end = M3D::Identity();
    this->pos_end = Zero3d;
    this->vel_end = Zero3d;
  }

  // 前三项依次为帧末机体到世界的旋转、世界系位置（米）和速度（米每秒）。
  M3D rot_end;
  V3D pos_end;
  V3D vel_end;
  // 后面依次是陀螺零偏、加速度计零偏和世界系重力加速度。
  V3D bias_g;
  V3D bias_a;
  V3D gravity;
  Matrix<double, DIM_STATE, DIM_STATE> cov;
};

/**
 * @brief 弧度转角度。
 */
template <typename T>
T rad2deg(T radians) {
  return radians * 180.0 / PI_M;
}

/**
 * @brief 角度转弧度。
 */
template <typename T>
T deg2rad(T degrees) {
  return degrees * PI_M / 180.0;
}

/**
 * @brief 保存帧内 IMU 积分结果。t 为距首点的秒数，R
 * 按行写入，供反向去畸变读取。
 */
template <typename T>
auto set_pose6d(const double t, const Matrix<T, 3, 1>& a,
                const Matrix<T, 3, 1>& g, const Matrix<T, 3, 1>& v,
                const Matrix<T, 3, 1>& p, const Matrix<T, 3, 3>& R) {
  Pose6D rot_kp;
  rot_kp.offset_time = t;
  for (int i = 0; i < 3; i++) {
    rot_kp.acc[i] = a(i);
    rot_kp.gyr[i] = g(i);
    rot_kp.vel[i] = v(i);
    rot_kp.pos[i] = p(i);
    for (int j = 0; j < 3; j++) {
      rot_kp.rot[i * 3 + j] = R(i, j);
    }
  }
  return rot_kp;
}

/**
 * @brief 将平面常数固定为 1，用最小二乘求法向量。归一化前检查代数残差。
 * @pre 输入至少有 point_num 个点，且能确定常数项非零的平面。
 */
template <typename T>
bool esti_normvector(Matrix<T, 3, 1>& normvec, const PointVector& point,
                     const T& threshold, const int& point_num) {
  Matrix<T, Dynamic, 3> A(point_num, 3);
  Matrix<T, Dynamic, 1> b(point_num, 1);
  b.setOnes();
  b *= -1.0f;

  for (int j = 0; j < point_num; j++) {
    A(j, 0) = point[j].x;
    A(j, 1) = point[j].y;
    A(j, 2) = point[j].z;
  }
  normvec = A.colPivHouseholderQr().solve(b);

  for (int j = 0; j < point_num; j++) {
    if (fabs(normvec(0) * point[j].x + normvec(1) * point[j].y
             + normvec(2) * point[j].z + 1.0f)
        > threshold) {
      return false;
    }
  }

  normvec.normalize();
  return true;
}

/**
 * @brief 返回两点欧氏距离的平方，坐标以米计时结果为平方米。
 */
inline float calc_dist(PointType p1, PointType p2) {
  float d = (p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y)
          + (p1.z - p2.z) * (p1.z - p2.z);
  return d;
}

/**
 * @brief 用前五个邻点拟合单位法向量和偏移量。任一点到平面的距离超出 threshold
 * 即失败。
 * @pre 至少提供五个能确定平面的邻点，平面不能穿过坐标原点。
 */
template <typename T>
bool esti_plane(Matrix<T, 4, 1>& pca_result, const PointVector& point,
                const T& threshold) {
  Matrix<T, NUM_MATCH_POINTS, 3> A;
  Matrix<T, NUM_MATCH_POINTS, 1> b;
  A.setZero();
  b.setOnes();
  b *= -1.0f;

  for (int j = 0; j < NUM_MATCH_POINTS; j++) {
    A(j, 0) = point[j].x;
    A(j, 1) = point[j].y;
    A(j, 2) = point[j].z;
  }

  Matrix<T, 3, 1> normvec = A.colPivHouseholderQr().solve(b);

  T n = normvec.norm();
  pca_result(0) = normvec(0) / n;
  pca_result(1) = normvec(1) / n;
  pca_result(2) = normvec(2) / n;
  pca_result(3) = 1.0 / n;

  for (int j = 0; j < NUM_MATCH_POINTS; j++) {
    if (fabs(pca_result(0) * point[j].x + pca_result(1) * point[j].y
             + pca_result(2) * point[j].z + pca_result(3))
        > threshold) {
      return false;
    }
  }
  return true;
}

#endif
