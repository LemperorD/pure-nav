#ifndef USE_IKFOM_H
#define USE_IKFOM_H

#include "ikfom/esekfom/esekfom.hpp"

// 以下别名用于宏展开，避免模板参数中的逗号被当成字段分隔符。
typedef ikfom::manifold::Vector<3, double> vect3;
typedef ikfom::manifold::SO3<double> SO3;
typedef ikfom::manifold::S2<double, 98090, 10000, 1> S2;
typedef ikfom::manifold::Vector<1, double> vect1;
typedef ikfom::manifold::Vector<2, double> vect2;

/**
 * @brief 复合状态。位置、姿态、雷达到 IMU
 * 的旋转和平移、速度、两种零偏、重力依次排列。
 * @note 误差起点为 0、3、6、9、12、15、18、21。重力占两维误差和三维传播量。
 */
// clang-format off
IKFOM_BUILD_MANIFOLD(state_ikfom,
    ((vect3, pos))            // 0–2 世界系位置，米
    ((SO3, rot))              // 3–5 机体到世界的姿态，右扰动
    ((SO3, offset_R_L_I))     // 6–8 雷达到 IMU 的旋转
    ((vect3, offset_T_L_I))   // 9–11 雷达原点在 IMU 系的位置，米
    ((vect3, vel))            // 12–14 世界系速度，米每秒
    ((vect3, bg))             // 15–17 陀螺零偏
    ((vect3, ba))             // 18–20 加速度计零偏
    ((S2, grav))              // 21–22 重力方向误差，传播量占 21–23
);
// clang-format on

/**
 * @brief 机体系输入，依次为加速度计比力（米每二次方秒）和角速度（弧度每秒）。
 */
// clang-format off
IKFOM_BUILD_MANIFOLD(input_ikfom,
    ((vect3, acc))            // 0–2 比力
    ((vect3, gyro))           // 3–5 角速度
);
// clang-format on

/**
 * @brief 过程噪声顺序为陀螺、加速度计、陀螺零偏随机游走、加速度计零偏随机游走。
 */
// clang-format off
IKFOM_BUILD_MANIFOLD(process_noise_ikfom,
    ((vect3, ng))             // 0–2 陀螺测量噪声
    ((vect3, na))             // 3–5 加速度计测量噪声
    ((vect3, nbg))            // 6–8 陀螺零偏随机游走
    ((vect3, nba))            // 9–11 加速度计零偏随机游走
);
// clang-format on

/**
 * @brief 构造原版默认的 12×12 过程噪声协方差。各对角块填写方差。
 */
inline ikfom::manifold::get_cov<process_noise_ikfom>::type process_noise_cov() {
  ikfom::manifold::get_cov<process_noise_ikfom>::type cov =
      ikfom::manifold::get_cov<process_noise_ikfom>::type::Zero();
  ikfom::manifold::setDiagonal<process_noise_ikfom, vect3, 0>(
      cov, &process_noise_ikfom::ng, 0.0001);
  ikfom::manifold::setDiagonal<process_noise_ikfom, vect3, 3>(
      cov, &process_noise_ikfom::na, 0.0001);
  ikfom::manifold::setDiagonal<process_noise_ikfom, vect3, 6>(
      cov, &process_noise_ikfom::nbg, 0.00001);
  ikfom::manifold::setDiagonal<process_noise_ikfom, vect3, 9>(
      cov, &process_noise_ikfom::nba, 0.00001);
  return cov;
}

/**
 * @brief 计算 24 维连续时间传播量。时间步长由 predict 统一乘入。
 */
inline Eigen::Matrix<double, 24, 1> get_f(state_ikfom& s,
                                          const input_ikfom& in) {
  Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
  vect3 omega;
  in.gyro.boxminus(omega, s.bg);
  // 先在机体系扣除加速度计零偏，再用 IMU 姿态转到世界系。下方加上重力。
  vect3 a_inertial = s.rot * (in.acc - s.ba);
  // 位置导数为速度，姿态用去偏角速度推进，速度导数为世界系加速度。其余段保持零。
  for (int i = 0; i < 3; i++) {
    res(i) = s.vel[i];
    res(i + 3) = omega[i];
    res(i + 12) = a_inertial[i] + s.grav[i];
  }
  return res;
}

/**
 * @brief 计算传播量相对局部误差的雅可比。24 行对应 get_f，23 列对应 boxplus。
 */
inline Eigen::Matrix<double, 24, 23> df_dx(state_ikfom& s,
                                           const input_ikfom& in) {
  Eigen::Matrix<double, 24, 23> cov = Eigen::Matrix<double, 24, 23>::Zero();
  cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
  vect3 acc_;
  in.acc.boxminus(acc_, s.ba);
  // 右扰动使旋转后的比力变化为负 R 乘比力叉乘矩阵。
  cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix()
                                  * ikfom::manifold::hat(acc_);
  cov.template block<3, 3>(12, 18) = -s.rot.toRotationMatrix();
  Eigen::Matrix<state_ikfom::scalar, 2, 1> vec =
      Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
  Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
  // 在零扰动处对球面加法求导，把两维重力方向误差映射到三维加速度。
  s.S2_Mx(grav_matrix, vec, 21);
  cov.template block<3, 2>(12, 21) = grav_matrix;
  cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity();
  return cov;
}

/**
 * @brief 计算 24×12 噪声雅可比。测量噪声先扣除，零偏随机游走直接进入零偏导数。
 */
inline Eigen::Matrix<double, 24, 12> df_dw(state_ikfom& s, const input_ikfom&) {
  Eigen::Matrix<double, 24, 12> cov = Eigen::Matrix<double, 24, 12>::Zero();
  cov.template block<3, 3>(12, 3) = -s.rot.toRotationMatrix();
  cov.template block<3, 3>(3, 0) = -Eigen::Matrix3d::Identity();
  cov.template block<3, 3>(15, 6) = Eigen::Matrix3d::Identity();
  cov.template block<3, 3>(18, 9) = Eigen::Matrix3d::Identity();
  return cov;
}

/**
 * @brief 按横滚、俯仰、偏航顺序返回近似角度值（度）。沿用原版每弧度 57.3 度。
 */
inline vect3 SO3ToEuler(const SO3& orient) {
  Eigen::Matrix<double, 3, 1> _ang;
  Eigen::Vector4d q_data = orient.coeffs().transpose();

  double sqw = q_data[3] * q_data[3];
  double sqx = q_data[0] * q_data[0];
  double sqy = q_data[1] * q_data[1];
  double sqz = q_data[2] * q_data[2];
  double unit = sqx + sqy + sqz + sqw;
  double test = q_data[3] * q_data[1] - q_data[2] * q_data[0];

  // 俯仰接近正负九十度时横滚和偏航耦合，两个分支均约定偏航为零。
  if (test > 0.49999 * unit) {
    _ang << 2 * std::atan2(q_data[0], q_data[3]), M_PI / 2, 0;
    double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
    vect3 euler_ang(temp, 3);
    return euler_ang;
  }
  if (test < -0.49999 * unit) {
    _ang << -2 * std::atan2(q_data[0], q_data[3]), -M_PI / 2, 0;
    double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
    vect3 euler_ang(temp, 3);
    return euler_ang;
  }

  _ang << std::atan2(2 * q_data[0] * q_data[3] + 2 * q_data[1] * q_data[2],
                     -sqx - sqy + sqz + sqw),
      std::asin(2 * test / unit),
      std::atan2(2 * q_data[2] * q_data[3] + 2 * q_data[1] * q_data[0],
                 sqx - sqy - sqz + sqw);
  double temp[3] = {_ang[0] * 57.3, _ang[1] * 57.3, _ang[2] * 57.3};
  vect3 euler_ang(temp, 3);

  return euler_ang;
}

#endif
