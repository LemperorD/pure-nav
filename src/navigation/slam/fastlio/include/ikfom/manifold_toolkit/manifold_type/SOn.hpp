// This is an advanced implementation of the algorithm described in the
// following paper:
//    C. Hertzberg,  R.  Wagner,  U.  Frese,  and  L.  Schroder.
//    Integratinggeneric   sensor   fusion   algorithms   with   sound   state
//    representationsthrough  encapsulation  of  manifolds. CoRR,  vol.
//    abs/1107.1119,  2011.[Online]. Available: http://arxiv.org/abs/1107.1119

/*
 *  Copyright (c) 2019--2023, The University of Hong Kong
 *  All rights reserved.
 *
 *  Modifier: Dongjiao HE <hdj65822@connect.hku.hk>
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Universitaet Bremen nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  Copyright (c) 2008--2011, Universitaet Bremen
 *  All rights reserved.
 *
 *  Author: Christoph Hertzberg <chtz@informatik.uni-bremen.de>
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Universitaet Bremen nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */
/**
 * @file SOn.hpp
 * @brief 平面与空间旋转。
 */
#ifndef SON_H_
#define SON_H_

#include <Eigen/Geometry>

#include "../src/mtkmath.hpp"
#include "vect.hpp"

namespace MTK {

  /**
   * @brief 用弧度表示平面旋转，相减后将相对角折回正负 π 之间。
   */
  template <class _scalar = double, int Options = Eigen::AutoAlign>
  struct SO2 : public Eigen::Rotation2D<_scalar> {
    enum { DOF = 1, DIM = 2, TYP = 3 };

    typedef _scalar scalar;
    typedef Eigen::Rotation2D<scalar> base;
    typedef vect<DIM, scalar, Options> vect_type;

    /**
     * @brief 由弧度构造平面旋转，默认零角。
     */
    SO2(const scalar& angle = 0) : base(angle) {
    }

    /**
     * @brief 从 Eigen 平面旋转复制角度。
     */
    SO2(const base& src) : base(src) {
    }

    /**
     * @brief 用向量方向确定旋转角。
     */
    SO2(const vect_type& vec) : base(atan2(vec[1], vec[0])) {};

    /**
     * @brief 计算当前旋转的逆乘目标旋转。
     */
    SO2 operator%(const base& r) const {
      return base::inverse() * r;
    }

    /**
     * @brief 将向量逆旋转到局部坐标系。
     */
    template <class Derived>
    vect_type operator%(const Eigen::MatrixBase<Derived>& vec) const {
      return base::inverse() * vec;
    }

    /**
     * @brief 计算当前旋转乘目标旋转的逆。
     */
    SO2 operator/(const SO2& r) const {
      return *this * r.inverse();
    }

    /**
     * @brief 读取当前角度，单位为弧度。
     */
    operator scalar() const {
      return base::angle();
    }
    /**
     * @brief 保留复合状态的统一接口。该字段不是球面，输出零矩阵。
     */
    void S2_hat(Eigen::Matrix<scalar, 3, 3>& res) {
      res = Eigen::Matrix<scalar, 3, 3>::Zero();
    }

    /**
     * @brief 球面索引误指向此字段时终止进程，退出码为 100。
     */
    void S2_Nx_yy(Eigen::Matrix<scalar, 2, 3>& res) {
      std::cerr << "wrong idx for S2" << std::endl;
      std::exit(100);
      res = Eigen::Matrix<scalar, 2, 3>::Zero();
    }

    /**
     * @brief 球面索引误指向此字段时终止进程，退出码为 100。
     */
    void S2_Mx(Eigen::Matrix<scalar, 3, 2>& res,
               MTK::vectview<const scalar, 2>) {
      std::cerr << "wrong idx for S2" << std::endl;
      std::exit(100);
      res = Eigen::Matrix<scalar, 3, 2>::Zero();
    }

    /**
     * @brief 按角速度与时间间隔的乘积推进平面角。
     */
    void oplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      base::angle() += scale * vec[0];
    }

    /**
     * @brief 把角度扰动加到当前估计。
     */
    void boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      base::angle() += scale * vec[0];
    }
    /**
     * @brief 计算相对角并处理跨越正负 π 的情况。
     */
    void boxminus(MTK::vectview<scalar, DOF> res,
                  const SO2<scalar>& other) const {
      res[0] = MTK::normalize(base::angle() - other.angle(), scalar(MTK::pi));
    }

    /**
     * @brief 从输入流读取弧度。
     */
    friend std::istream& operator>>(std::istream& is, SO2<scalar>& ang) {
      return is >> ang.angle();
    }
  };

  /**
   * @brief
   * 用单位四元数表示三维旋转，局部误差用三个弧度分量表示。
   * @pre 参与共轭求逆的四元数必须归一化。
   */
  template <class _scalar = double, int Options = Eigen::AutoAlign>
  struct SO3 : public Eigen::Quaternion<_scalar, Options> {
    enum { DOF = 3, DIM = 3, TYP = 2 };
    typedef _scalar scalar;
    typedef Eigen::Quaternion<scalar, Options> base;
    typedef Eigen::Quaternion<scalar> Quaternion;
    typedef vect<DIM, scalar, Options> vect_type;

    /**
     * @brief 计算当前姿态的逆乘以目标姿态。
     */
    template <class OtherDerived>
    EIGEN_STRONG_INLINE Quaternion
    operator%(const Eigen::QuaternionBase<OtherDerived>& r) const {
      return base::conjugate() * r;
    }

    /**
     * @brief 将向量按当前旋转的逆变换。
     */
    template <class Derived>
    vect_type operator%(const Eigen::MatrixBase<Derived>& vec) const {
      return base::conjugate() * vec;
    }

    /**
     * @brief 计算当前旋转乘以参数旋转的逆。
     */
    template <class OtherDerived>
    EIGEN_STRONG_INLINE Quaternion
    operator/(const Eigen::QuaternionBase<OtherDerived>& r) const {
      return *this * r.conjugate();
    }

    /**
     * @brief 按实部 w、虚部 x、y、z 的顺序构造。
     */
    SO3(const scalar& w, const scalar& x, const scalar& y, const scalar& z)
        : base(w, x, y, z) {
      base::normalize();
    }

    /**
     * @brief 默认从单位旋转开始。
     */
    SO3(const base& src = base::Identity()) : base(src) {
    }

    /**
     * @brief 从有效旋转矩阵构造四元数。
     */
    template <class Derived>
    SO3(const Eigen::MatrixBase<Derived>& matrix) : base(matrix) {
    }

    /**
     * @brief 从 Eigen 三维旋转对象构造四元数。
     */
    template <class Derived>
    SO3(const Eigen::RotationBase<Derived, 3>& rotation)
        : base(rotation.derived()) {
    }

    /**
     * @brief 施加右扰动。先将局部旋转向量映射为四元数，再右乘到当前姿态。
     */
    void boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      SO3 delta = exp(vec, scale);
      *this = *this * delta;
    }
    /**
     * @brief 取参考姿态的逆乘当前姿态，再用对数映射恢复三维局部误差。
     */
    void boxminus(MTK::vectview<scalar, DOF> res,
                  const SO3<scalar>& other) const {
      res = SO3::log(other.conjugate() * *this);
    }

    /**
     * @brief 按机体系角速度传播。角速度单位为弧度每秒时，scale 取秒数。
     */
    void oplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      SO3 delta = exp(vec, scale);
      *this = *this * delta;
    }

    /**
     * @brief 保留复合状态的统一接口。该字段不是球面，输出零矩阵。
     */
    void S2_hat(Eigen::Matrix<scalar, 3, 3>& res) {
      res = Eigen::Matrix<scalar, 3, 3>::Zero();
    }
    /**
     * @brief 球面索引误指向此字段时终止进程，退出码为 100。
     */
    void S2_Nx_yy(Eigen::Matrix<scalar, 2, 3>& res) {
      std::cerr << "wrong idx for S2" << std::endl;
      std::exit(100);
      res = Eigen::Matrix<scalar, 2, 3>::Zero();
    }

    /**
     * @brief 球面索引误指向此字段时终止进程，退出码为 100。
     */
    void S2_Mx(Eigen::Matrix<scalar, 3, 2>& res,
               MTK::vectview<const scalar, 2>) {
      std::cerr << "wrong idx for S2" << std::endl;
      std::exit(100);
      res = Eigen::Matrix<scalar, 3, 2>::Zero();
    }

    /**
     * @brief 按 Eigen 顺序输出 x、y、z、w，实部排在最后。
     */
    friend std::ostream& operator<<(std::ostream& os,
                                    const SO3<scalar, Options>& q) {
      return os << q.coeffs().transpose() << " ";
    }

    /**
     * @brief 按 x、y、z、w 读取非零四元数并归一化。
     */
    friend std::istream& operator>>(std::istream& is, SO3<scalar, Options>& q) {
      vect<4, scalar> coeffs;
      is >> coeffs;
      q.coeffs() = coeffs.normalized();
      return is;
    }

    /**
     * @brief 旋转向量转四元数。四元数实部为半角余弦，所以比例除以二。
     */
    static SO3 exp(const Eigen::Matrix<scalar, 3, 1>& dvec, scalar scale = 1) {
      SO3 res;
      res.w() = MTK::exp<scalar, 3>(res.vec(), dvec, scalar(scale / 2));
      return res;
    }

    /**
     * @brief 从单位四元数恢复旋转向量，比例乘二以还原完整转角。
     */
    static typename base::Vector3 log(const SO3& orient) {
      typename base::Vector3 res;
      MTK::log<scalar, 3>(res, orient.w(), orient.vec(), scalar(2), true);
      return res;
    }
  };

  namespace internal {
    template <class Scalar, int Options>
    struct UnalignedType<SO2<Scalar, Options> > {
      typedef SO2<Scalar, Options | Eigen::DontAlign> type;
    };

    template <class Scalar, int Options>
    struct UnalignedType<SO3<Scalar, Options> > {
      typedef SO3<Scalar, Options | Eigen::DontAlign> type;
    };

  }  // namespace internal

}  // namespace MTK

#endif
