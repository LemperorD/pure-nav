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
 * @file mtkmath.hpp
 * @brief 流形数学工具。
 */
#ifndef MTKMATH_H_
#define MTKMATH_H_

#include <boost/math/tools/precision.hpp>
#include <cmath>

#include "../manifold_type/vect.hpp"

#ifndef M_PI
#define M_PI 3.1415926535897932384626433832795
#endif

namespace MTK {

  namespace internal {

    /**
     * @brief 从流形类型推导误差向量和协方差的类型。
     */
    template <class Manifold>
    struct traits {
      typedef typename Manifold::scalar scalar;
      enum { DOF = Manifold::DOF };
      typedef vect<DOF, scalar> vectorized_type;
      typedef Eigen::Matrix<scalar, DOF, DOF> matrix_type;
    };

    /**
     * @brief 单精度标量沿用一维欧氏状态的类型信息。
     */
    template <>
    struct traits<float> : traits<Scalar<float> > {};
    /**
     * @brief 双精度标量也只需要一个误差分量。
     */
    template <>
    struct traits<double> : traits<Scalar<double> > {};

  }  // namespace internal

  const double pi = M_PI;

  /**
   * @brief 按浮点精度选取近零分支的阈值。
   */
  template <class scalar>
  inline scalar tolerance();

  /**
   * @brief 单精度分支采用较大的近零阈值。
   */
  template <>
  inline float tolerance<float>() {
    return 1e-5f;
  }
  /**
   * @brief 双精度分支用于 FAST-LIO2 的状态计算。
   */
  template <>
  inline double tolerance<double>() {
    return 1e-11;
  }

  /**
   * @brief 以两倍 bound 为周期折返到正负 bound 之间，要求 bound 为正。
   */
  template <class scalar>
  inline scalar normalize(scalar x, scalar bound) {
    if (std::fabs(x) <= bound) {
      return x;
    }
    int r = (int)(x * (scalar(1.0) / bound));
    return x - ((r + (r >> 31) + 1) & ~1) * bound;
  }

  /**
   * @brief 输入角度平方，同时求 cos(x) 与 sin(x)/x。小角度用泰勒展开避免除零。
   */
  template <class scalar>
  std::pair<scalar, scalar> cos_sinc_sqrt(const scalar& x2) {
    using std::cos;
    using std::sin;
    using std::sqrt;
    // epsilon 是 1
    // 与下一个可表示数的间距。连续两次开方得到原版对角度平方的分支阈值。
    static scalar const taylor_0_bound = boost::math::tools::epsilon<scalar>();
    static scalar const taylor_2_bound = sqrt(taylor_0_bound);
    static scalar const taylor_n_bound = sqrt(taylor_2_bound);

    assert(x2 >= 0 && "argument must be non-negative");

    if (x2 >= taylor_n_bound) {
      scalar x = sqrt(x2);
      return std::make_pair(cos(x), sin(x) / x);
    }

    // 交替累加两个偶次级数。余弦从 −x²/2 开始，除以 3 就得到 sinc 的 −x²/6。
    static scalar const inv[] = {1 / 3., 1 / 4., 1 / 5., 1 / 6.,
                                 1 / 7., 1 / 8., 1 / 9.};
    scalar cosi = 1., sinc = 1;
    scalar term = -1 / 2. * x2;
    for (int i = 0; i < 3; ++i) {
      cosi += term;
      term *= inv[2 * i];
      sinc += term;
      term *= -inv[2 * i + 1] * x2;
    }

    return std::make_pair(cosi, sinc);
  }

  /**
   * @brief 构造叉乘矩阵，满足 hat(v) * u 等于 v 叉乘 u。
   */
  template <typename Base>
  Eigen::Matrix<typename Base::scalar, 3, 3> hat(const Base& v) {
    Eigen::Matrix<typename Base::scalar, 3, 3> res;
    res << 0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0;
    return res;
  }

  /**
   * @brief 计算 SO(3) 左雅可比的逆转置，小角度下取单位阵近似。
   */
  template <typename Base>
  Eigen::Matrix<typename Base::scalar, 3, 3> A_inv_trans(const Base& v) {
    Eigen::Matrix<typename Base::scalar, 3, 3> res;
    if (v.norm() > MTK::tolerance<typename Base::scalar>()) {
      res = Eigen::Matrix<typename Base::scalar, 3, 3>::Identity()
          + 0.5 * hat<Base>(v)
          + (1 - v.norm() * std::cos(v.norm() / 2) / 2 / std::sin(v.norm() / 2))
                * hat(v) * hat(v) / v.squaredNorm();

    } else {
      res = Eigen::Matrix<typename Base::scalar, 3, 3>::Identity();
    }

    return res;
  }

  /**
   * @brief 计算 SO(3) 左雅可比的逆。
   */
  template <typename Base>
  Eigen::Matrix<typename Base::scalar, 3, 3> A_inv(const Base& v) {
    Eigen::Matrix<typename Base::scalar, 3, 3> res;
    if (v.norm() > MTK::tolerance<typename Base::scalar>()) {
      res = Eigen::Matrix<typename Base::scalar, 3, 3>::Identity()
          - 0.5 * hat<Base>(v)
          + (1 - v.norm() * std::cos(v.norm() / 2) / 2 / std::sin(v.norm() / 2))
                * hat(v) * hat(v) / v.squaredNorm();

    } else {
      res = Eigen::Matrix<typename Base::scalar, 3, 3>::Identity();
    }

    return res;
  }

  /**
   * @brief 计算球面局部变化用到的两行三列矩阵。
   */
  template <typename scalar>
  Eigen::Matrix<scalar, 2, 3> S2_w_expw_(Eigen::Matrix<scalar, 2, 1> v,
                                         scalar length) {
    Eigen::Matrix<scalar, 2, 3> res;
    scalar norm = std::sqrt(v[0] * v[0] + v[1] * v[1]);
    if (norm < MTK::tolerance<scalar>()) {
      res = Eigen::Matrix<scalar, 2, 3>::Zero();
      res(0, 1) = 1;
      res(1, 2) = 1;
      res /= length;
    } else {
      res << -v[0] * (1 / norm - 1 / std::tan(norm)) / std::sin(norm),
          norm / std::sin(norm), 0,
          -v[1] * (1 / norm - 1 / std::tan(norm)) / std::sin(norm), 0,
          norm / std::sin(norm);
      res /= length;
    }
  }

  /**
   * @brief 计算 SO(3) 左雅可比。旋转向量以弧度计，零角度极限为单位阵。
   */
  template <typename Base>
  Eigen::Matrix<typename Base::scalar, 3, 3> A_matrix(const Base& v) {
    Eigen::Matrix<typename Base::scalar, 3, 3> res;
    double squaredNorm = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    double norm = std::sqrt(squaredNorm);
    if (norm < MTK::tolerance<typename Base::scalar>()) {
      res = Eigen::Matrix<typename Base::scalar, 3, 3>::Identity();
    } else {
      res = Eigen::Matrix<typename Base::scalar, 3, 3>::Identity()
          + (1 - std::cos(norm)) / squaredNorm * hat(v)
          + (1 - std::sin(norm) / norm) / squaredNorm * hat(v) * hat(v);
    }
    return res;
  }

  /**
   * @brief 将缩放后的向量映射到球面。输出向量部，返回标量部。
   * @note 构造单位四元数时调用方传入半角比例。
   */
  template <class scalar, int n>
  scalar exp(vectview<scalar, n> result, vectview<const scalar, n> vec,
             const scalar& scale = 1) {
    scalar norm2 = vec.squaredNorm();
    std::pair<scalar, scalar> cos_sinc = cos_sinc_sqrt(scale * scale * norm2);
    scalar mult = cos_sinc.second * scale;
    result = mult * vec;
    return cos_sinc.first;
  }

  /**
   * @brief 由标量部和向量部恢复局部坐标。四元数正负号等价时选择短转角。
   */
  template <class scalar, int n>
  void log(vectview<scalar, n> result, const scalar& w,
           const vectview<const scalar, n> vec, const scalar& scale,
           bool plus_minus_periodicity) {
    scalar nv = vec.norm();
    // 向量部趋零时轴向不确定。先处理负实轴的特殊情况，再给除数设置下界。
    if (nv < tolerance<scalar>()) {
      if (!plus_minus_periodicity && w < 0) {
        int i;
        nv = vec.cwiseAbs().maxCoeff(&i);
        result = scale * std::atan2(nv, w) * vect<n, scalar>::Unit(i);
        return;
      }
      nv = tolerance<scalar>();
    }
    scalar s = scale / nv
             * (plus_minus_periodicity ? std::atan(nv / w) : std::atan2(nv, w));

    result = s * vec;
  }

}  // namespace MTK

#endif
