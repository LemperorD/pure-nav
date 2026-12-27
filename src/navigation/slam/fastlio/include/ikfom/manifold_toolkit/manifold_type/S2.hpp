// This is a NEW implementation of the algorithm described in the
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
 * @file S2.hpp
 * @brief 球面方向。
 */
#ifndef S2_H_
#define S2_H_

#include "../src/mtkmath.hpp"
#include "SOn.hpp"
#include "vect.hpp"

namespace MTK {

  /**
   * @brief 在固定半径球面上表示方向，三维向量只有两个局部自由度。
   * @tparam den 半径分子，FAST-LIO2 取 98090。
   * @tparam num 半径分母，FAST-LIO2 取 10000。
   * @tparam S2_typ 参考轴编号，1、2、3 分别为 X、Y、Z。
   */
  template <class _scalar = double, int den = 1, int num = 1, int S2_typ = 3>
  struct S2 {
    typedef _scalar scalar;
    typedef vect<3, scalar> vect_type;
    typedef SO3<scalar> SO3_type;
    typedef typename vect_type::base vec3;
    scalar length = scalar(den) / scalar(num);
    enum { DOF = 2, TYP = 1, DIM = 3 };

    vect_type vec;

  public:
    /**
     * @brief 默认方向沿参考轴正向。初始化时可再用测得的重力方向覆盖。
     */
    S2() {
      if (S2_typ == 3) {
        vec = length * vec3(0, 0, std::sqrt(1));
      }
      if (S2_typ == 2) {
        vec = length * vec3(0, std::sqrt(1), 0);
      }
      if (S2_typ == 1) {
        vec = length * vec3(std::sqrt(1), 0, 0);
      }
    }
    /**
     * @brief 将非零输入归一化并恢复固定长度。
     */
    S2(const scalar& x, const scalar& y, const scalar& z) : vec(vec3(x, y, z)) {
      vec.normalize();
      vec = vec * length;
    }

    /**
     * @brief 根据非零向量构造等方向的球面点。
     */
    S2(const vect_type& _vec) : vec(_vec) {
      vec.normalize();
      vec = vec * length;
    }

    /**
     * @brief 传播时用三维旋转向量旋转球面点，保持模长。
     */
    void oplus(MTK::vectview<const scalar, 3> delta, scalar scale = 1) {
      SO3_type res;
      res.w() = MTK::exp<scalar, 3>(res.vec(), delta, scalar(scale / 2));
      vec = res.toRotationMatrix() * vec;
    }

    /**
     * @brief 更新时先用 Bx 将二维局部误差映射成三维旋转向量。
     */
    void boxplus(MTK::vectview<const scalar, 2> delta, scalar scale = 1) {
      Eigen::Matrix<scalar, 3, 2> Bx;
      S2_Bx(Bx);
      vect_type Bu = Bx * delta;
      SO3_type res;
      res.w() = MTK::exp<scalar, 3>(res.vec(), Bu, scalar(scale / 2));
      vec = res.toRotationMatrix() * vec;
    }

    /**
     * @brief 用叉积模长和点积求夹角，在参考点的基底中返回二维误差。
     * @note 对跖点之间最短路径不唯一，代码选择固定方向。
     */
    void boxminus(MTK::vectview<scalar, 2> res,
                  const S2<scalar, den, num, S2_typ>& other) const {
      scalar v_sin = (MTK::hat(vec) * other.vec).norm();
      scalar v_cos = vec.transpose() * other.vec;
      scalar theta = std::atan2(v_sin, v_cos);
      // 叉积接近零既可能是同向也可能是反向，结合夹角区分，避免除以零。
      if (v_sin < MTK::tolerance<scalar>()) {
        if (std::fabs(theta) > MTK::tolerance<scalar>()) {
          res[0] = 3.1415926;
          res[1] = 0;
        } else {
          res[0] = 0;
          res[1] = 0;
        }
      } else {
        S2<scalar, den, num, S2_typ> other_copy = other;
        Eigen::Matrix<scalar, 3, 2> Bx;
        other_copy.S2_Bx(Bx);
        res = theta / v_sin * Bx.transpose() * MTK::hat(other.vec) * vec;
      }
    }

    /**
     * @brief 输出当前球面向量的叉乘矩阵。
     */
    void S2_hat(Eigen::Matrix<scalar, 3, 3>& res) {
      Eigen::Matrix<scalar, 3, 3> skew_vec;
      skew_vec << scalar(0), -vec[2], vec[1], vec[2], scalar(0), -vec[0],
          -vec[1], vec[0], scalar(0);
      res = skew_vec;
    }

    /**
     * @brief 构造与当前方向垂直的两个单位基向量，作为三行两列的矩阵。
     */
    void S2_Bx(Eigen::Matrix<scalar, 3, 2>& res) {
      // 选定参考轴后构造两个正交基。方向靠近反向参考轴时分母接近零，改用固定基。
      if (S2_typ == 3) {
        if (vec[2] + length > tolerance<scalar>()) {
          res << length - vec[0] * vec[0] / (length + vec[2]),
              -vec[0] * vec[1] / (length + vec[2]),
              -vec[0] * vec[1] / (length + vec[2]),
              length - vec[1] * vec[1] / (length + vec[2]), -vec[0], -vec[1];
          res /= length;
        } else {
          res = Eigen::Matrix<scalar, 3, 2>::Zero();
          res(1, 1) = -1;
          res(2, 0) = 1;
        }
      } else if (S2_typ == 2) {
        if (vec[1] + length > tolerance<scalar>()) {
          res << length - vec[0] * vec[0] / (length + vec[1]),
              -vec[0] * vec[2] / (length + vec[1]), -vec[0], -vec[2],
              -vec[0] * vec[2] / (length + vec[1]),
              length - vec[2] * vec[2] / (length + vec[1]);
          res /= length;
        } else {
          res = Eigen::Matrix<scalar, 3, 2>::Zero();
          res(1, 1) = -1;
          res(2, 0) = 1;
        }
      } else {
        if (vec[0] + length > tolerance<scalar>()) {
          res << -vec[1], -vec[2], length - vec[1] * vec[1] / (length + vec[0]),
              -vec[2] * vec[1] / (length + vec[0]),
              -vec[2] * vec[1] / (length + vec[0]),
              length - vec[2] * vec[2] / (length + vec[0]);
          res /= length;
        } else {
          res = Eigen::Matrix<scalar, 3, 2>::Zero();
          res(1, 1) = -1;
          res(2, 0) = 1;
        }
      }
    }

    /**
     * @brief 计算球面差对三维坐标的雅可比。对跖点处无唯一定义。
     */
    void S2_Nx(Eigen::Matrix<scalar, 2, 3>& res,
               S2<scalar, den, num, S2_typ>& subtrahend) {
      // 对跖点没有唯一的最短旋转，不能在此处线性化。
      if ((vec + subtrahend.vec).norm() > tolerance<scalar>()) {
        Eigen::Matrix<scalar, 3, 2> Bx;
        S2_Bx(Bx);
        if ((vec - subtrahend.vec).norm() > tolerance<scalar>()) {
          scalar v_sin = (MTK::hat(vec) * subtrahend.vec).norm();
          scalar v_cos = vec.transpose() * subtrahend.vec;

          res = Bx.transpose()
              * (std::atan2(v_sin, v_cos) / v_sin * MTK::hat(vec)
                 + MTK::hat(vec) * subtrahend.vec
                       * ((-v_cos / v_sin / v_sin / length / length / length
                               / length
                           + std::atan2(v_sin, v_cos) / v_sin / v_sin / v_sin)
                              * subtrahend.vec.transpose() * MTK::hat(vec)
                              * MTK::hat(vec)
                          - vec.transpose() / length / length / length
                                / length));
        } else {
          res = 1 / length / length * Bx.transpose() * MTK::hat(vec);
        }
      } else {
        std::cerr << "No N(x, y) for x=-y" << std::endl;
        std::exit(100);
      }
    }

    /**
     * @brief 在两点重合时，将三维微小变化投影到二维局部坐标。
     */
    void S2_Nx_yy(Eigen::Matrix<scalar, 2, 3>& res) {
      Eigen::Matrix<scalar, 3, 2> Bx;
      S2_Bx(Bx);
      res = 1 / length / length * Bx.transpose() * MTK::hat(vec);
    }

    /**
     * @brief 计算球面加法对二维扰动的雅可比，结果为三行两列。
     */
    void S2_Mx(Eigen::Matrix<scalar, 3, 2>& res,
               MTK::vectview<const scalar, 2> delta) {
      Eigen::Matrix<scalar, 3, 2> Bx;
      S2_Bx(Bx);
      // 零扰动处直接用一阶导数，省去指数映射及其雅可比。
      if (delta.norm() < tolerance<scalar>()) {
        res = -MTK::hat(vec) * Bx;
      } else {
        vect_type Bu = Bx * delta;
        SO3_type exp_delta;
        // 四元数使用半角。写成 1 / 2 会在类型转换前截断为零。
        exp_delta.w() = MTK::exp<scalar, 3>(exp_delta.vec(), Bu, scalar(0.5));
        res = -exp_delta.toRotationMatrix() * MTK::hat(vec)
            * MTK::A_matrix(Bu).transpose() * Bx;
      }
    }

    /**
     * @brief 只读借用三维方向，返回值的生命周期受当前对象限制。
     */
    operator const vect_type&() const {
      return vec;
    }

    /**
     * @brief 取得带固定模长的三维向量引用。
     */
    const vect_type& get_vect() const {
      return vec;
    }

    /**
     * @brief 对方向施加空间旋转，返回相同半径的新球面点。
     */
    friend S2<scalar, den, num, S2_typ> operator*(
        const SO3<scalar>& rot, const S2<scalar, den, num, S2_typ>& dir) {
      S2<scalar, den, num, S2_typ> ret;
      ret.vec = rot * dir.vec;
      return ret;
    }

    /**
     * @brief 读取一个笛卡尔分量，索引范围为 0 到 2。
     */
    scalar operator[](int idx) const {
      return vec[idx];
    }

    /**
     * @brief 按三个分量的顺序输出球面点。
     */
    friend std::ostream& operator<<(std::ostream& os,
                                    const S2<scalar, den, num, S2_typ>& vec) {
      return os << vec.vec.transpose() << " ";
    }
    /**
     * @brief 输入非零三维方向，重新缩放到规定半径。
     */
    friend std::istream& operator>>(std::istream& is,
                                    S2<scalar, den, num, S2_typ>& vec) {
      for (int i = 0; i < 3; ++i) {
        is >> vec.vec[i];
      }
      vec.vec.normalize();
      vec.vec = vec.vec * vec.length;
      return is;
    }
  };

}  // namespace MTK

#endif
