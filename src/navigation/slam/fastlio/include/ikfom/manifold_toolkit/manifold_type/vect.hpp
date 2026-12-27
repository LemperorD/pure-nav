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
 * @file vect.hpp
 * @brief 欧氏向量与标量。
 */
#ifndef VECT_H_
#define VECT_H_

#include <iosfwd>
#include <iostream>
#include <vector>

#include "../src/vect_view.hpp"

namespace MTK {

  static const Eigen::IOFormat IO_no_spaces(Eigen::StreamPrecision,
                                            Eigen::DontAlignCols, ",", ",", "",
                                            "", "[", "]");

  /**
   * @brief 用 Eigen 列向量保存欧氏状态。位置、速度和零偏都用这个类型。
   * @tparam Dim 分量数，也是误差自由度和传播维度。
   */
  template <int Dim = 3, class _scalar = double,
            int _Options = Eigen::AutoAlign>
  struct vect : public Eigen::Matrix<_scalar, Dim, 1, _Options> {
    typedef Eigen::Matrix<_scalar, Dim, 1, _Options> base;
    enum { DOF = Dim, DIM = Dim, TYP = 0 };
    typedef _scalar scalar;

    /**
     * @brief 默认构造零向量，也可复制已有列向量。
     */
    vect(const base& src = base::Zero()) : base(src) {
    }

    /**
     * @brief 从 Eigen 表达式构造并保存计算结果，例如两个向量之差。
     */
    template <typename OtherDerived>
    EIGEN_STRONG_INLINE vect(const Eigen::DenseBase<OtherDerived>& other)
        : base(other) {
    }

    /**
     * @brief 从连续地址复制元素。构造完成后不再依赖源数组。
     */
    vect(const scalar* src, int size = DOF) : base(base::Map(src, size)) {
    }

    /**
     * @brief 修正状态。欧氏空间中直接加上按 scale 缩放的误差。
     */
    void boxplus(MTK::vectview<const scalar, Dim> vec, scalar scale = 1) {
      *this += scale * vec;
    }
    /**
     * @brief 当前值减去参考值，结果经可写视图写回整条误差向量。
     */
    void boxminus(MTK::vectview<scalar, Dim> res,
                  const vect<Dim, scalar>& other) const {
      res = *this - other;
    }

    /**
     * @brief 传播状态。位置传播时 vec 是速度，scale 是时间间隔（秒）。
     */
    void oplus(MTK::vectview<const scalar, Dim> vec, scalar scale = 1) {
      *this += scale * vec;
    }

    /**
     * @brief 供复合状态统一分派。球面雅可比只能传入 S2 字段的索引。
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
     * @brief 依次输出所有分量。
     */
    friend std::ostream& operator<<(std::ostream& os,
                                    const vect<Dim, scalar, _Options>& v) {
      for (int i = 0; i < DOF; ++i) {
        os << v(i) << " ";
      }
      return os;
    }
    /**
     * @brief 读取列向量，识别可选的括号并检查结束符。
     */
    friend std::istream& operator>>(std::istream& is,
                                    vect<Dim, scalar, _Options>& v) {
      char term = 0;
      is >> std::ws;
      switch (is.peek()) {
        case '(':
          term = ')';
          is.ignore(1);
          break;
        case '[':
          term = ']';
          is.ignore(1);
          break;
        case '{':
          term = '}';
          is.ignore(1);
          break;
        default:
          break;
      }
      if (Dim == Eigen::Dynamic) {
        assert(term != 0 && "Dynamic vectors must be embraced");
        std::vector<scalar> temp;
        while (is.good() && is.peek() != term) {
          scalar x;
          is >> x;
          temp.push_back(x);
          if (is.peek() == ',') {
            is.ignore(1);
          }
        }
        v = vect::Map(temp.data(), temp.size());
      } else {
        for (int i = 0; i < v.size(); ++i) {
          is >> v[i];
          if (is.peek() == ',') {
            is.ignore(1);
          }
        }
      }
      if (term != 0) {
        char x;
        is >> x;
        if (x != term) {
          is.setstate(is.badbit);
        }
      }
      return is;
    }

    /**
     * @brief 借用末尾 dim 个元素，写入视图会修改原向量。
     */
    template <int dim>
    vectview<scalar, dim> tail() {
      BOOST_STATIC_ASSERT(0 < dim && dim <= DOF);
      return base::template tail<dim>();
    }
    /**
     * @brief 只读访问末尾 dim 个元素。
     */
    template <int dim>
    vectview<const scalar, dim> tail() const {
      BOOST_STATIC_ASSERT(0 < dim && dim <= DOF);
      return base::template tail<dim>();
    }
    /**
     * @brief 借用前 dim 个元素。
     */
    template <int dim>
    vectview<scalar, dim> head() {
      BOOST_STATIC_ASSERT(0 < dim && dim <= DOF);
      return base::template head<dim>();
    }
    /**
     * @brief 只读访问前 dim 个元素。
     */
    template <int dim>
    vectview<const scalar, dim> head() const {
      BOOST_STATIC_ASSERT(0 < dim && dim <= DOF);
      return base::template head<dim>();
    }
  };

  /**
   * @brief 矩阵状态，将元素按存储顺序映射为误差向量。
   */
  template <int M, int N, class _scalar = double,
            int _Options = Eigen::Matrix<_scalar, M, N>::Options>
  struct matrix : public Eigen::Matrix<_scalar, M, N, _Options> {
    typedef Eigen::Matrix<_scalar, M, N, _Options> base;
    enum { DOF = M * N, TYP = 4, DIM = 0 };
    typedef _scalar scalar;

    using base::operator=;

    /**
     * @brief 构造全零矩阵。
     */
    matrix() {
      base::setZero();
    }

    /**
     * @brief 复制 Eigen 表达式的计算结果。
     */
    template <typename OtherDerived>
    EIGEN_STRONG_INLINE matrix(const Eigen::MatrixBase<OtherDerived>& other)
        : base(other) {
    }

    /**
     * @brief 按矩阵存储顺序复制连续标量。
     */
    matrix(const scalar* src) : base(src) {
    }

    /**
     * @brief 将一维扰动按原矩阵形状映射后相加。
     */
    void boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      *this += scale * base::Map(vec.data());
    }
    /**
     * @brief 按存储顺序把矩阵差写入输出视图。
     */
    void boxminus(MTK::vectview<scalar, DOF> res, const matrix& other) const {
      base::Map(res.data()) = *this - other;
    }

    /**
     * @brief 保留复合状态的统一接口。该字段不是球面，输出零矩阵。
     */
    void S2_hat(Eigen::Matrix<scalar, 3, 3>& res) {
      res = Eigen::Matrix<scalar, 3, 3>::Zero();
    }

    /**
     * @brief 将传播量映射为矩阵再乘时间步长。
     */
    void oplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      *this += scale * base::Map(vec.data());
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
     * @brief 按原版矩阵顺序输出数值。
     */
    friend std::ostream& operator<<(std::ostream& os,
                                    const matrix<M, N, scalar, _Options>& mat) {
      for (int i = 0; i < DOF; ++i) {
        os << mat.data()[i] << " ";
      }
      return os;
    }
    /**
     * @brief 从输入流填充矩阵。
     */
    friend std::istream& operator>>(std::istream& is,
                                    matrix<M, N, scalar, _Options>& mat) {
      for (int i = 0; i < DOF; ++i) {
        is >> mat.data()[i];
      }
      return is;
    }
  };

  /**
   * @brief 实数状态，用加减法施加和恢复扰动。
   */
  template <class _scalar = double>
  struct Scalar {
    enum { DOF = 1, TYP = 5, DIM = 0 };
    typedef _scalar scalar;

    scalar value;

    /**
     * @brief 以指定数值构造实数状态。
     */
    Scalar(const scalar& initial = scalar(0)) : value(initial) {
    }
    /**
     * @brief 以只读方式借用数值。
     */
    operator const scalar&() const {
      return value;
    }
    /**
     * @brief 借用可写数值，写入会改变状态。
     */
    operator scalar&() {
      return value;
    }
    /**
     * @brief 覆盖保存的标量。
     */
    Scalar& operator=(const scalar& val) {
      value = val;
      return *this;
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
     * @brief 对标量变化率作一步积分。
     */
    void oplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      value += scale * vec[0];
    }

    /**
     * @brief 叠加缩放后的标量误差。
     */
    void boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      value += scale * vec[0];
    }
    /**
     * @brief 把两个标量的差写入首分量。
     */
    void boxminus(MTK::vectview<scalar, DOF> res, const Scalar& other) const {
      res[0] = *this - other;
    }
  };

  /**
   * @brief 正实数状态，用指数乘法保持正值，在对数域计算差。
   */
  template <class _scalar = double>
  struct PositiveScalar {
    enum { DOF = 1, TYP = 6, DIM = 0 };
    typedef _scalar scalar;

    scalar value;

    /**
     * @brief 构造严格为正的数，乘法单位元为 1。
     */
    PositiveScalar(const scalar& initial = scalar(1)) : value(initial) {
      assert(value > scalar(0));
    }
    /**
     * @brief 只读访问正实数。
     */
    operator const scalar&() const {
      return value;
    }
    /**
     * @brief 用严格正值更新内部数值。
     */
    PositiveScalar& operator=(const scalar& val) {
      assert(val > 0);
      value = val;
      return *this;
    }

    /**
     * @brief 在对数域叠加扰动，指数映射保持正性。
     */
    void boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      value *= std::exp(scale * vec[0]);
    }
    /**
     * @brief 用比值的自然对数恢复局部误差。
     */
    void boxminus(MTK::vectview<scalar, DOF> res,
                  const PositiveScalar& other) const {
      res[0] = std::log(*this / other);
    }

    /**
     * @brief 按相对变化率作指数传播。
     */
    void oplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      value *= std::exp(scale * vec[0]);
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
     * @brief 读取正实数并检查正值约束。
     */
    friend std::istream& operator>>(std::istream& is,
                                    PositiveScalar<scalar>& s) {
      is >> s.value;
      assert(s.value > 0);
      return is;
    }
  };

  /**
   * @brief 复数状态，按实部、虚部的顺序分配两个误差分量。
   */
  template <class _scalar = double>
  struct Complex : public std::complex<_scalar> {
    enum { DOF = 2, TYP = 7, DIM = 0 };
    typedef _scalar scalar;

    typedef std::complex<scalar> Base;

    /**
     * @brief 从标准复数复制实部和虚部。
     */
    Complex(const Base& value) : Base(value) {
    }
    /**
     * @brief 用实部和虚部构造复数。
     */
    Complex(const scalar& re = 0.0, const scalar& im = 0.0) : Base(re, im) {
    }
    /**
     * @brief 依次读取二维视图的实部和虚部。
     */
    Complex(const MTK::vectview<const scalar, 2>& in) : Base(in[0], in[1]) {
    }
    /**
     * @brief 从至少含两个元素的表达式构造复数。
     */
    template <class Derived>
    Complex(const Eigen::DenseBase<Derived>& in) : Base(in[0], in[1]) {
    }

    /**
     * @brief 独立修正实部和虚部。
     */
    void boxplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      Base::real() += scale * vec[0];
      Base::imag() += scale * vec[1];
    };
    /**
     * @brief 按实部、虚部写回两个误差。
     */
    void boxminus(MTK::vectview<scalar, DOF> res, const Complex& other) const {
      Complex diff = *this - other;
      res << diff.real(), diff.imag();
    }

    /**
     * @brief 保留复合状态的统一接口。该字段不是球面，输出零矩阵。
     */
    void S2_hat(Eigen::Matrix<scalar, 3, 3>& res) {
      res = Eigen::Matrix<scalar, 3, 3>::Zero();
    }

    /**
     * @brief 按两维变化率推进复数。
     */
    void oplus(MTK::vectview<const scalar, DOF> vec, scalar scale = 1) {
      Base::real() += scale * vec[0];
      Base::imag() += scale * vec[1];
    };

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
     * @brief 返回实部与虚部的平方和。
     */
    scalar squaredNorm() const {
      return std::pow(Base::real(), 2) + std::pow(Base::imag(), 2);
    }

    /**
     * @brief 按 0 为实部、1 为虚部读取。
     */
    const scalar& operator()(int i) const {
      assert(0 <= i && i < 2 && "Index out of range");
      return i == 0 ? Base::real() : Base::imag();
    }
    /**
     * @brief 按 0 为实部、1 为虚部访问。
     */
    scalar& operator()(int i) {
      assert(0 <= i && i < 2 && "Index out of range");
      return i == 0 ? Base::real() : Base::imag();
    }
  };

  namespace internal {

    template <int dim, class Scalar, int Options>
    struct UnalignedType<vect<dim, Scalar, Options> > {
      typedef vect<dim, Scalar, Options | Eigen::DontAlign> type;
    };

  }  // namespace internal

}  // namespace MTK

#endif
