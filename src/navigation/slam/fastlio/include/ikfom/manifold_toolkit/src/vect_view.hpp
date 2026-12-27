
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
 * @file vect_view.hpp
 * @brief 向量视图与矩阵分块。
 */
#ifndef VECTVIEW_HPP_
#define VECTVIEW_HPP_

#include <Eigen/Core>

namespace MTK {

  namespace internal {
    /**
     * @brief 按两个子状态的自由度确定协方差块的行列数。
     */
    template <class Base, class T1, class T2>
    struct CovBlock {
      typedef typename Eigen::Block<
          Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>, T1::DOF,
          T2::DOF>
          Type;
      typedef typename Eigen::Block<
          const Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>,
          T1::DOF, T2::DOF>
          ConstType;
    };

    /**
     * @brief 带下划线的版本按传播维度 DIM 分块。
     */
    template <class Base, class T1, class T2>
    struct CovBlock_ {
      typedef typename Eigen::Block<
          Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>, T1::DIM,
          T2::DIM>
          Type;
      typedef typename Eigen::Block<
          const Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>,
          T1::DIM, T2::DIM>
          ConstType;
    };

    /**
     * @brief 行和列来自两个不同状态时使用交叉协方差块。
     */
    template <typename Base1, typename Base2, typename T1, typename T2>
    struct CrossCovBlock {
      typedef typename Eigen::Block<
          Eigen::Matrix<typename Base1::scalar, Base1::DOF, Base2::DOF>,
          T1::DOF, T2::DOF>
          Type;
      typedef typename Eigen::Block<
          const Eigen::Matrix<typename Base1::scalar, Base1::DOF, Base2::DOF>,
          T1::DOF, T2::DOF>
          ConstType;
    };

    /**
     * @brief 按两个状态的传播维度取交叉块。
     */
    template <typename Base1, typename Base2, typename T1, typename T2>
    struct CrossCovBlock_ {
      typedef typename Eigen::Block<
          Eigen::Matrix<typename Base1::scalar, Base1::DIM, Base2::DIM>,
          T1::DIM, T2::DIM>
          Type;
      typedef typename Eigen::Block<
          const Eigen::Matrix<typename Base1::scalar, Base1::DIM, Base2::DIM>,
          T1::DIM, T2::DIM>
          ConstType;
    };

    /**
     * @brief 从列向量类型推导可写与只读的 Eigen::Map。
     */
    template <class scalar, int dim>
    struct VectviewBase {
      typedef Eigen::Matrix<scalar, dim, 1> matrix_type;
      typedef typename matrix_type::MapType Type;
      typedef typename matrix_type::ConstMapType ConstType;
    };

    /**
     * @brief 默认沿用原类型，特殊类型可通过偏特化关闭对齐。
     */
    template <class T>
    struct UnalignedType {
      typedef T type;
    };
  }  // namespace internal

  /**
   * @brief 可写的连续向量视图。按值传参复制视图，写入直接作用于原数组。
   * @pre 原数组必须连续，且在视图使用期间保持有效。
   */
  template <class scalar, int dim>
  class vectview : public internal::VectviewBase<scalar, dim>::Type {
    typedef internal::VectviewBase<scalar, dim> VectviewBase;

  public:
    typedef typename VectviewBase::matrix_type matrix_type;

    typedef typename VectviewBase::Type base;

    /**
     * @brief 从首地址映射 dim_ 个标量，不申请或释放内存。
     */
    explicit vectview(scalar* data, int dim_ = dim) : base(data, dim_) {
    }

    /**
     * @brief 借用列向量的存储。
     */
    vectview(matrix_type& m) : base(m.data(), m.size()) {
    }

    /**
     * @brief 复制视图，仍指向同一组数值。
     */
    vectview(const vectview& v) : base(v) {
    }

    /**
     * @brief 映射 segment 返回的连续向量块，例如速度误差段。
     */
    template <class Base>
    vectview(Eigen::VectorBlock<Base, dim> block)
        : base(&block.coeffRef(0), block.size()) {
    }
    /**
     * @brief 映射连续单列块，不支持跨步取样。
     */
    template <class Base, bool PacketAccess>
    vectview(Eigen::Block<Base, dim, 1, PacketAccess> block)
        : base(&block.coeffRef(0), block.size()) {
    }

    /**
     * @brief 引入基类赋值运算符，使视图能接收 Eigen 表达式。
     */
    using base::operator=;

    /**
     * @brief 借用可写首地址，视图不负责释放底层内存。
     */
    scalar* data() {
      return const_cast<scalar*>(base::data());
    }
  };

  /**
   * @brief 只读偏特化。const 修饰底层元素，禁止通过该视图写回。
   * @note 不要在表达式临时对象销毁后继续持有视图。
   */
  template <class scalar, int dim>
  class vectview<const scalar, dim>
      : public internal::VectviewBase<scalar, dim>::ConstType {
    typedef internal::VectviewBase<scalar, dim> VectviewBase;

  public:
    typedef typename VectviewBase::matrix_type matrix_type;

    typedef typename VectviewBase::ConstType base;

    /**
     * @brief 从连续地址构造只读视图，dim_ 必须与实际长度一致。
     */
    explicit vectview(const scalar* data, int dim_ = dim) : base(data, dim_) {
    }

    /**
     * @brief 借用列向量的连续存储，原向量不能先销毁。
     */
    template <int options>
    vectview(const Eigen::Matrix<scalar, dim, 1, options>& m) : base(m.data()) {
    }

    /**
     * @brief 按内存顺序把行向量视为一列，不复制元素。
     */
    template <int options, int phony>
    vectview(const Eigen::Matrix<scalar, 1, dim, options, phony>& m)
        : base(m.data()) {
    }

    /**
     * @brief 可写视图能转成只读视图，反向转换不允许。
     */
    vectview(vectview<scalar, dim> x) : base(x.data()) {
    }

    /**
     * @brief 复用只读映射的地址和长度。
     */
    vectview(const base& x) : base(x) {
    }

    /**
     * @brief 从连续的向量段借用首地址。
     */
    template <class Base>
    vectview(Eigen::VectorBlock<Base, dim> block) : base(&block.coeffRef(0)) {
    }
    /**
     * @brief 单列块的元素间距必须为一个标量。
     */
    template <class Base, bool PacketAccess>
    vectview(Eigen::Block<Base, dim, 1, PacketAccess> block)
        : base(&block.coeffRef(0)) {
    }
  };

}  // namespace MTK

#endif
