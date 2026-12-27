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
 * @file start_index.hpp
 * @brief 子状态的索引与切片。
 */
#ifndef GET_START_INDEX_H_
#define GET_START_INDEX_H_

#include <Eigen/Core>

#include "src/sub_manifold.hpp"
#include "src/vect_view.hpp"

namespace MTK {
  // 以速度为例，&State::vel 的成员指针类型携带起点 12。函数无需读取任何状态值。

  /**
   * @brief 从成员指针类型推导误差起点。例如传入 &State::vel 得到 12。
   */
  template <class Base, class T, int idx, int dim>
  int getStartIdx(MTK::SubManifold<T, idx, dim> Base::*) {
    return idx;
  }

  /**
   * @brief 取传播起点。前面有球面字段时它可能与 idx 不同。
   */
  template <class Base, class T, int idx, int dim>
  int getStartIdx_(MTK::SubManifold<T, idx, dim> Base::*) {
    return dim;
  }

  /**
   * @brief 读取原类型的误差自由度。
   */
  template <class Base, class T, int idx, int dim>
  int getDof(MTK::SubManifold<T, idx, dim> Base::*) {
    return T::DOF;
  }
  /**
   * @brief 读取原类型的传播维度，球面返回 3。
   */
  template <class Base, class T, int idx, int dim>
  int getDim(MTK::SubManifold<T, idx, dim> Base::*) {
    return T::DIM;
  }

  /**
   * @brief 只设置对应误差段的对角线，常用于初始化方差。
   */
  template <class Base, class T, int idx, int dim>
  void setDiagonal(
      Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>& cov,
      MTK::SubManifold<T, idx, dim> Base::*, const typename Base::scalar& val) {
    cov.diagonal().template segment<T::DOF>(idx).setConstant(val);
  }

  /**
   * @brief 按传播起点和长度设置对角线。
   */
  template <class Base, class T, int idx, int dim>
  void setDiagonal_(
      Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>& cov,
      MTK::SubManifold<T, idx, dim> Base::*, const typename Base::scalar& val) {
    cov.diagonal().template segment<T::DIM>(dim).setConstant(val);
  }

  /**
   * @brief 借用两个误差段交叉处的矩阵块。
   */
  template <class Base, class T1, int idx1, int dim1, class T2, int idx2,
            int dim2>
  typename MTK::internal::CovBlock<Base, T1, T2>::Type subblock(
      Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>& cov,
      MTK::SubManifold<T1, idx1, dim1> Base::*,
      MTK::SubManifold<T2, idx2, dim2> Base::*) {
    return cov.template block<T1::DOF, T2::DOF>(idx1, idx2);
  }

  /**
   * @brief 按传播坐标借用矩阵块。
   */
  template <class Base, class T1, int idx1, int dim1, class T2, int idx2,
            int dim2>
  typename MTK::internal::CovBlock_<Base, T1, T2>::Type subblock_(
      Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>& cov,
      MTK::SubManifold<T1, idx1, dim1> Base::*,
      MTK::SubManifold<T2, idx2, dim2> Base::*) {
    return cov.template block<T1::DIM, T2::DIM>(dim1, dim2);
  }

  /**
   * @brief 取两个状态之间的交叉协方差块。
   */
  template <typename Base1, typename Base2, typename T1, typename T2, int idx1,
            int idx2, int dim1, int dim2>
  typename MTK::internal::CrossCovBlock<Base1, Base2, T1, T2>::Type subblock(
      Eigen::Matrix<typename Base1::scalar, Base1::DOF, Base2::DOF>& cov,
      MTK::SubManifold<T1, idx1, dim1> Base1::*,
      MTK::SubManifold<T2, idx2, dim2> Base2::*) {
    return cov.template block<T1::DOF, T2::DOF>(idx1, idx2);
  }

  /**
   * @brief 取两个状态在传播坐标下的交叉块。
   */
  template <typename Base1, typename Base2, typename T1, typename T2, int idx1,
            int idx2, int dim1, int dim2>
  typename MTK::internal::CrossCovBlock_<Base1, Base2, T1, T2>::Type subblock_(
      Eigen::Matrix<typename Base1::scalar, Base1::DIM, Base2::DIM>& cov,
      MTK::SubManifold<T1, idx1, dim1> Base1::*,
      MTK::SubManifold<T2, idx2, dim2> Base2::*) {
    return cov.template block<T1::DIM, T2::DIM>(dim1, dim2);
  }

  /**
   * @brief 取单个字段在传播坐标下的方块。
   */
  template <class Base, class T, int idx, int dim>
  typename MTK::internal::CovBlock_<Base, T, T>::Type subblock_(
      Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>& cov,
      MTK::SubManifold<T, idx, dim> Base::*) {
    return cov.template block<T::DIM, T::DIM>(dim, dim);
  }

  /**
   * @brief 取单个字段的误差协方差块。
   */
  template <class Base, class T, int idx, int dim>
  typename MTK::internal::CovBlock<Base, T, T>::Type subblock(
      Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>& cov,
      MTK::SubManifold<T, idx, dim> Base::*) {
    return cov.template block<T::DOF, T::DOF>(idx, idx);
  }

  /**
   * @brief 根据状态自由度生成方阵类型，FAST-LIO2 中为 23 行 23 列。
   */
  template <typename Base>
  class get_cov {
  public:
    typedef Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF> type;
    typedef const Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>
        const_type;
  };

  /**
   * @brief 根据传播维度生成方阵类型。
   */
  template <typename Base>
  class get_cov_ {
  public:
    typedef Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM> type;
    typedef const Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>
        const_type;
  };

  /**
   * @brief 按两个状态的自由度生成交叉协方差类型。
   */
  template <typename Base1, typename Base2>
  class get_cross_cov {
  public:
    typedef Eigen::Matrix<typename Base1::scalar, Base1::DOF, Base2::DOF> type;
    typedef const type const_type;
  };

  /**
   * @brief 按两个状态的传播维度生成交叉矩阵类型。
   */
  template <typename Base1, typename Base2>
  class get_cross_cov_ {
  public:
    typedef Eigen::Matrix<typename Base1::scalar, Base1::DIM, Base2::DIM> type;
    typedef const type const_type;
  };

  /**
   * @brief 传播向量从 dim 开始取 T::DIM 项。template 表明 segment 是成员模板。
   */
  template <class Base, class T, int idx, int dim>
  vectview<typename Base::scalar, T::DIM> subvector_impl_(
      vectview<typename Base::scalar, Base::DIM> vec,
      SubManifold<T, idx, dim> Base::*) {
    return vec.template segment<T::DIM>(dim);
  }

  /**
   * @brief 误差向量从 idx 开始取 T::DOF 项。视图仍指向原向量。
   */
  template <class Base, class T, int idx, int dim>
  vectview<typename Base::scalar, T::DOF> subvector_impl(
      vectview<typename Base::scalar, Base::DOF> vec,
      SubManifold<T, idx, dim> Base::*) {
    return vec.template segment<T::DOF>(idx);
  }

  /**
   * @brief 分出传给 oplus 的传播量。成员指针仅参与类型推导。
   */
  template <class Scalar, int BaseDIM, class Base, class T, int idx, int dim>
  vectview<Scalar, T::DIM> subvector_(vectview<Scalar, BaseDIM> vec,
                                      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl_(vec, ptr);
  }

  /**
   * @brief 分出传给 boxplus 或 boxminus 的误差段。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  vectview<Scalar, T::DOF> subvector(vectview<Scalar, BaseDOF> vec,
                                     SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(vec, ptr);
  }

  /**
   * @brief 对可写 Eigen 列向量直接建立误差视图。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  vectview<Scalar, T::DOF> subvector(Eigen::Matrix<Scalar, BaseDOF, 1>& vec,
                                     SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(vectview<Scalar, BaseDOF>(vec), ptr);
  }

  /**
   * @brief 对可写 Eigen 列向量直接建立传播视图。
   */
  template <class Scalar, int BaseDIM, class Base, class T, int idx, int dim>
  vectview<Scalar, T::DIM> subvector_(Eigen::Matrix<Scalar, BaseDIM, 1>& vec,
                                      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl_(vectview<Scalar, BaseDIM>(vec), ptr);
  }

  /**
   * @brief 只读访问传播分量。
   */
  template <class Scalar, int BaseDIM, class Base, class T, int idx, int dim>
  vectview<const Scalar, T::DIM> subvector_(
      const Eigen::Matrix<Scalar, BaseDIM, 1>& vec,
      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl_(vectview<const Scalar, BaseDIM>(vec), ptr);
  }

  /**
   * @brief 只读访问误差分量。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  vectview<const Scalar, T::DOF> subvector(
      const Eigen::Matrix<Scalar, BaseDOF, 1>& vec,
      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(vectview<const Scalar, BaseDOF>(vec), ptr);
  }

  /**
   * @brief 在只读视图上按自由度截取误差分量。
   */
  template <class Base, class T, int idx, int dim>
  vectview<const typename Base::scalar, T::DOF> subvector_impl(
      const vectview<const typename Base::scalar, Base::DOF> cvec,
      SubManifold<T, idx, dim> Base::*) {
    return cvec.template segment<T::DOF>(idx);
  }

  /**
   * @brief 在只读视图上按传播维度截取分量。
   */
  template <class Base, class T, int idx, int dim>
  vectview<const typename Base::scalar, T::DIM> subvector_impl_(
      const vectview<const typename Base::scalar, Base::DIM> cvec,
      SubManifold<T, idx, dim> Base::*) {
    return cvec.template segment<T::DIM>(dim);
  }

  /**
   * @brief 从只读视图中借用子状态误差段。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  vectview<const Scalar, T::DOF> subvector(
      const vectview<const Scalar, BaseDOF> cvec,
      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(cvec, ptr);
  }

}  // namespace MTK

#endif
