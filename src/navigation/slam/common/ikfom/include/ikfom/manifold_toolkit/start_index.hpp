/**
 * @file start_index.hpp
 * @brief 子状态的索引与切片。
 */
#ifndef GET_START_INDEX_H_
#define GET_START_INDEX_H_

#include <Eigen/Core>

#include "src/VectorView.hpp"
#include "src/sub_manifold.hpp"

namespace ikfom::manifold {
  // 以速度为例，&State::vel 的成员指针类型携带起点 12。函数无需读取任何状态值。

  /**
   * @brief 从成员指针类型推导误差起点。例如传入 &State::vel 得到 12。
   */
  template <class Base, class T, int idx, int dim>
  int getStartIdx(ikfom::manifold::SubManifold<T, idx, dim> Base::*) {
    return idx;
  }

  /**
   * @brief 取传播起点。前面有球面字段时它可能与 idx 不同。
   */
  template <class Base, class T, int idx, int dim>
  int getStartIdx_(ikfom::manifold::SubManifold<T, idx, dim> Base::*) {
    return dim;
  }

  /**
   * @brief 读取原类型的误差自由度。
   */
  template <class Base, class T, int idx, int dim>
  int getDof(ikfom::manifold::SubManifold<T, idx, dim> Base::*) {
    return T::DOF;
  }
  /**
   * @brief 读取原类型的传播维度，球面返回 3。
   */
  template <class Base, class T, int idx, int dim>
  int getDim(ikfom::manifold::SubManifold<T, idx, dim> Base::*) {
    return T::DIM;
  }

  /**
   * @brief 只设置对应误差段的对角线，常用于初始化方差。
   */
  template <class Base, class T, int idx, int dim>
  void setDiagonal(
      Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>& cov,
      ikfom::manifold::SubManifold<T, idx, dim> Base::*,
      const typename Base::scalar& val) {
    cov.diagonal().template segment<T::DOF>(idx).setConstant(val);
  }

  /**
   * @brief 按传播起点和长度设置对角线。
   */
  template <class Base, class T, int idx, int dim>
  void setDiagonal_(
      Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>& cov,
      ikfom::manifold::SubManifold<T, idx, dim> Base::*,
      const typename Base::scalar& val) {
    cov.diagonal().template segment<T::DIM>(dim).setConstant(val);
  }

  /**
   * @brief 借用两个误差段交叉处的矩阵块。
   */
  template <class Base, class T1, int idx1, int dim1, class T2, int idx2,
            int dim2>
  typename ikfom::manifold::internal::CovBlock<Base, T1, T2>::Type subblock(
      Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>& cov,
      ikfom::manifold::SubManifold<T1, idx1, dim1> Base::*,
      ikfom::manifold::SubManifold<T2, idx2, dim2> Base::*) {
    return cov.template block<T1::DOF, T2::DOF>(idx1, idx2);
  }

  /**
   * @brief 按传播坐标借用矩阵块。
   */
  template <class Base, class T1, int idx1, int dim1, class T2, int idx2,
            int dim2>
  typename ikfom::manifold::internal::CovBlock_<Base, T1, T2>::Type subblock_(
      Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>& cov,
      ikfom::manifold::SubManifold<T1, idx1, dim1> Base::*,
      ikfom::manifold::SubManifold<T2, idx2, dim2> Base::*) {
    return cov.template block<T1::DIM, T2::DIM>(dim1, dim2);
  }

  /**
   * @brief 取两个状态之间的交叉协方差块。
   */
  template <typename Base1, typename Base2, typename T1, typename T2, int idx1,
            int idx2, int dim1, int dim2>
  typename ikfom::manifold::internal::CrossCovBlock<Base1, Base2, T1, T2>::Type
  subblock(Eigen::Matrix<typename Base1::scalar, Base1::DOF, Base2::DOF>& cov,
           ikfom::manifold::SubManifold<T1, idx1, dim1> Base1::*,
           ikfom::manifold::SubManifold<T2, idx2, dim2> Base2::*) {
    return cov.template block<T1::DOF, T2::DOF>(idx1, idx2);
  }

  /**
   * @brief 取两个状态在传播坐标下的交叉块。
   */
  template <typename Base1, typename Base2, typename T1, typename T2, int idx1,
            int idx2, int dim1, int dim2>
  typename ikfom::manifold::internal::CrossCovBlock_<Base1, Base2, T1, T2>::Type
  subblock_(Eigen::Matrix<typename Base1::scalar, Base1::DIM, Base2::DIM>& cov,
            ikfom::manifold::SubManifold<T1, idx1, dim1> Base1::*,
            ikfom::manifold::SubManifold<T2, idx2, dim2> Base2::*) {
    return cov.template block<T1::DIM, T2::DIM>(dim1, dim2);
  }

  /**
   * @brief 取单个字段在传播坐标下的方块。
   */
  template <class Base, class T, int idx, int dim>
  typename ikfom::manifold::internal::CovBlock_<Base, T, T>::Type subblock_(
      Eigen::Matrix<typename Base::scalar, Base::DIM, Base::DIM>& cov,
      ikfom::manifold::SubManifold<T, idx, dim> Base::*) {
    return cov.template block<T::DIM, T::DIM>(dim, dim);
  }

  /**
   * @brief 取单个字段的误差协方差块。
   */
  template <class Base, class T, int idx, int dim>
  typename ikfom::manifold::internal::CovBlock<Base, T, T>::Type subblock(
      Eigen::Matrix<typename Base::scalar, Base::DOF, Base::DOF>& cov,
      ikfom::manifold::SubManifold<T, idx, dim> Base::*) {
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
  VectorView<typename Base::scalar, T::DIM> subvector_impl_(
      VectorView<typename Base::scalar, Base::DIM> vec,
      SubManifold<T, idx, dim> Base::*) {
    return vec.template segment<T::DIM>(dim);
  }

  /**
   * @brief 误差向量从 idx 开始取 T::DOF 项。视图仍指向原向量。
   */
  template <class Base, class T, int idx, int dim>
  VectorView<typename Base::scalar, T::DOF> subvector_impl(
      VectorView<typename Base::scalar, Base::DOF> vec,
      SubManifold<T, idx, dim> Base::*) {
    return vec.template segment<T::DOF>(idx);
  }

  /**
   * @brief 分出传给 oplus 的传播量。成员指针仅参与类型推导。
   */
  template <class Scalar, int BaseDIM, class Base, class T, int idx, int dim>
  VectorView<Scalar, T::DIM> subvector_(VectorView<Scalar, BaseDIM> vec,
                                        SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl_(vec, ptr);
  }

  /**
   * @brief 分出传给 boxplus 或 boxminus 的误差段。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  VectorView<Scalar, T::DOF> subvector(VectorView<Scalar, BaseDOF> vec,
                                       SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(vec, ptr);
  }

  /**
   * @brief 对可写 Eigen 列向量直接建立误差视图。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  VectorView<Scalar, T::DOF> subvector(Eigen::Matrix<Scalar, BaseDOF, 1>& vec,
                                       SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(VectorView<Scalar, BaseDOF>(vec), ptr);
  }

  /**
   * @brief 对可写 Eigen 列向量直接建立传播视图。
   */
  template <class Scalar, int BaseDIM, class Base, class T, int idx, int dim>
  VectorView<Scalar, T::DIM> subvector_(Eigen::Matrix<Scalar, BaseDIM, 1>& vec,
                                        SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl_(VectorView<Scalar, BaseDIM>(vec), ptr);
  }

  /**
   * @brief 只读访问传播分量。
   */
  template <class Scalar, int BaseDIM, class Base, class T, int idx, int dim>
  VectorView<const Scalar, T::DIM> subvector_(
      const Eigen::Matrix<Scalar, BaseDIM, 1>& vec,
      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl_(VectorView<const Scalar, BaseDIM>(vec), ptr);
  }

  /**
   * @brief 只读访问误差分量。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  VectorView<const Scalar, T::DOF> subvector(
      const Eigen::Matrix<Scalar, BaseDOF, 1>& vec,
      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(VectorView<const Scalar, BaseDOF>(vec), ptr);
  }

  /**
   * @brief 在只读视图上按自由度截取误差分量。
   */
  template <class Base, class T, int idx, int dim>
  VectorView<const typename Base::scalar, T::DOF> subvector_impl(
      const VectorView<const typename Base::scalar, Base::DOF> cvec,
      SubManifold<T, idx, dim> Base::*) {
    return cvec.template segment<T::DOF>(idx);
  }

  /**
   * @brief 在只读视图上按传播维度截取分量。
   */
  template <class Base, class T, int idx, int dim>
  VectorView<const typename Base::scalar, T::DIM> subvector_impl_(
      const VectorView<const typename Base::scalar, Base::DIM> cvec,
      SubManifold<T, idx, dim> Base::*) {
    return cvec.template segment<T::DIM>(dim);
  }

  /**
   * @brief 从只读视图中借用子状态误差段。
   */
  template <class Scalar, int BaseDOF, class Base, class T, int idx, int dim>
  VectorView<const Scalar, T::DOF> subvector(
      const VectorView<const Scalar, BaseDOF> cvec,
      SubManifold<T, idx, dim> Base::* ptr) {
    return subvector_impl(cvec, ptr);
  }

}  // namespace ikfom::manifold

#endif
