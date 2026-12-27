/**
 * @file sub_manifold.hpp
 * @brief 带索引的子流形。
 */
#ifndef SUBMANIFOLD_HPP_
#define SUBMANIFOLD_HPP_

#include "vect_view.hpp"

namespace MTK {
  inline namespace fastlio2_ikfom {

  /**
   * @brief 将子状态的值与两套起始下标绑定，继承 T 的流形运算。
   * @tparam T 原流形类型，如 vect<3>。
   * @tparam idx 在误差向量中的起点，长度为 T::DOF。
   * @tparam dim 在传播向量中的起点，长度为 T::DIM。
   * @note 此处 DIM 是起点，遮蔽了基类表示长度的 T::DIM。
   */
  template <class T, int idx, int dim>
  struct SubManifold : public T {
    // 例如速度是 SubManifold<Vec3,12,12>。12 是切片起点，长度从 Vec3 取得。
    enum { IDX = idx, INDEX = idx, DIM = dim };

    typedef T type;

    /**
     * @brief 显式构造时把参数传给基类。
     */
    template <class X>
    explicit SubManifold(const X& t) : T(t) {
    }

    /**
     * @brief 允许原流形对象隐式转换成携带下标的子状态。
     */
    SubManifold(const T& t) : T(t) {
    }

    /**
     * @brief 引入基类赋值运算符，避免派生类的同名函数隐藏它们。
     */
    using T::operator=;
  };

  }  // namespace fastlio2_ikfom
}  // namespace MTK

#endif
