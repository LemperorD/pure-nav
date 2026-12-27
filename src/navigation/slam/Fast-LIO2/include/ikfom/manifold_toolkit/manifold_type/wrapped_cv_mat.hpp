/**
 * @file wrapped_cv_mat.hpp
 * @brief 旧版 OpenCV 矩阵适配。
 */
#ifndef WRAPPED_CV_MAT_HPP_
#define WRAPPED_CV_MAT_HPP_

#include <opencv2/core/core_c.h>

#include <Eigen/Core>

#include "vect.hpp"

namespace MTK {
  inline namespace fastlio2_ikfom {

  /**
   * @brief 将浮点类型映射为 OpenCV 的元素深度。
   */
  template <class f_type>
  struct cv_f_type;

  template <>
  struct cv_f_type<double> {
    enum { value = CV_64F };
  };

  template <>
  struct cv_f_type<float> {
    enum { value = CV_32F };
  };

  /**
   * @brief 在 Eigen 矩阵存储上建立 CvMat 表头。
   * @note 表头借用矩阵内存，不能在矩阵销毁后继续使用。
   */
  template <int rows, int cols, class f_type = double>
  class cv_mat : public matrix<rows, cols, f_type,
                               cols == 1 ? Eigen::ColMajor : Eigen::RowMajor> {
    typedef matrix<rows, cols, f_type,
                   cols == 1 ? Eigen::ColMajor : Eigen::RowMajor>
        base_type;
    enum { type_ = cv_f_type<f_type>::value };
    CvMat cv_mat_;

  public:
    /**
     * @brief 建立指向自身矩阵缓冲区的 CvMat 表头。
     */
    cv_mat() {
      cv_mat_ = cvMat(rows, cols, type_, base_type::data());
    }

    /**
     * @brief 复制数值后重新绑定表头，避免指向源对象。
     */
    cv_mat(const cv_mat& oth) : base_type(oth) {
      cv_mat_ = cvMat(rows, cols, type_, base_type::data());
    }

    /**
     * @brief 先计算矩阵表达式，再借用结果的内存。
     */
    template <class Derived>
    cv_mat(const Eigen::MatrixBase<Derived>& value) : base_type(value) {
      cv_mat_ = cvMat(rows, cols, type_, base_type::data());
    }

    /**
     * @brief 只更新数值，保留表头与当前对象的绑定。
     */
    template <class Derived>
    cv_mat& operator=(const Eigen::MatrixBase<Derived>& value) {
      base_type::operator=(value);
      return *this;
    }

    /**
     * @brief 复制矩阵元素，避免复制对方的数据指针。
     */
    cv_mat& operator=(const cv_mat& value) {
      base_type::operator=(value);
      return *this;
    }

    /**
     * @brief 取地址运算返回 CvMat 表头。需要对象本身的地址时使用
     * std::addressof。
     */
    CvMat* operator&() {
      return &cv_mat_;
    }
    /**
     * @brief 只读借用表头，不能释放它管理的矩阵数据。
     */
    const CvMat* operator&() const {
      return &cv_mat_;
    }
  };

  }  // namespace fastlio2_ikfom
}  // namespace MTK

#endif
