/*
 *  Copyright (c) 2019--2023, The University of Hong Kong
 *  All rights reserved.
 *
 *  Author: Dongjiao HE <hdj65822@connect.hku.hk>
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

#ifndef __MEKFOM_UTIL_HPP__
#define __MEKFOM_UTIL_HPP__

#include <Eigen/Core>

#include "../manifold_toolkit/src/mtkmath.hpp"
namespace esekfom {
  inline namespace fastlio2_ikfom {

  /**
   * @brief 比较两个模板参数的类型，默认不同。
   */
  template <typename T1, typename T2>
  class is_same {
  public:
    operator bool() {
      return false;
    }
  };
  /**
   * @brief 两个类型完全相同时选择此偏特化。
   */
  template <typename T1>
  class is_same<T1, T1> {
  public:
    operator bool() {
      return true;
    }
  };

  /**
   * @brief 检查是否为双精度浮点类型。
   */
  template <typename T>
  class is_double {
  public:
    operator bool() {
      return false;
    }
  };

  /**
   * @brief 双精度特化返回真。
   */
  template <>
  class is_double<double> {
  public:
    operator bool() {
      return true;
    }
  };

  /**
   * @brief 恒等映射，按值返回输入。
   */
  template <typename T>
  static T id(const T& x) {
    return x;
  }

  }  // namespace fastlio2_ikfom
}  // namespace esekfom

#endif  // __MEKFOM_UTIL_HPP__
