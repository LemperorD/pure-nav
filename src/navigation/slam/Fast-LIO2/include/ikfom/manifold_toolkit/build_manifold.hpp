/**
 * @file build_manifold.hpp
 * @brief 生成复合状态。
 */
#ifndef IKFOM_AUTOCONSTRUCT_HPP_
#define IKFOM_AUTOCONSTRUCT_HPP_

#include <Eigen/Core>
#include <boost/preprocessor/cat.hpp>
#include <boost/preprocessor/seq.hpp>
#include <iostream>
#include <vector>

#include "src/sub_manifold.hpp"
#include "start_index.hpp"

// 先看文件末尾的入口宏，再回来追踪每个字段如何展开。
#ifndef PARSED_BY_DOXYGEN

/**
 * @brief 展开一组双括号中的类型和字段名，再交给指定宏处理。
 */
#define IKFOM_APPLY_MACRO_ON_TUPLE(r, macro, tuple) macro tuple

#define IKFOM_TRANSFORM_COMMA(macro, entries)                                  \
  BOOST_PP_SEQ_ENUM(                                                           \
      BOOST_PP_SEQ_TRANSFORM_S(1, IKFOM_APPLY_MACRO_ON_TUPLE, macro, entries))

#define IKFOM_TRANSFORM(macro, entries)                                  \
  BOOST_PP_SEQ_FOR_EACH_R(1, IKFOM_APPLY_MACRO_ON_TUPLE, macro, entries)

#define IKFOM_CONSTRUCTOR_ARG(type, id) const type& initial_##id = type()
#define IKFOM_CONSTRUCTOR_COPY(type, id) id(initial_##id)
/**
 * @brief 按字段切分向量。误差用 subvector，传播用带下划线的 subvector_。
 */
#define IKFOM_BOXPLUS(type, id)                                      \
  id.boxplus(ikfom::manifold::subvector(__vec, &self::id), __scale);
#define IKFOM_OPLUS(type, id)                                       \
  id.oplus(ikfom::manifold::subvector_(__vec, &self::id), __scale);
#define IKFOM_BOXMINUS(type, id)                                       \
  id.boxminus(ikfom::manifold::subvector(__res, &self::id), __oth.id);
#define IKFOM_S2_hat(type, id) \
  if (id.IDX == idx) {         \
    id.S2_hat(res);            \
  }
#define IKFOM_S2_Nx_yy(type, id) \
  if (id.IDX == idx) {           \
    id.S2_Nx_yy(res);            \
  }
#define IKFOM_S2_Mx(type, id) \
  if (id.IDX == idx) {        \
    id.S2_Mx(res, dx);        \
  }
#define IKFOM_OSTREAM(type, id) << __var.id << " "
#define IKFOM_ISTREAM(type, id) >> __var.id
/**
 * @brief 按 TYP 登记字段起点，供滤波器分别处理球面、旋转和欧氏量。
 */
#define IKFOM_S2_state(type, id)                        \
  if (id.TYP == 1) {                                    \
    S2_state.push_back(std::make_pair(id.IDX, id.DIM)); \
  }
#define IKFOM_SO3_state(type, id)                          \
  if (id.TYP == 2) {                                       \
    (SO3_state).push_back(std::make_pair(id.IDX, id.DIM)); \
  }
#define IKFOM_vect_state(type, id)                                             \
  if (id.TYP == 0) {                                                           \
    (vect_state)                                                               \
        .push_back(std::make_pair(std::make_pair(id.IDX, id.DIM), type::DOF)); \
  }

/**
 * @brief 从两个零起点开始遍历字段，每轮生成成员，再累加两种长度。
 */
#define IKFOM_SUBVARLIST(seq, S2state, SO3state)                               \
  BOOST_PP_FOR_1((BOOST_PP_SEQ_SIZE(seq), BOOST_PP_SEQ_HEAD(seq),              \
                  BOOST_PP_SEQ_TAIL(seq)(~), 0, 0, S2state, SO3state),         \
                 IKFOM_ENTRIES_TEST, IKFOM_ENTRIES_NEXT, IKFOM_ENTRIES_OUTPUT)

/**
 * @brief 把前面字段的累计长度作为当前字段的两个起始下标。
 */
#define IKFOM_PUT_TYPE(type, id, dof, dim, S2state, SO3state) \
  ikfom::manifold::SubManifold<type, dof, dim> id;
/**
 * @brief 最后一个字段还负责生成整个状态的 DOF、DIM 和标量类型。
 */
#define IKFOM_PUT_TYPE_AND_ENUM(type, id, dof, dim, S2state, SO3state) \
  IKFOM_PUT_TYPE(type, id, dof, dim, S2state, SO3state)                \
  enum { DOF = type::DOF + dof };                                      \
  enum { DIM = type::DIM + dim };                                      \
  typedef type::scalar scalar;

#define IKFOM_ENTRIES_OUTPUT(r, state) IKFOM_ENTRIES_OUTPUT_I state
#define IKFOM_ENTRIES_OUTPUT_I(s, head, seq, dof, dim, S2state, SO3state)    \
  IKFOM_APPLY_MACRO_ON_TUPLE(                                                \
      ~,                                                                     \
      BOOST_PP_IF(BOOST_PP_DEC(s), IKFOM_PUT_TYPE, IKFOM_PUT_TYPE_AND_ENUM), \
      (BOOST_PP_TUPLE_REM_2 head, dof, dim, S2state, SO3state))

#define IKFOM_ENTRIES_TEST(r, state) IKFOM_TUPLE_ELEM_4_0 state

#define IKFOM_TUPLE_ELEM_4_0(a, b, c, d, e, f, g) a

/**
 * @brief 进入下一个字段时分别累加 DOF 和 DIM，经过 S2 后两者相差一。
 */
#define IKFOM_ENTRIES_NEXT(r, state) IKFOM_ENTRIES_NEXT_I state
#define IKFOM_ENTRIES_NEXT_I(len, head, seq, dof, dim, S2state, SO3state) \
  (BOOST_PP_DEC(len), BOOST_PP_SEQ_HEAD(seq), BOOST_PP_SEQ_TAIL(seq),     \
   dof + BOOST_PP_TUPLE_ELEM_2_0 head::DOF,                               \
   dim + BOOST_PP_TUPLE_ELEM_2_0 head::DIM, S2state, SO3state)

#endif

/**
 * @brief 生成复合状态、构造函数和逐字段流形操作。
 * @param name 新状态的类型名。
 * @param entries 双括号序列，例如 ((Vec3, pos))((Rotation, rot))。
 * @note 带逗号的模板类型应先起别名。各 build_*_state
 * 方法追加索引，避免重复调用。
 */
#define IKFOM_BUILD_MANIFOLD(name, entries)                                   \
  struct name {                                                               \
    typedef name self;                                                        \
    std::vector<std::pair<int, int> > S2_state;                               \
    std::vector<std::pair<int, int> > SO3_state;                              \
    std::vector<std::pair<std::pair<int, int>, int> > vect_state;             \
    IKFOM_SUBVARLIST(entries, S2_state, SO3_state)                            \
    name(IKFOM_TRANSFORM_COMMA(IKFOM_CONSTRUCTOR_ARG, entries))               \
        : IKFOM_TRANSFORM_COMMA(IKFOM_CONSTRUCTOR_COPY, entries) {            \
    }                                                                         \
    int getDOF() const {                                                      \
      return DOF;                                                             \
    }                                                                         \
    void boxplus(const ikfom::manifold::VectorView<const scalar, DOF>& __vec, \
                 scalar __scale = 1) {                                        \
      IKFOM_TRANSFORM(IKFOM_BOXPLUS, entries)                                 \
    }                                                                         \
    void oplus(const ikfom::manifold::VectorView<const scalar, DIM>& __vec,   \
               scalar __scale = 1) {                                          \
      IKFOM_TRANSFORM(IKFOM_OPLUS, entries)                                   \
    }                                                                         \
    void boxminus(ikfom::manifold::VectorView<scalar, DOF> __res,             \
                  const name& __oth) const {                                  \
      IKFOM_TRANSFORM(IKFOM_BOXMINUS, entries)                                \
    }                                                                         \
    friend std::ostream& operator<<(std::ostream& __os, const name& __var) {  \
      return __os IKFOM_TRANSFORM(IKFOM_OSTREAM, entries);                    \
    }                                                                         \
    void build_S2_state() {                                                   \
      IKFOM_TRANSFORM(IKFOM_S2_state, entries)                                \
    }                                                                         \
    void build_vect_state() {                                                 \
      IKFOM_TRANSFORM(IKFOM_vect_state, entries)                              \
    }                                                                         \
    void build_SO3_state() {                                                  \
      IKFOM_TRANSFORM(IKFOM_SO3_state, entries)                               \
    }                                                                         \
    void S2_hat(Eigen::Matrix<scalar, 3, 3>& res, int idx) {                  \
      IKFOM_TRANSFORM(IKFOM_S2_hat, entries)                                  \
    }                                                                         \
    void S2_Nx_yy(Eigen::Matrix<scalar, 2, 3>& res, int idx) {                \
      IKFOM_TRANSFORM(IKFOM_S2_Nx_yy, entries)                                \
    }                                                                         \
    void S2_Mx(Eigen::Matrix<scalar, 3, 2>& res,                              \
               Eigen::Matrix<scalar, 2, 1> dx, int idx) {                     \
      IKFOM_TRANSFORM(IKFOM_S2_Mx, entries)                                   \
    }                                                                         \
    friend std::istream& operator>>(std::istream& __is, name& __var) {        \
      return __is IKFOM_TRANSFORM(IKFOM_ISTREAM, entries);                    \
    }                                                                         \
  };

// 兼容旧宏名；新代码统一使用 IKFOM_BUILD_MANIFOLD。
#define MTK_BUILD_MANIFOLD IKFOM_BUILD_MANIFOLD

#endif
