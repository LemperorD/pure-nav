#ifndef ESEKFOM_EKF_HPP
#define ESEKFOM_EKF_HPP

#include <omp.h>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <Eigen/Sparse>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "../manifold_toolkit/build_manifold.hpp"
#include "../manifold_toolkit/manifold_type/S2.hpp"
#include "../manifold_toolkit/manifold_type/SOn.hpp"
#include "../manifold_toolkit/manifold_type/Vector.hpp"
#include "../manifold_toolkit/start_index.hpp"
#include "util.hpp"

namespace ikfom {

  using namespace Eigen;

  /**
   * @brief 固定维度观测。一次回调同时填入实测值、雅可比和噪声协方差。
   */
  template <typename S, typename M, int measurement_noise_dof = M::DOF>
  struct ShareData {
    bool valid;
    bool converge;
    M z;
    Eigen::Matrix<typename S::scalar, M::DOF, measurement_noise_dof> h_v;
    Eigen::Matrix<typename S::scalar, M::DOF, S::DOF> h_x;
    Eigen::Matrix<typename S::scalar, measurement_noise_dof,
                  measurement_noise_dof>
        R;
  };

  /**
   * @brief 动态观测共享区。FAST-LIO2 每次迭代按有效点面匹配数 N 调整行数。
   */
  template <typename T>
  struct DynamicShareData {
    // 匹配不足时回调清除 valid。converge 为真时建图回调重新搜索邻点。
    bool valid;
    bool converge;
    Eigen::Matrix<T, Eigen::Dynamic, 1> z;
    // 专用更新直接把 h 当作 N 维残差，通用版本则用 z 减去 h。
    Eigen::Matrix<T, Eigen::Dynamic, 1> h;
    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_v;
    // 点面模型只显式计算位置、姿态、外参旋转和外参平移这 12 列。
    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_x;
    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> R;
  };

  /**
   * @brief 运行时选择观测流形，共享其雅可比与噪声，观测值由调用者传入。
   */
  template <typename T>
  struct RuntimeShareData {
    bool valid;
    bool converge;

    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_v;
    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> h_x;
    Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> R;
  };

  /**
   * @brief 流形上的迭代误差状态滤波器。FAST-LIO2 的入口依次为
   * init_dyn_share、predict 和 update_iterated_dyn_share_modified。
   * @tparam state 复合状态。n 为误差自由度，m 为过程模型输出长度。
   * @tparam process_noise_dof 过程噪声维度，IMU 模型取 12。
   * @note 同一对象保存迭代中间量，调用方应串行使用。
   */
  template <typename state, int process_noise_dof, typename input = state,
            typename measurement = state, int measurement_noise_dof = 0>
  class IteratedEkf {
    typedef IteratedEkf self;
    enum { n = state::DOF, m = state::DIM, l = measurement::DOF };

  public:
    typedef typename state::scalar scalar_type;
    // cov 是 23×23 的误差协方差类型。cov_ 是 24×23 的过程雅可比类型。
    typedef Matrix<scalar_type, n, n> cov;
    typedef Matrix<scalar_type, m, n> cov_;
    typedef SparseMatrix<scalar_type> spMt;
    typedef Matrix<scalar_type, n, 1> vectorized_state;
    typedef Matrix<scalar_type, m, 1> flatted_state;
    // 三个回调依次对应 use-ikfom.hpp 的 get_f、df_dx、df_dw。
    typedef flatted_state processModel(state&, const input&);
    typedef Eigen::Matrix<scalar_type, m, n> processMatrix1(state&,
                                                            const input&);
    typedef Eigen::Matrix<scalar_type, m, process_noise_dof> processMatrix2(
        state&, const input&);
    typedef Eigen::Matrix<scalar_type, process_noise_dof, process_noise_dof>
        processnoisecovariance;
    typedef measurement measurementModel(state&, bool&);
    typedef measurement measurementModel_share(
        state&, ShareData<state, measurement, measurement_noise_dof>&);
    typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, 1> measurementModel_dyn(
        state&, bool&);

    typedef void measurementModel_dyn_share(state&,
                                            DynamicShareData<scalar_type>&);
    typedef Eigen::Matrix<scalar_type, l, n> measurementMatrix1(state&, bool&);
    typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, n>
    measurementMatrix1_dyn(state&, bool&);
    typedef Eigen::Matrix<scalar_type, l, measurement_noise_dof>
    measurementMatrix2(state&, bool&);
    typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
    measurementMatrix2_dyn(state&, bool&);
    typedef Eigen::Matrix<scalar_type, measurement_noise_dof,
                          measurement_noise_dof>
        measurementnoisecovariance;
    typedef Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
        measurementnoisecovariance_dyn;

    /**
     * @brief 保存初值和先验协方差。使用前须调用与观测类型匹配的初始化函数。
     */
    IteratedEkf(const state& initial_state = state(),
                const cov& initial_covariance = cov::Identity())
        : state_(initial_state), covariance_(initial_covariance) {
#ifdef USE_sparse
      SparseMatrix<scalar_type> ref(n, n);
      ref.setIdentity();
      state_transition_sparse_ = ref;
#endif
    };

    /**
     * @brief 注册固定维度的观测模型及其两个雅可比。
     */
    void init(processModel f_in, processMatrix1 f_x_in, processMatrix2 f_w_in,
              measurementModel h_in, measurementMatrix1 h_x_in,
              measurementMatrix2 h_v_in, int maximum_iteration,
              scalar_type limit_vector[n]) {
      f = f_in;
      f_x = f_x_in;
      f_w = f_w_in;
      measurement_fn = h_in;
      state_jacobian_fn = h_x_in;
      noise_jacobian_fn = h_v_in;

      maximum_iter = maximum_iteration;
      for (int i = 0; i < n; i++) {
        limit[i] = limit_vector[i];
      }

      state_.build_S2_state();
      state_.build_SO3_state();
      state_.build_vect_state();
    }

    /**
     * @brief 注册行数随观测变化的向量观测模型。
     */
    void init_dyn(processModel f_in, processMatrix1 f_x_in,
                  processMatrix2 f_w_in, measurementModel_dyn h_in,
                  measurementMatrix1_dyn h_x_in, measurementMatrix2_dyn h_v_in,
                  int maximum_iteration, scalar_type limit_vector[n]) {
      f = f_in;
      f_x = f_x_in;
      f_w = f_w_in;
      h_dyn = h_in;
      h_x_dyn = h_x_in;
      h_v_dyn = h_v_in;

      maximum_iter = maximum_iteration;
      for (int i = 0; i < n; i++) {
        limit[i] = limit_vector[i];
      }

      state_.build_S2_state();
      state_.build_SO3_state();
      state_.build_vect_state();
    }

    /**
     * @brief 预先注册雅可比，更新时再提供具体的观测函数。
     */
    void init_dyn_runtime(processModel f_in, processMatrix1 f_x_in,
                          processMatrix2 f_w_in, measurementMatrix1_dyn h_x_in,
                          measurementMatrix2_dyn h_v_in, int maximum_iteration,
                          scalar_type limit_vector[n]) {
      f = f_in;
      f_x = f_x_in;
      f_w = f_w_in;
      h_x_dyn = h_x_in;
      h_v_dyn = h_v_in;

      maximum_iter = maximum_iteration;
      for (int i = 0; i < n; i++) {
        limit[i] = limit_vector[i];
      }

      state_.build_S2_state();
      state_.build_SO3_state();
      state_.build_vect_state();
    }

    /**
     * @brief 注册固定维度的共享回调，让多个输出复用中间结果。
     */
    void init_share(processModel f_in, processMatrix1 f_x_in,
                    processMatrix2 f_w_in, measurementModel_share h_share_in,
                    int maximum_iteration, scalar_type limit_vector[n]) {
      f = f_in;
      f_x = f_x_in;
      f_w = f_w_in;
      h_share = h_share_in;

      maximum_iter = maximum_iteration;
      for (int i = 0; i < n; i++) {
        limit[i] = limit_vector[i];
      }

      state_.build_S2_state();
      state_.build_SO3_state();
      state_.build_vect_state();
    }

    /**
     * @brief 绑定 IMU 过程模型与点面匹配回调，并登记各类子状态的起点。
     * @param[in] maximum_iteration 最大迭代参数，循环从 -1 开始。
     * @param[in] limit_vector 每个误差分量的收敛阈值，长度为 n。
     * @pre 对新建滤波器初始化一次，重复登记会追加索引。
     */
    void init_dyn_share(processModel f_in, processMatrix1 f_x_in,
                        processMatrix2 f_w_in,
                        measurementModel_dyn_share h_dyn_share_in,
                        int maximum_iteration, scalar_type limit_vector[n]) {
      f = f_in;
      f_x = f_x_in;
      f_w = f_w_in;
      h_dyn_share = h_dyn_share_in;

      maximum_iter = maximum_iteration;
      for (int i = 0; i < n; i++) {
        limit[i] = limit_vector[i];
      }

      state_.build_S2_state();
      state_.build_SO3_state();
      state_.build_vect_state();
    }

    /**
     * @brief 登记过程模型和收敛阈值，动态观测回调推迟到更新时传入。
     */
    void init_dyn_runtime_share(processModel f_in, processMatrix1 f_x_in,
                                processMatrix2 f_w_in, int maximum_iteration,
                                scalar_type limit_vector[n]) {
      f = f_in;
      f_x = f_x_in;
      f_w = f_w_in;

      maximum_iter = maximum_iteration;
      for (int i = 0; i < n; i++) {
        limit[i] = limit_vector[i];
      }

      state_.build_S2_state();
      state_.build_SO3_state();
      state_.build_vect_state();
    }

    /**
     * @brief 用一段 IMU 输入推进状态，同时在局部误差坐标中传播协方差。
     * @param[in] dt 时间间隔，单位为秒。
     * @param[in] Q 过程噪声协方差，顺序与 df_dw 的列对应。
     * @param[in] i_in 本段加速度计和陀螺仪输入。
     */
    void predict(double& dt, processnoisecovariance& Q, const input& i_in) {
      // 先在同一个旧状态上线性化，再修改状态。三个结果分别为
      // 24×1、24×23、24×12。
      flatted_state process_delta_ = f(state_, i_in);
      cov_ process_state_jacobian_ = f_x(state_, i_in);
      cov assembled_state_jacobian_;

      Matrix<scalar_type, m, process_noise_dof> process_noise_jacobian_ = f_w(
          state_, i_in);
      Matrix<scalar_type, n, process_noise_dof> assembled_noise_jacobian_;
      state previous_state_ = state_;
      // 此处只更新状态值。后面的循环将雅可比从 24 行转换成误差空间的 23 行。
      state_.oplus(process_delta_, dt);

      state_transition_ = cov::Identity();
      // 欧氏量直接复制。dim 是传播量起点，idx 是误差起点，dof 是长度。
      for (std::vector<std::pair<std::pair<int, int>, int>>::iterator it =
               state_.vect_state.begin();
           it != state_.vect_state.end(); it++) {
        int idx = (*it).first.first;
        int dim = (*it).first.second;
        int dof = (*it).second;
        for (int i = 0; i < n; i++) {
          for (int j = 0; j < dof; j++) {
            assembled_state_jacobian_(idx + j, i) = process_state_jacobian_(
                dim + j, i);
          }
        }
        for (int i = 0; i < process_noise_dof; i++) {
          for (int j = 0; j < dof; j++) {
            assembled_noise_jacobian_(idx + j, i) = process_noise_jacobian_(
                dim + j, i);
          }
        }
      }
      Matrix<scalar_type, 3, 3> rotation_jacobian_;
      ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
      // 旋转误差用右扰动表示，传播后局部坐标系已转动，需要同步变换误差。
      for (std::vector<std::pair<int, int>>::iterator it =
               state_.SO3_state.begin();
           it != state_.SO3_state.end(); it++) {
        int idx = (*it).first;
        int dim = (*it).second;
        for (int i = 0; i < 3; i++) {
          rotation_delta_(i) = -1 * process_delta_(dim + i) * dt;
        }
        ikfom::manifold::SO3<scalar_type> res;
        // 四元数使用半角。原版 1 / 2 会先做整数除法，导致误差基底没有旋转。
        res.w() = ikfom::manifold::exp<scalar_type, 3>(
            res.vec(), rotation_delta_, scalar_type(0.5));
#ifdef USE_sparse
        rotation_jacobian_ = res.toRotationMatrix();
        for (int i = 0; i < 3; i++) {
          for (int j = 0; j < 3; j++) {
            state_transition_sparse_.coeffRef(
                idx + i, idx + j) = rotation_jacobian_(i, j);
          }
        }
#else
        state_transition_.template block<3, 3>(idx,
                                               idx) = res.toRotationMatrix();
#endif
        rotation_jacobian_ = ikfom::manifold::A_matrix(rotation_delta_);
        for (int i = 0; i < n; i++) {
          assembled_state_jacobian_.template block<3, 1>(
              idx, i) = rotation_jacobian_
                      * (process_state_jacobian_.template block<3, 1>(dim, i));
        }
        for (int i = 0; i < process_noise_dof; i++) {
          assembled_noise_jacobian_.template block<3, 1>(
              idx, i) = rotation_jacobian_
                      * (process_noise_jacobian_.template block<3, 1>(dim, i));
        }
      }

      Matrix<scalar_type, 2, 3> gravity_jacobian_;
      Matrix<scalar_type, 2, 2> gravity_jacobian_sparse_;
      ikfom::manifold::Vector<3, scalar_type> gravity_delta_;
      // 球面先把旧的二维扰动映射到三维，旋转后再投到新方向的二维切平面。
      for (std::vector<std::pair<int, int>>::iterator it =
               state_.S2_state.begin();
           it != state_.S2_state.end(); it++) {
        int idx = (*it).first;
        int dim = (*it).second;
        for (int i = 0; i < 3; i++) {
          gravity_delta_(i) = process_delta_(dim + i) * dt;
        }
        ikfom::manifold::Vector<2, scalar_type> vec =
            ikfom::manifold::Vector<2, scalar_type>::Zero();
        ikfom::manifold::SO3<scalar_type> res;
        // 四元数使用半角。原版 1 / 2 会先做整数除法，导致误差基底没有旋转。
        res.w() = ikfom::manifold::exp<scalar_type, 3>(
            res.vec(), gravity_delta_, scalar_type(0.5));
        Eigen::Matrix<scalar_type, 2, 3> Nx;
        Eigen::Matrix<scalar_type, 3, 2> Mx;
        state_.S2_Nx_yy(Nx, idx);
        previous_state_.S2_Mx(Mx, vec, idx);
#ifdef USE_sparse
        gravity_jacobian_sparse_ = Nx * res.toRotationMatrix() * Mx;
        for (int i = 0; i < 2; i++) {
          for (int j = 0; j < 2; j++) {
            state_transition_sparse_.coeffRef(
                idx + i, idx + j) = gravity_jacobian_sparse_(i, j);
          }
        }
#else
        state_transition_.template block<2, 2>(
            idx, idx) = Nx * res.toRotationMatrix() * Mx;
#endif

        Eigen::Matrix<scalar_type, 3, 3> previous_gravity_skew_;
        previous_state_.S2_hat(previous_gravity_skew_, idx);
        gravity_jacobian_ =
            -Nx * res.toRotationMatrix() * previous_gravity_skew_
            * ikfom::manifold::A_matrix(gravity_delta_).transpose();

        for (int i = 0; i < n; i++) {
          assembled_state_jacobian_.template block<2, 1>(
              idx, i) = gravity_jacobian_
                      * (process_state_jacobian_.template block<3, 1>(dim, i));
        }
        for (int i = 0; i < process_noise_dof; i++) {
          assembled_noise_jacobian_.template block<2, 1>(
              idx, i) = gravity_jacobian_
                      * (process_noise_jacobian_.template block<3, 1>(dim, i));
        }
      }

#ifdef USE_sparse
      state_transition_sparse_.makeCompressed();
      spMt assembled_state_jacobian_sparse_ =
          assembled_state_jacobian_.sparseView();
      spMt assembled_noise_jacobian_sparse_ =
          assembled_noise_jacobian_.sparseView();
      spMt propagated_state_transition_ = state_transition_sparse_
                                        + assembled_state_jacobian_sparse_ * dt;
      covariance_ = propagated_state_transition_ * covariance_
                      * propagated_state_transition_.transpose()
                  + (assembled_noise_jacobian_sparse_ * dt) * Q
                        * (assembled_noise_jacobian_sparse_ * dt).transpose();
#else
      // 离散误差转移矩阵为 23×23，噪声映射为 23×12。两项相加仍是 23×23。
      state_transition_ += assembled_state_jacobian_ * dt;
      covariance_ = (state_transition_)*covariance_
                      * (state_transition_).transpose()
                  + (dt * assembled_noise_jacobian_) * Q
                        * (dt * assembled_noise_jacobian_).transpose();
#endif
    }

    /**
     * @brief 固定维度更新，分别调用观测和雅可比函数。
     */
    void update_iterated(measurement& z, measurementnoisecovariance& R) {
      if (!(is_same<typename measurement::scalar, scalar_type>())) {
        std::cerr
            << "the scalar type of measurment must be the same as the state"
            << std::endl;
        std::exit(100);
      }
      int converged_iterations_ = 0;
      bool converg = true;
      bool valid = true;
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;

      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        vectorized_state error_state_delta_, accumulated_error_;
        // 以本帧预测状态为参考，计算当前线性化点的局部偏移。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;
#ifdef USE_sparse
        spMt measurement_jacobian_state_ =
            state_jacobian_fn(state_, valid).sparseView();
        spMt measurement_jacobian_noise_ =
            noise_jacobian_fn(state_, valid).sparseView();
        spMt R_ = R.sparseView();
#else
        Matrix<scalar_type, l, n> measurement_jacobian_state_ =
            state_jacobian_fn(state_, valid);
        Matrix<scalar_type, l, Eigen::Dynamic> measurement_jacobian_noise_ =
            noise_jacobian_fn(state_, valid);
#endif
        if (!valid) {
          continue;
        }

        covariance_ = predicted_covariance_;

        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ = A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * error_state_delta_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * error_state_delta_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, n, l> kalman_gain_;
        if (n > l) {
#ifdef USE_sparse
          Matrix<scalar_type, l, l> gain_matrix_ =
              measurement_jacobian_state_ * covariance_
              * measurement_jacobian_state_.transpose();
          spMt projected_measurement_noise_ =
              measurement_jacobian_noise_ * R_
              * measurement_jacobian_noise_.transpose();
          gain_matrix_ += projected_measurement_noise_;
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * gain_matrix_.inverse();
#else
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * (measurement_jacobian_state_ * covariance_
                              * measurement_jacobian_state_.transpose()
                          + measurement_jacobian_noise_ * R
                                * measurement_jacobian_noise_.transpose())
                             .inverse();
#endif
        } else {
#ifdef USE_sparse
          measurementnoisecovariance b = measurementnoisecovariance::Identity();
          Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>,
                          Eigen::COLAMDOrdering<int>>
              solver;
          solver.compute(R_);
          measurementnoisecovariance measurement_noise_dense_ = solver.solve(b);
          spMt measurement_noise_ = measurement_noise_dense_.sparseView();
          spMt gain_matrix_ = measurement_jacobian_state_.transpose()
                            * measurement_noise_ * measurement_jacobian_state_;
          cov information_matrix_ = covariance_.inverse();
          information_matrix_ += gain_matrix_;
          kalman_gain_ = information_matrix_.inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#else
          measurementnoisecovariance measurement_noise_ =
              (measurement_jacobian_noise_ * R
               * measurement_jacobian_noise_.transpose())
                  .inverse();
          kalman_gain_ = (measurement_jacobian_state_.transpose()
                              * measurement_noise_ * measurement_jacobian_state_
                          + covariance_.inverse())
                             .inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#endif
        }
        Matrix<scalar_type, l, 1> innovation;
        z.boxminus(innovation, measurement_fn(state_, valid));
        cov state_gain_ = kalman_gain_ * measurement_jacobian_state_;
        Matrix<scalar_type, n, 1> state_correction_ =
            kalman_gain_ * innovation
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        // 误差修正先作用到流形，随后按各分量阈值检查收敛。
        state_.boxplus(state_correction_);

        converg = true;
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            converg = false;
            break;
          }
        }

        if (converg) {
          converged_iterations_++;
        }

        // 迭代结束后才更新协方差，避免把同一批观测重复计入。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ = A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }
            if (n > l) {
              for (int i = 0; i < l; i++) {
                kalman_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (kalman_gain_.template block<3, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (state_gain_.template block<3, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }
            if (n > l) {
              for (int i = 0; i < l; i++) {
                kalman_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (kalman_gain_.template block<2, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (state_gain_.template block<2, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }
          if (n > l) {
            covariance_ = linearized_covariance_
                        - kalman_gain_ * measurement_jacobian_state_
                              * covariance_;
          } else {
            covariance_ = linearized_covariance_ - state_gain_ * covariance_;
          }
          return;
        }
      }
    }

    /**
     * @brief 固定维度共享更新，用流形差计算创新。
     */
    void update_iterated_share() {
      if (!(is_same<typename measurement::scalar, scalar_type>())) {
        std::cerr
            << "the scalar type of measurment must be the same as the state"
            << std::endl;
        std::exit(100);
      }

      int converged_iterations_ = 0;
      ShareData<state, measurement, measurement_noise_dof> _share;
      _share.valid = true;
      _share.converge = true;
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;

      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        vectorized_state error_state_delta_, accumulated_error_;
        // 以本帧预测状态为参考，计算当前线性化点的局部偏移。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;
        measurement h = h_share(state_, _share);
        measurement z = _share.z;
        measurementnoisecovariance R = _share.R;
#ifdef USE_sparse
        spMt measurement_jacobian_state_ = _share.h_x.sparseView();
        spMt measurement_jacobian_noise_ = _share.h_v.sparseView();
        spMt R_ = _share.R.sparseView();
#else
        Matrix<scalar_type, l, n> measurement_jacobian_state_ = _share.h_x;
        Matrix<scalar_type, l, Eigen::Dynamic> measurement_jacobian_noise_ =
            _share.h_v;
#endif
        if (!_share.valid) {
          continue;
        }

        covariance_ = predicted_covariance_;

        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ = A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * error_state_delta_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * error_state_delta_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, n, l> kalman_gain_;
        if (n > l) {
#ifdef USE_sparse
          Matrix<scalar_type, l, l> gain_matrix_ =
              measurement_jacobian_state_ * covariance_
              * measurement_jacobian_state_.transpose();
          spMt projected_measurement_noise_ =
              measurement_jacobian_noise_ * R_
              * measurement_jacobian_noise_.transpose();
          gain_matrix_ += projected_measurement_noise_;
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * gain_matrix_.inverse();
#else
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * (measurement_jacobian_state_ * covariance_
                              * measurement_jacobian_state_.transpose()
                          + measurement_jacobian_noise_ * R
                                * measurement_jacobian_noise_.transpose())
                             .inverse();
#endif
        } else {
#ifdef USE_sparse
          measurementnoisecovariance b = measurementnoisecovariance::Identity();
          Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>,
                          Eigen::COLAMDOrdering<int>>
              solver;
          solver.compute(R_);
          measurementnoisecovariance measurement_noise_dense_ = solver.solve(b);
          spMt measurement_noise_ = measurement_noise_dense_.sparseView();
          spMt gain_matrix_ = measurement_jacobian_state_.transpose()
                            * measurement_noise_ * measurement_jacobian_state_;
          cov information_matrix_ = covariance_.inverse();
          information_matrix_ += gain_matrix_;
          kalman_gain_ = information_matrix_.inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#else
          measurementnoisecovariance measurement_noise_ =
              (measurement_jacobian_noise_ * R
               * measurement_jacobian_noise_.transpose())
                  .inverse();
          kalman_gain_ = (measurement_jacobian_state_.transpose()
                              * measurement_noise_ * measurement_jacobian_state_
                          + covariance_.inverse())
                             .inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#endif
        }
        Matrix<scalar_type, l, 1> innovation;
        z.boxminus(innovation, h);
        cov state_gain_ = kalman_gain_ * measurement_jacobian_state_;
        Matrix<scalar_type, n, 1> state_correction_ =
            kalman_gain_ * innovation
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        // 误差修正先作用到流形，随后按各分量阈值检查收敛。
        state_.boxplus(state_correction_);

        _share.converge = true;
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            _share.converge = false;
            break;
          }
        }

        if (_share.converge) {
          converged_iterations_++;
        }

        // 迭代结束后才更新协方差，避免把同一批观测重复计入。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ = A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }
            if (n > l) {
              for (int i = 0; i < l; i++) {
                kalman_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (kalman_gain_.template block<3, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (state_gain_.template block<3, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }
            if (n > l) {
              for (int i = 0; i < l; i++) {
                kalman_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (kalman_gain_.template block<2, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (state_gain_.template block<2, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }
          if (n > l) {
            covariance_ = linearized_covariance_
                        - kalman_gain_ * measurement_jacobian_state_
                              * covariance_;
          } else {
            covariance_ = linearized_covariance_ - state_gain_ * covariance_;
          }
          return;
        }
      }
    }

    /**
     * @brief 动态向量更新，每次从当前观测矩阵获取有效维度。
     */
    void update_iterated_dyn(Eigen::Matrix<scalar_type, Eigen::Dynamic, 1> z,
                             measurementnoisecovariance_dyn R) {
      int converged_iterations_ = 0;
      bool valid = true;
      bool converg = true;
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;
      int measurement_dof_;
      int dof_Measurement_noise = R.rows();
      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        valid = true;
#ifdef USE_sparse
        spMt measurement_jacobian_state_ = h_x_dyn(state_, valid).sparseView();
        spMt measurement_jacobian_noise_ = h_v_dyn(state_, valid).sparseView();
        spMt R_ = R.sparseView();
#else
        Matrix<scalar_type, Eigen::Dynamic, n> measurement_jacobian_state_ =
            h_x_dyn(state_, valid);
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
            measurement_jacobian_noise_ = h_v_dyn(state_, valid);
#endif
        Matrix<scalar_type, Eigen::Dynamic, 1> predicted_measurement_ = h_dyn(
            state_, valid);
        measurement_dof_ = predicted_measurement_.rows();
        vectorized_state error_state_delta_, accumulated_error_;
        // 以本帧预测状态为参考，计算当前线性化点的局部偏移。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;
        if (!valid) {
          continue;
        }

        covariance_ = predicted_covariance_;
        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ =
              ikfom::manifold::A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * accumulated_error_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * accumulated_error_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> kalman_gain_;
        // 匹配较少时在观测空间求解，否则转到状态空间。
        if (n > measurement_dof_) {
#ifdef USE_sparse
          Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> gain_matrix_ =
              measurement_jacobian_state_ * covariance_
              * measurement_jacobian_state_.transpose();
          spMt projected_measurement_noise_ =
              measurement_jacobian_noise_ * R_
              * measurement_jacobian_noise_.transpose();
          gain_matrix_ += projected_measurement_noise_;
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * gain_matrix_.inverse();
#else
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * (measurement_jacobian_state_ * covariance_
                              * measurement_jacobian_state_.transpose()
                          + measurement_jacobian_noise_ * R
                                * measurement_jacobian_noise_.transpose())
                             .inverse();
#endif
        } else {
#ifdef USE_sparse
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b =
              Eigen::Matrix<scalar_type, Eigen::Dynamic,
                            Eigen::Dynamic>::Identity(dof_Measurement_noise,
                                                      dof_Measurement_noise);
          Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>,
                          Eigen::COLAMDOrdering<int>>
              solver;
          solver.compute(R_);
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_dense_ = solver.solve(b);
          spMt measurement_noise_ = measurement_noise_dense_.sparseView();
          spMt gain_matrix_ = measurement_jacobian_state_.transpose()
                            * measurement_noise_ * measurement_jacobian_state_;
          cov information_matrix_ = covariance_.inverse();
          information_matrix_ += gain_matrix_;
          kalman_gain_ = information_matrix_.inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#else
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_ = (measurement_jacobian_noise_ * R
                                    * measurement_jacobian_noise_.transpose())
                                       .inverse();
          kalman_gain_ = (measurement_jacobian_state_.transpose()
                              * measurement_noise_ * measurement_jacobian_state_
                          + covariance_.inverse())
                             .inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#endif
        }
        cov state_gain_ = kalman_gain_ * measurement_jacobian_state_;
        Matrix<scalar_type, n, 1> state_correction_ =
            kalman_gain_ * (z - predicted_measurement_)
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        // 误差修正先作用到流形，随后按各分量阈值检查收敛。
        state_.boxplus(state_correction_);
        converg = true;
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            converg = false;
            break;
          }
        }
        if (converg) {
          converged_iterations_++;
        }
        // 迭代结束后才更新协方差，避免把同一批观测重复计入。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;
          std::cout << "iteration time:" << converged_iterations_ << ","
                    << iteration << std::endl;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ =
                ikfom::manifold::A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (kalman_gain_.template block<3, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (state_gain_.template block<3, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (kalman_gain_.template block<2, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (state_gain_.template block<2, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }
          if (n > measurement_dof_) {
            covariance_ = linearized_covariance_
                        - kalman_gain_ * measurement_jacobian_state_
                              * covariance_;
          } else {
            covariance_ = linearized_covariance_ - state_gain_ * covariance_;
          }
          return;
        }
      }
    }

    /**
     * @brief 通用动态共享更新，回调分别填写 z 和 h。
     */
    void update_iterated_dyn_share() {
      int converged_iterations_ = 0;
      DynamicShareData<scalar_type> dyn_share;
      dyn_share.valid = true;
      dyn_share.converge = true;
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;
      int measurement_dof_;
      int dof_Measurement_noise;
      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        dyn_share.valid = true;
        h_dyn_share(state_, dyn_share);

        Matrix<scalar_type, Eigen::Dynamic, 1> z = dyn_share.z;
        Matrix<scalar_type, Eigen::Dynamic, 1> h = dyn_share.h;
#ifdef USE_sparse
        spMt h_x = dyn_share.h_x.sparseView();
        spMt h_v = dyn_share.h_v.sparseView();
        spMt R_ = dyn_share.R.sparseView();
#else
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> R = dyn_share.R;
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x = dyn_share.h_x;
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_v = dyn_share.h_v;
#endif
        measurement_dof_ = h_x.rows();
        dof_Measurement_noise = dyn_share.R.rows();
        vectorized_state error_state_delta_, accumulated_error_;
        // 以本帧预测状态为参考，计算当前线性化点的局部偏移。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;
        if (!(dyn_share.valid)) {
          continue;
        }

        covariance_ = predicted_covariance_;
        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ =
              ikfom::manifold::A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * accumulated_error_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * accumulated_error_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> kalman_gain_;
        // 匹配较少时在观测空间求解，否则转到状态空间。
        if (n > measurement_dof_) {
#ifdef USE_sparse
          Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> gain_matrix_ =
              h_x * covariance_ * h_x.transpose();
          spMt projected_measurement_noise_ = h_v * R_ * h_v.transpose();
          gain_matrix_ += projected_measurement_noise_;
          kalman_gain_ = covariance_ * h_x.transpose() * gain_matrix_.inverse();
#else
          kalman_gain_ = covariance_ * h_x.transpose()
                       * (h_x * covariance_ * h_x.transpose()
                          + h_v * R * h_v.transpose())
                             .inverse();
#endif
        } else {
#ifdef USE_sparse
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b =
              Eigen::Matrix<scalar_type, Eigen::Dynamic,
                            Eigen::Dynamic>::Identity(dof_Measurement_noise,
                                                      dof_Measurement_noise);
          Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>,
                          Eigen::COLAMDOrdering<int>>
              solver;
          solver.compute(R_);
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_dense_ = solver.solve(b);
          spMt measurement_noise_ = measurement_noise_dense_.sparseView();
          spMt gain_matrix_ = h_x.transpose() * measurement_noise_ * h_x;
          cov information_matrix_ = covariance_.inverse();
          information_matrix_ += gain_matrix_;
          kalman_gain_ = information_matrix_.inverse() * h_x.transpose()
                       * measurement_noise_;
#else
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_ = (h_v * R * h_v.transpose()).inverse();
          kalman_gain_ = (h_x.transpose() * measurement_noise_ * h_x
                          + covariance_.inverse())
                             .inverse()
                       * h_x.transpose() * measurement_noise_;
#endif
        }

        cov state_gain_ = kalman_gain_ * h_x;
        Matrix<scalar_type, n, 1> state_correction_ =
            kalman_gain_ * (z - h)
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        // 误差修正先作用到流形，随后按各分量阈值检查收敛。
        state_.boxplus(state_correction_);
        dyn_share.converge = true;
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            dyn_share.converge = false;
            break;
          }
        }
        if (dyn_share.converge) {
          converged_iterations_++;
        }
        // 迭代结束后才更新协方差，避免把同一批观测重复计入。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;
          std::cout << "iteration time:" << converged_iterations_ << ","
                    << iteration << std::endl;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ =
                ikfom::manifold::A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < int(n); i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (kalman_gain_.template block<3, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (state_gain_.template block<3, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (kalman_gain_.template block<2, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (state_gain_.template block<2, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }
          if (n > measurement_dof_) {
            covariance_ = linearized_covariance_
                        - kalman_gain_ * h_x * covariance_;
          } else {
            covariance_ = linearized_covariance_ - state_gain_ * covariance_;
          }
          return;
        }
      }
    }

    /**
     * @brief 运行时传入观测模型，通过观测流形的 boxminus 求局部差。
     */
    template <typename measurement_runtime, typename measurementModel_runtime>
    void update_iterated_dyn_runtime(measurement_runtime z,
                                     measurementnoisecovariance_dyn R,
                                     measurementModel_runtime h_runtime) {
      int converged_iterations_ = 0;
      bool valid = true;
      bool converg = true;
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;
      int measurement_dof_;
      int dof_Measurement_noise;
      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        valid = true;
#ifdef USE_sparse
        spMt measurement_jacobian_state_ = h_x_dyn(state_, valid).sparseView();
        spMt measurement_jacobian_noise_ = h_v_dyn(state_, valid).sparseView();
        spMt R_ = R.sparseView();
#else
        Matrix<scalar_type, Eigen::Dynamic, n> measurement_jacobian_state_ =
            h_x_dyn(state_, valid);
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
            measurement_jacobian_noise_ = h_v_dyn(state_, valid);
#endif
        measurement_runtime predicted_measurement_ = h_runtime(state_, valid);
        measurement_dof_ = measurement_runtime::DOF;
        dof_Measurement_noise = R.rows();
        vectorized_state error_state_delta_, accumulated_error_;
        // 以本帧预测状态为参考，计算当前线性化点的局部偏移。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;
        if (!valid) {
          continue;
        }

        covariance_ = predicted_covariance_;
        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ =
              ikfom::manifold::A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * accumulated_error_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * accumulated_error_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> kalman_gain_;
        // 匹配较少时在观测空间求解，否则转到状态空间。
        if (n > measurement_dof_) {
#ifdef USE_sparse
          Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> gain_matrix_ =
              measurement_jacobian_state_ * covariance_
              * measurement_jacobian_state_.transpose();
          spMt projected_measurement_noise_ =
              measurement_jacobian_noise_ * R_
              * measurement_jacobian_noise_.transpose();
          gain_matrix_ += projected_measurement_noise_;
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * gain_matrix_.inverse();
#else
          kalman_gain_ = covariance_ * measurement_jacobian_state_.transpose()
                       * (measurement_jacobian_state_ * covariance_
                              * measurement_jacobian_state_.transpose()
                          + measurement_jacobian_noise_ * R
                                * measurement_jacobian_noise_.transpose())
                             .inverse();
#endif
        } else {
#ifdef USE_sparse
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b =
              Eigen::Matrix<scalar_type, Eigen::Dynamic,
                            Eigen::Dynamic>::Identity(dof_Measurement_noise,
                                                      dof_Measurement_noise);
          Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>,
                          Eigen::COLAMDOrdering<int>>
              solver;
          solver.compute(R_);
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_dense_ = solver.solve(b);
          spMt measurement_noise_ = measurement_noise_dense_.sparseView();
          spMt gain_matrix_ = measurement_jacobian_state_.transpose()
                            * measurement_noise_ * measurement_jacobian_state_;
          cov information_matrix_ = covariance_.inverse();
          information_matrix_ += gain_matrix_;
          kalman_gain_ = information_matrix_.inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#else
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_ = (measurement_jacobian_noise_ * R
                                    * measurement_jacobian_noise_.transpose())
                                       .inverse();
          kalman_gain_ = (measurement_jacobian_state_.transpose()
                              * measurement_noise_ * measurement_jacobian_state_
                          + covariance_.inverse())
                             .inverse()
                       * measurement_jacobian_state_.transpose()
                       * measurement_noise_;
#endif
        }
        cov state_gain_ = kalman_gain_ * measurement_jacobian_state_;
        Eigen::Matrix<scalar_type, measurement_runtime::DOF, 1> innovation;
        z.boxminus(innovation, predicted_measurement_);
        Matrix<scalar_type, n, 1> state_correction_ =
            kalman_gain_ * innovation
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        // 误差修正先作用到流形，随后按各分量阈值检查收敛。
        state_.boxplus(state_correction_);
        converg = true;
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            converg = false;
            break;
          }
        }
        if (converg) {
          converged_iterations_++;
        }
        // 迭代结束后才更新协方差，避免把同一批观测重复计入。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;
          std::cout << "iteration time:" << converged_iterations_ << ","
                    << iteration << std::endl;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ =
                ikfom::manifold::A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (kalman_gain_.template block<3, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (state_gain_.template block<3, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (kalman_gain_.template block<2, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (state_gain_.template block<2, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }
          if (n > measurement_dof_) {
            covariance_ = linearized_covariance_
                        - kalman_gain_ * measurement_jacobian_state_
                              * covariance_;
          } else {
            covariance_ = linearized_covariance_ - state_gain_ * covariance_;
          }
          return;
        }
      }
    }

    /**
     * @brief 运行时传入共享回调，按当前观测流形进行迭代。
     */
    template <typename measurement_runtime,
              typename measurementModel_dyn_runtime_share>
    void update_iterated_dyn_runtime_share(
        measurement_runtime z, measurementModel_dyn_runtime_share h) {
      int converged_iterations_ = 0;
      RuntimeShareData<scalar_type> dyn_share;
      dyn_share.valid = true;
      dyn_share.converge = true;
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;
      int measurement_dof_;
      int dof_Measurement_noise;
      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        dyn_share.valid = true;
        measurement_runtime predicted_measurement_ = h(state_, dyn_share);

#ifdef USE_sparse
        spMt h_x = dyn_share.h_x.sparseView();
        spMt h_v = dyn_share.h_v.sparseView();
        spMt R_ = dyn_share.R.sparseView();
#else
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> R = dyn_share.R;
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x = dyn_share.h_x;
        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_v = dyn_share.h_v;
#endif
        measurement_dof_ = measurement_runtime::DOF;
        dof_Measurement_noise = dyn_share.R.rows();
        vectorized_state error_state_delta_, accumulated_error_;
        // 以本帧预测状态为参考，计算当前线性化点的局部偏移。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;
        if (!(dyn_share.valid)) {
          continue;
        }

        covariance_ = predicted_covariance_;
        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ =
              ikfom::manifold::A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * accumulated_error_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * accumulated_error_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> kalman_gain_;
        // 匹配较少时在观测空间求解，否则转到状态空间。
        if (n > measurement_dof_) {
#ifdef USE_sparse
          Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> gain_matrix_ =
              h_x * covariance_ * h_x.transpose();
          spMt projected_measurement_noise_ = h_v * R_ * h_v.transpose();
          gain_matrix_ += projected_measurement_noise_;
          kalman_gain_ = covariance_ * h_x.transpose() * gain_matrix_.inverse();
#else
          kalman_gain_ = covariance_ * h_x.transpose()
                       * (h_x * covariance_ * h_x.transpose()
                          + h_v * R * h_v.transpose())
                             .inverse();
#endif
        } else {
#ifdef USE_sparse
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> b =
              Eigen::Matrix<scalar_type, Eigen::Dynamic,
                            Eigen::Dynamic>::Identity(dof_Measurement_noise,
                                                      dof_Measurement_noise);
          Eigen::SparseQR<Eigen::SparseMatrix<scalar_type>,
                          Eigen::COLAMDOrdering<int>>
              solver;
          solver.compute(R_);
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_dense_ = solver.solve(b);
          spMt measurement_noise_ = measurement_noise_dense_.sparseView();
          spMt gain_matrix_ = h_x.transpose() * measurement_noise_ * h_x;
          cov information_matrix_ = covariance_.inverse();
          information_matrix_ += gain_matrix_;
          kalman_gain_ = information_matrix_.inverse() * h_x.transpose()
                       * measurement_noise_;
#else
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>
              measurement_noise_ = (h_v * R * h_v.transpose()).inverse();
          kalman_gain_ = (h_x.transpose() * measurement_noise_ * h_x
                          + covariance_.inverse())
                             .inverse()
                       * h_x.transpose() * measurement_noise_;
#endif
        }
        cov state_gain_ = kalman_gain_ * h_x;
        Eigen::Matrix<scalar_type, measurement_runtime::DOF, 1> innovation;
        z.boxminus(innovation, predicted_measurement_);
        Matrix<scalar_type, n, 1> state_correction_ =
            kalman_gain_ * innovation
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        // 误差修正先作用到流形，随后按各分量阈值检查收敛。
        state_.boxplus(state_correction_);
        dyn_share.converge = true;
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            dyn_share.converge = false;
            break;
          }
        }
        if (dyn_share.converge) {
          converged_iterations_++;
        }
        // 迭代结束后才更新协方差，避免把同一批观测重复计入。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;
          std::cout << "iteration time:" << converged_iterations_ << ","
                    << iteration << std::endl;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ =
                ikfom::manifold::A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < int(n); i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (kalman_gain_.template block<3, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<3, 1>(
                    idx, i) = rotation_jacobian_
                            * (state_gain_.template block<3, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }
            if (n > measurement_dof_) {
              for (int i = 0; i < measurement_dof_; i++) {
                kalman_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (kalman_gain_.template block<2, 1>(idx, i));
              }
            } else {
              for (int i = 0; i < n; i++) {
                state_gain_.template block<2, 1>(
                    idx, i) = gravity_jacobian_
                            * (state_gain_.template block<2, 1>(idx, i));
              }
            }
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }
          if (n > measurement_dof_) {
            covariance_ = linearized_covariance_
                        - kalman_gain_ * h_x * covariance_;
          } else {
            covariance_ = linearized_covariance_ - state_gain_ * covariance_;
          }
          return;
        }
      }
    }

    /**
     * @brief FAST-LIO2 点面更新。对同一帧反复线性化，最后一次才提交后验协方差。
     * @param[in] R 单个残差的共同方差，必须为正。
     * @param[in,out] solve_time 累加求解耗时，单位为秒，不含匹配回调。
     * @pre 回调提供 N 维残差和 N×12 雅可比，前 12 个误差量按位姿和外参排列。
     */
    void update_iterated_dyn_share_modified(double R, double& solve_time) {
      DynamicShareData<scalar_type> dyn_share;
      dyn_share.valid = true;
      dyn_share.converge = true;
      int converged_iterations_ = 0;
      // 固定这一帧的 IMU 预测结果。每轮都相对同一个先验计算修正。
      state predicted_state_ = state_;
      cov predicted_covariance_ = covariance_;
      int measurement_dof_;

      Matrix<scalar_type, n, 1> K_h;
      Matrix<scalar_type, n, n> state_gain_;

      vectorized_state accumulated_error_ = vectorized_state::Zero();
      for (int iteration = -1; iteration < maximum_iter; ++iteration) {
        dyn_share.valid = true;
        // 进入 laserMapping.cpp 的 h_share_model。有效匹配数 N 随迭代变化。
        h_dyn_share(state_, dyn_share);

        if (!dyn_share.valid) {
          continue;
        }

#ifdef USE_sparse
        spMt measurement_jacobian_state_ = dyn_share.h_x.sparseView();
#else
        Eigen::Matrix<scalar_type, Eigen::Dynamic, 12>
            measurement_jacobian_state_ = dyn_share.h_x;
#endif
        double solve_start = omp_get_wtime();
        measurement_dof_ = measurement_jacobian_state_.rows();
        vectorized_state error_state_delta_;
        // 计算当前迭代点相对预测点的 23 维误差。它和 N 维点面残差含义不同。
        state_.boxminus(error_state_delta_, predicted_state_);
        accumulated_error_ = error_state_delta_;

        // 从先验协方差重新开始，将旋转与重力的误差基底移到当前线性化点。
        covariance_ = predicted_covariance_;

        Matrix<scalar_type, 3, 3> rotation_jacobian_;
        ikfom::manifold::Vector<3, scalar_type> rotation_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.SO3_state.begin();
             it != state_.SO3_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 3; i++) {
            rotation_delta_(i) = error_state_delta_(idx + i);
          }

          rotation_jacobian_ =
              ikfom::manifold::A_matrix(rotation_delta_).transpose();
          accumulated_error_.template block<3, 1>(
              idx, 0) = rotation_jacobian_
                      * accumulated_error_.template block<3, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<3, 1>(idx, i) =
                rotation_jacobian_ * (covariance_.template block<3, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 3>(
                i, idx) = (covariance_.template block<1, 3>(i, idx))
                        * rotation_jacobian_.transpose();
          }
        }

        Matrix<scalar_type, 2, 2> gravity_jacobian_;
        ikfom::manifold::Vector<2, scalar_type> gravity_delta_;
        for (std::vector<std::pair<int, int>>::iterator it =
                 state_.S2_state.begin();
             it != state_.S2_state.end(); it++) {
          int idx = (*it).first;
          for (int i = 0; i < 2; i++) {
            gravity_delta_(i) = error_state_delta_(idx + i);
          }

          Eigen::Matrix<scalar_type, 2, 3> Nx;
          Eigen::Matrix<scalar_type, 3, 2> Mx;
          state_.S2_Nx_yy(Nx, idx);
          predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
          gravity_jacobian_ = Nx * Mx;
          accumulated_error_.template block<2, 1>(
              idx, 0) = gravity_jacobian_
                      * accumulated_error_.template block<2, 1>(idx, 0);
          for (int i = 0; i < n; i++) {
            covariance_.template block<2, 1>(idx, i) =
                gravity_jacobian_ * (covariance_.template block<2, 1>(idx, i));
          }
          for (int i = 0; i < n; i++) {
            covariance_.template block<1, 2>(
                i, idx) = (covariance_.template block<1, 2>(i, idx))
                        * gravity_jacobian_.transpose();
          }
        }

        // 匹配少于状态自由度时，给 H 右侧补零，在 N 维观测空间求逆。
        if (n > measurement_dof_) {
          Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> h_x_cur =
              Eigen::Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic>::Zero(
                  measurement_dof_, n);
          h_x_cur.topLeftCorner(measurement_dof_,
                                12) = measurement_jacobian_state_;

          Matrix<scalar_type, Eigen::Dynamic, Eigen::Dynamic> kalman_gain_ =
              covariance_ * h_x_cur.transpose()
              * (h_x_cur * covariance_ * h_x_cur.transpose() / R
                 + Eigen::Matrix<double, Dynamic, Dynamic>::Identity(
                     measurement_dof_, measurement_dof_))
                    .inverse()
              / R;
          K_h = kalman_gain_ * dyn_share.h;
          state_gain_ = kalman_gain_ * h_x_cur;

        } else {
          // 稀疏和稠密 H 共用 12×12 的正规矩阵，避免两套增益公式不一致。
          // 匹配较多时累加 H 的正规矩阵，在状态空间求逆，避免构造 N×N 矩阵。
          cov information_matrix_ = (covariance_ / R).inverse();

          Eigen::Matrix<scalar_type, 12, 12> HTH(
              measurement_jacobian_state_.transpose()
              * measurement_jacobian_state_);
          information_matrix_.template block<12, 12>(0, 0) += HTH;

          cov P_inv = information_matrix_.inverse();

          K_h = P_inv.template block<n, 12>(0, 0)
              * measurement_jacobian_state_.transpose() * dyn_share.h;

          state_gain_.setZero();
          state_gain_.template block<n, 12>(
              0, 0) = P_inv.template block<n, 12>(0, 0) * HTH;
        }

        // K_h 是观测项，第二项补偿迭代点相对先验的偏移。两项都是 n 维。
        Matrix<scalar_type, n, 1> state_correction_ =
            K_h
            + (state_gain_ - Matrix<scalar_type, n, n>::Identity())
                  * accumulated_error_;
        state previous_state_ = state_;
        state_.boxplus(state_correction_);
        dyn_share.converge = true;
        // 逐分量比较阈值。平移用米，旋转用弧度，不能共用一个范数阈值。
        for (int i = 0; i < n; i++) {
          if (std::fabs(state_correction_[i]) > limit[i]) {
            dyn_share.converge = false;
            break;
          }
        }
        if (dyn_share.converge) {
          converged_iterations_++;
        }

        // 临近上限若一直未收敛，下一轮强制重新匹配一次。
        if (!converged_iterations_ && iteration == maximum_iter - 2) {
          dyn_share.converge = true;
        }

        // 累计两次满足阈值或到达末轮后，把误差协方差移到修正后的切空间。
        if (converged_iterations_ > 1 || iteration == maximum_iter - 1) {
          linearized_covariance_ = covariance_;

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.SO3_state.begin();
               it != state_.SO3_state.end(); it++) {
            int idx = (*it).first;
            for (int i = 0; i < 3; i++) {
              rotation_delta_(i) = state_correction_(i + idx);
            }
            rotation_jacobian_ =
                ikfom::manifold::A_matrix(rotation_delta_).transpose();
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (covariance_.template block<3, 1>(idx, i));
            }

            for (int i = 0; i < 12; i++) {
              state_gain_.template block<3, 1>(
                  idx, i) = rotation_jacobian_
                          * (state_gain_.template block<3, 1>(idx, i));
            }

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 3>(i, idx) =
                  (linearized_covariance_.template block<1, 3>(i, idx))
                  * rotation_jacobian_.transpose();
              covariance_.template block<1, 3>(
                  i, idx) = (covariance_.template block<1, 3>(i, idx))
                          * rotation_jacobian_.transpose();
            }
          }

          for (typename std::vector<std::pair<int, int>>::iterator it =
                   state_.S2_state.begin();
               it != state_.S2_state.end(); it++) {
            int idx = (*it).first;

            for (int i = 0; i < 2; i++) {
              gravity_delta_(i) = state_correction_(i + idx);
            }

            Eigen::Matrix<scalar_type, 2, 3> Nx;
            Eigen::Matrix<scalar_type, 3, 2> Mx;
            state_.S2_Nx_yy(Nx, idx);
            predicted_state_.S2_Mx(Mx, gravity_delta_, idx);
            gravity_jacobian_ = Nx * Mx;
            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (covariance_.template block<2, 1>(idx, i));
            }

            for (int i = 0; i < 12; i++) {
              state_gain_.template block<2, 1>(
                  idx, i) = gravity_jacobian_
                          * (state_gain_.template block<2, 1>(idx, i));
            }

            for (int i = 0; i < n; i++) {
              linearized_covariance_.template block<1, 2>(i, idx) =
                  (linearized_covariance_.template block<1, 2>(i, idx))
                  * gravity_jacobian_.transpose();
              covariance_.template block<1, 2>(
                  i, idx) = (covariance_.template block<1, 2>(i, idx))
                          * gravity_jacobian_.transpose();
            }
          }

          // 只需前 12 列的 KH
          // 与对应的协方差行相乘，其余状态通过互协方差得到修正。
          covariance_ = linearized_covariance_
                      - state_gain_.template block<n, 12>(0, 0)
                            * covariance_.template block<12, n>(0, 0);

          solve_time += omp_get_wtime() - solve_start;
          return;
        }
        solve_time += omp_get_wtime() - solve_start;
      }
    }

    /**
     * @brief 替换状态，并在索引表为空时登记流形字段。
     */
    void change_x(state& input_state) {
      state_ = input_state;
      if ((!state_.vect_state.size()) && (!state_.SO3_state.size())
          && (!state_.S2_state.size())) {
        state_.build_S2_state();
        state_.build_SO3_state();
        state_.build_vect_state();
      }
    }

    /**
     * @brief 替换误差协方差，行列顺序必须与复合状态的 DOF 顺序一致。
     */
    void change_P(cov& input_cov) {
      covariance_ = input_cov;
    }

    /**
     * @brief 借用当前状态，只读引用随滤波器一起失效。
     */
    const state& get_x() const {
      return state_;
    }
    /**
     * @brief 借用当前误差协方差，后续预测和更新会改变其内容。
     */
    const cov& get_P() const {
      return covariance_;
    }

  private:
    state state_;     ///< 当前状态，预测时推进，观测时反复修正。
    cov covariance_;  ///< 当前切空间的误差协方差。
    spMt state_transition_sparse_;
    cov state_transition_ = cov::Identity();
    cov linearized_covariance_ = cov::Identity();

    processModel* f;
    processMatrix1* f_x;
    processMatrix2* f_w;

    measurementModel* measurement_fn;
    measurementMatrix1* state_jacobian_fn;
    measurementMatrix2* noise_jacobian_fn;

    measurementModel_dyn* h_dyn;
    measurementMatrix1_dyn* h_x_dyn;
    measurementMatrix2_dyn* h_v_dyn;

    measurementModel_share* h_share;
    measurementModel_dyn_share* h_dyn_share;

    int maximum_iter = 0;
    scalar_type limit[n];  ///< 逐分量收敛阈值，顺序与 boxplus 相同。

    /**
     * @brief 旧版增量保护逻辑，假定旋转排在位置之前。FAST-LIO2
     * 主更新路径未调用。
     */
    template <typename T>
    T check_safe_update(T _temp_vec) {
      T temp_vec = _temp_vec;
      if (std::isnan(temp_vec(0, 0))) {
        temp_vec.setZero();
        return temp_vec;
      }
      double angular_dis = temp_vec.block(0, 0, 3, 1).norm() * 57.3;
      double pos_dis = temp_vec.block(3, 0, 3, 1).norm();
      if (angular_dis >= 20 || pos_dis > 1) {
        printf("Angular dis = %.2f, pos dis = %.2f\r\n", angular_dis, pos_dis);
        temp_vec.setZero();
      }
      return temp_vec;
    }

  public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

}  // namespace ikfom

#endif
