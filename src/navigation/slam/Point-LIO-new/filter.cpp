#include <Eigen/QR>

#include "ikfom.hpp"

namespace pure::slam::pointlio_new {
  void compressObservation(detail::Observation& observation) {
    auto& h = observation.h;
    if (h.rows() <= h.cols()) {
      return;
    }
    // H = Q [R; 0]。等方差噪声经过正交变换仍然独立，Qᵀz 的尾部
    // 与状态无关。仅保留 R 和前六个残差，无需构造点数平方大小的矩阵。
    const Eigen::HouseholderQR<Eigen::MatrixXd> qr(h);
    const Eigen::VectorXd rotated = qr.householderQ().adjoint()
                                  * observation.residual;
    observation.residual = rotated.head(h.cols());
    h = qr.matrixQR().topRows(h.cols()).triangularView<Eigen::Upper>();
  }

  std::unique_ptr<detail::Filter> makeInputFilter() {
    return std::make_unique<Ikfom<InputState>>();
  }

  std::unique_ptr<detail::Filter> makeOutputFilter(OutputOptions options) {
    return std::make_unique<Ikfom<OutputState>>(options);
  }
}  // namespace pure::slam::pointlio_new
