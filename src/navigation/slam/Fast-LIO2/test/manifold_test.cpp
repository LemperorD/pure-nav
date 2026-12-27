#include "ikfom/manifold_toolkit/build_manifold.hpp"
#include "ikfom/manifold_toolkit/manifold_type/S2.hpp"

namespace {
  using Vec3 = ikfom::manifold::Vector<3>;
  using Rotation = ikfom::manifold::SO3<double>;
  using Gravity = ikfom::manifold::S2<double, 98090, 10000, 1>;

  // 按 FAST-LIO2 的状态顺序检查误差与传播两套索引。
  // clang-format off
IKFOM_BUILD_MANIFOLD(State,
    ((Vec3, pos))
    ((Rotation, rot))
    ((Rotation, offset_R_L_I))
    ((Vec3, offset_T_L_I))
    ((Vec3, vel))
    ((Vec3, bg))
    ((Vec3, ba))
    ((Gravity, grav))
);
  // clang-format on
  static_assert(State::DOF == 23 && State::DIM == 24);
  static_assert(decltype(State::vel)::IDX == 12);
  static_assert(decltype(State::grav)::IDX == 21);
}  // namespace

int main() {
  constexpr double kTolerance = 1e-10;
  const State initial;
  State state = initial;
  using Error = Eigen::Matrix<double, State::DOF, 1>;
  Error delta = Error::LinSpaced(0.001, 0.023);
  state.boxplus(delta);
  Error recovered = Error::Zero();
  state.boxminus(recovered, initial);
  if (!recovered.isApprox(delta, kTolerance)) {
    return 1;
  }

  // 传播时位置取前三项，重力取最后三项。默认重力沿 X 轴。
  Eigen::Matrix<double, State::DIM, 1> rate;
  rate.setZero();
  rate[0] = 2.0;
  rate[23] = 1.0;
  State predicted = initial;
  predicted.oplus(rate, 0.5);
  const Eigen::Vector3d expected =
      Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()) * initial.grav.vec;
  if (!predicted.pos.isApprox(Eigen::Vector3d::UnitX(), kTolerance)
      || !predicted.grav.vec.isApprox(expected, kTolerance)) {
    return 2;
  }
  return 0;
}
