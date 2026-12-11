#include <cmath>
#include <iostream>
#include <stdexcept>

#include "mpc_controller/mpc.hpp"

using pure::core::Vec3d;
using namespace pure::controller::mpc;
void check(bool value) {
  if (!value) {
    throw std::runtime_error("MPC contract failed");
  }
}
int main() {
  try {
    Options options;
    Solver solver(options);
    std::vector<Reference> references(options.horizon);
    for (auto& r : references) {
      r.pose = {2, -1, 0.7};
    }
    Vec3d state = Vec3d::Zero();
    double initial_error = (state - references.back().pose).norm();
    for (int k = 0; k < 300; ++k) {
      const auto solution = solver.solve(state, references, .8, 1.);
      check(solution.valid && solution.predicted.size() == references.size());
      check(solution.velocity.head<2>().norm() <= .8 + 1e-9);
      check(std::abs(solution.velocity.z()) <= 1. + 1e-9);
      state += options.step_s * solution.velocity;
    }
    check((state - references.back().pose).norm() < .02);
    check((state - references.back().pose).norm() < initial_error * .01);
    solver.reset();
    for (auto& r : references) {
      r.pose.setZero();
    }
    check(solver.solve(Vec3d::Zero(), references, 1, 1).velocity.norm()
          < 1e-10);
    check(!solver.solve(state, {}, 1, 1).valid);
    check(!solver.solve(state, references, 0, 1).valid);
    references[0].pose.x() = NAN;
    check(!solver.solve(state, references, 1, 1).valid);
    options.horizon = 0;
    bool rejected = false;
    try {
      Solver invalid(options);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    check(rejected);
    std::cout
        << "MPC bounded tracking, convergence, reset and rejection passed\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
