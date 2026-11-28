#include <cmath>
#include <memory>
#include <stdexcept>

#include "autoaim_common/factory_detail.hpp"
#include "autoaim_common/solver.hpp"
#include "autoaim_common/solver/product.hpp"
#include "config/yaml.hpp"

namespace pure::autoaim {
  namespace cfg = common::config;

  std::filesystem::path defaultSolverConfigPath(const std::string& algorithm) {
    if (algorithm != "gimbal") {
      throw std::invalid_argument("unknown solver algorithm: " + algorithm);
    }
    return cfg::moduleFile(std::filesystem::path(PURE_NAV_AUTOAIM_ROOT)
                           / "solver" / "backends" / algorithm);
  }

  std::unique_ptr<core::IAutoAimFactory> makeSolverFactoryFor(
      const std::string& algorithm) {
    const auto path = defaultSolverConfigPath(algorithm);
    const auto root = cfg::load(path);
    if (cfg::value<std::string>(root, "algorithm") != algorithm) {
      throw std::invalid_argument("solver config belongs to another algorithm: "
                                  + path.string());
    }
    return makeSolverFactory(path);
  }

  std::unique_ptr<core::IAutoAimFactory> makeSolverFactory(
      const std::filesystem::path& path) {
    try {
      const auto root = cfg::load(path);
      cfg::keys(root,
                {"version", "algorithm", "frequency_hz", "gimbal_offset_m",
                 "validity_s"},
                "solver");
      if (cfg::value<int>(root, "version") != 1
          || cfg::value<std::string>(root, "algorithm") != "gimbal") {
        throw std::invalid_argument("unsupported solver version or algorithm");
      }
      detail::GimbalSolver::Options options;
      options.frequency_hz = cfg::number(root, "frequency_hz");
      detail::checkFrequency(options.frequency_hz, "solver");
      options.gimbal_offset_m = detail::readVector3(root, "gimbal_offset_m");
      options.validity_s = cfg::number(root, "validity_s");
      if (options.validity_s > 1) {
        throw std::invalid_argument("validity_s exceeds 1 s");
      }
      return std::make_unique<core::AutoAimFactory<detail::GimbalSolver>>(
          [options] {
            return std::make_unique<detail::GimbalSolver>(options);
          });
    } catch (const YAML::Exception& error) {
      throw std::invalid_argument(path.string() + ": " + error.what());
    }
  }

}  // namespace pure::autoaim
