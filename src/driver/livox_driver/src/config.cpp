#include "config/yaml.hpp"
#include "livox_driver/livox_types.hpp"
namespace pure::driver {
  std::filesystem::path defaultLivoxConfigPath() {
    return common::config::moduleFile(PURE_NAV_LIVOX_CONFIG_DIR, "livox.yaml");
  }
  LivoxConfig loadLivoxConfig(const std::filesystem::path& path) {
    namespace cfg = common::config;
    const auto root = cfg::load(path);
    cfg::keys(root,
              {"version", "sdk_config", "shm_name", "shm_capacity",
               "point_cloud", "imu", "verbose"},
              "livox");
    cfg::version(root);
    LivoxConfig c;
    c.config_path = cfg::resolve(path,
                                 cfg::value<std::string>(root, "sdk_config"))
                        .string();
    if (c.config_path.empty()
        || !std::filesystem::is_regular_file(c.config_path)) {
      throw std::invalid_argument("Livox SDK config unavailable: "
                                  + c.config_path);
    }
    c.shm_name = cfg::value<std::string>(root, "shm_name");
    c.shm_capacity = cfg::count(root, "shm_capacity");
    if (c.shm_capacity > 1000000) {
      throw std::invalid_argument("invalid driver capacity");
    }
    c.enable_point_cloud = cfg::value<bool>(root, "point_cloud");
    c.enable_imu = cfg::value<bool>(root, "imu");
    c.verbose = cfg::value<bool>(root, "verbose");
    std::string error;
    if (!c.valid(&error)) {
      throw std::invalid_argument(error);
    }
    return c;
  }
}  // namespace pure::driver
