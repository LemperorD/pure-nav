#include "simulation_config.hpp"

#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <stdexcept>
#include <system_error>

namespace pure::app {
  namespace {
    // 后端只接受文件路径并严格检查顶层键。用匿名内存文件传递剥离应用参数的
    // 场景，复用完整校验，不修改原 YAML，也不要求配置目录可写。
    class SceneFile {
    public:
      SceneFile() : fd_(memfd_create("pure-nav-scene", MFD_CLOEXEC)) {
        if (fd_ < 0) {
          throw std::system_error(errno, std::generic_category(),
                                  "memfd_create");
        }
      }
      ~SceneFile() {
        close(fd_);
      }
      SceneFile(const SceneFile&) = delete;
      SceneFile& operator=(const SceneFile&) = delete;

      simulation::SimulationConfig load(const YAML::Node& root) const {
        const auto data = YAML::Dump(root);
        std::size_t offset = 0;
        while (offset < data.size()) {
          const auto count = write(fd_, data.data() + offset,
                                   data.size() - offset);
          if (count < 0 && errno == EINTR) {
            continue;
          }
          if (count <= 0) {
            throw std::system_error(errno, std::generic_category(),
                                    "write simulation scene");
          }
          offset += count;
        }
        return simulation::loadConfig("/proc/self/fd/" + std::to_string(fd_));
      }

    private:
      int fd_;
    };
  }  // namespace

  SimulationSettings loadSimulationSettings(const std::filesystem::path& path) {
    namespace cfg = common::config;
    auto root = cfg::load(path);
    const YAML::Node& scene = root;
    const auto runtime = scene["runtime"];
    const auto navigation = scene["simulation_navigation"];
    if (!runtime && !navigation) {
      return {simulation::loadConfig(path), {}};
    }
    if (runtime && navigation) {
      throw std::invalid_argument("choose runtime or simulation_navigation");
    }
    const auto section = runtime ? runtime : navigation;
    if (!section.IsMap()) {
      throw std::invalid_argument("simulation runtime must be a mapping");
    }
    root.remove(runtime ? "runtime" : "simulation_navigation");
    for (const auto* key : {"world", "vehicle_frames"}) {
      if (scene[key]) {
        root[key] =
            cfg::resolve(path, cfg::value<std::string>(scene, key)).string();
      }
    }
    return {SceneFile().load(root), section};
  }
}  // namespace pure::app
