#include "nav_common/runtime/navigation_backend.hpp"

#include <dlfcn.h>

#include <stdexcept>

namespace pure::app {

  NavigationBackendHandle loadNavigationBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path,
      ReadChassisMotion* read_chassis_motion) {
    // 销毁回调持有动态库，避免先卸载函数代码再释放后端资源。
    auto library = std::shared_ptr<void>(
        dlopen(library_path.c_str(), RTLD_NOW | RTLD_LOCAL), [](void* handle) {
          if (handle) {
            dlclose(handle);
          }
        });
    if (!library) {
      throw std::runtime_error(dlerror());
    }

    auto create = reinterpret_cast<CreateNavigationBackend>(
        dlsym(library.get(), "pure_nav_create_backend"));
    auto destroy = reinterpret_cast<DestroyNavigationBackend>(
        dlsym(library.get(), "pure_nav_destroy_backend"));
    if (!create || !destroy) {
      throw std::runtime_error(
          "backend must export create and destroy symbols");
    }

    auto backend = std::unique_ptr<NavigationBackend, DestroyNavigationBackend>(
        create(config_path.c_str()), destroy);
    if (!backend) {
      throw std::runtime_error("backend creation returned null");
    }
    if (!backend->next) {
      throw std::invalid_argument("backend must provide input callback");
    }

    NavigationBackendHandle result(
        backend.get(),
        [library, destroy](NavigationBackend* value) { destroy(value); });
    // Discover mode input separately so the existing device table layout is
    // compatible with libraries that only export create and destroy.
    if (read_chassis_motion) {
      *read_chassis_motion = reinterpret_cast<ReadChassisMotion>(
          dlsym(library.get(), "pure_nav_read_chassis_motion"));
    }
    backend.release();
    return result;
  }

}  // namespace pure::app
