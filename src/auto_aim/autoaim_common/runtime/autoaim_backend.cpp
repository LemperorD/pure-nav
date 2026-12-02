#include "autoaim_common/runtime/autoaim_backend.hpp"

#include <dlfcn.h>

#include <stdexcept>

namespace pure::app {

  AutoAimBackendHandle loadAutoAimBackend(
      const std::filesystem::path& library_path,
      const std::filesystem::path& config_path) {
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

    auto create = reinterpret_cast<CreateAutoAimBackend>(
        dlsym(library.get(), "pure_nav_create_autoaim_backend"));
    auto destroy = reinterpret_cast<DestroyAutoAimBackend>(
        dlsym(library.get(), "pure_nav_destroy_autoaim_backend"));
    if (!create || !destroy) {
      throw std::runtime_error(
          "backend must export autoaim create and destroy symbols");
    }

    auto backend = std::unique_ptr<AutoAimBackend, DestroyAutoAimBackend>(
        create(config_path.c_str()), destroy);
    if (!backend) {
      throw std::runtime_error("backend creation returned null");
    }
    if (!backend->next) {
      throw std::invalid_argument("backend must provide input callback");
    }

    AutoAimBackendHandle result(
        backend.get(),
        [library, destroy](AutoAimBackend* value) { destroy(value); });
    backend.release();
    return result;
  }

}  // namespace pure::app
