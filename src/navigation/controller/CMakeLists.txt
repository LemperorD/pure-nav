find_package(yaml-cpp REQUIRED)
add_library(pure_nav_controller STATIC omni_pid/src/core/pid.cpp common/factory.cpp)
target_include_directories(pure_nav_controller PUBLIC include omni_pid/include PRIVATE ..)
target_link_libraries(pure_nav_controller PUBLIC pure_nav_core PRIVATE pure_nav_config yaml-cpp)
target_compile_definitions(pure_nav_controller PRIVATE
    PURE_NAV_CONTROLLER_DEFAULT_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../../../config/controller.yaml")
