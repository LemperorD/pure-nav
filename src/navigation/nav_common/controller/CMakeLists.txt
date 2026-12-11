get_filename_component(PURE_NAV_NAV_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
get_filename_component(PURE_NAV_NAV_COMMON_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(PURE_NAV_PID_ROOT "${PURE_NAV_NAV_ROOT}/controller/pid_controller")
find_package(acados REQUIRED CONFIG HINTS
    "${PURE_NAV_THIRDPARTY_PREFIX}/cmake"
    "${CMAKE_BINARY_DIR}/thirdparty/install/cmake")
add_library(pure_nav_controller STATIC ${PURE_NAV_PID_ROOT}/src/core/pid.cpp
    ${PURE_NAV_PID_ROOT}/tracking.cpp factory.cpp
    ${PURE_NAV_NAV_ROOT}/controller/mpc_controller/mpc.cpp)
target_include_directories(pure_nav_controller PUBLIC
    ${PURE_NAV_NAV_COMMON_ROOT}/.. ${PURE_NAV_NAV_COMMON_ROOT} ${PURE_NAV_PID_ROOT}/include ${PURE_NAV_NAV_ROOT}/controller)
target_link_libraries(pure_nav_controller PUBLIC pure_nav_core PRIVATE pure_nav_config acados)
target_compile_definitions(pure_nav_controller PRIVATE
    PURE_NAV_CONTROLLER_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/backends")
