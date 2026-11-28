# 自瞄接入层：产品、工厂与设备后端加载器；算法内核位于上一级
# detector/predictor/gimbal，其源码由本库统一编译（对齐导航 nav_common 装配）。
add_library(pure_nav_auto_aim STATIC
    detector/factory.cpp
    detector/product.cpp
    tracker/factory.cpp
    tracker/product.cpp
    solver/factory.cpp
    solver/product.cpp
    runtime/autoaim_backend.cpp
    runtime/autoaim_config.cpp
    ../detector/color_detector.cpp
    ../predictor/constant_velocity.cpp
    ../gimbal/gimbal_solver.cpp)
target_include_directories(pure_nav_auto_aim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_link_libraries(pure_nav_auto_aim PUBLIC pure_nav_core
    PRIVATE pure_nav_config ${CMAKE_DL_LIBS})
target_compile_definitions(pure_nav_auto_aim PRIVATE
    PURE_NAV_AUTOAIM_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_autoaim test/autoaim_test.cpp)
    target_include_directories(test_autoaim PRIVATE
        ${PROJECT_SOURCE_DIR}/src/test/test_common)
    target_link_libraries(test_autoaim PRIVATE pure_nav_auto_aim)
    add_test(NAME autoaim_contracts COMMAND test_autoaim)
endif()
