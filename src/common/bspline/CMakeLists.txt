cmake_minimum_required(VERSION 3.22)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(pure_nav_bspline LANGUAGES CXX)
    option(PURE_NAV_BUILD_TESTS "构建 B 样条算法测试" ON)
    if(PURE_NAV_BUILD_TESTS)
        enable_testing()
    endif()
endif()

find_package(Eigen3 REQUIRED)
add_library(pure_nav_bspline STATIC
    src/bspline_optimizer.cpp src/detail/basis.cpp
    src/detail/cost_cache.cpp src/detail/cost_function.cpp
    src/detail/esdf_utils.cpp src/detail/gradient_descent.cpp
    src/detail/grid_utils.cpp)
target_compile_features(pure_nav_bspline PUBLIC cxx_std_17)
target_include_directories(pure_nav_bspline PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_bspline PUBLIC Eigen3::Eigen)

# 主工程的测试入口另行注册；独立构建时可直接运行已有算法测试。
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND PURE_NAV_BUILD_TESTS)
    find_package(GTest REQUIRED)
    add_executable(test_bspline test/test_bspline.cpp)
    target_link_libraries(test_bspline PRIVATE pure_nav_bspline GTest::gtest_main)
    add_test(NAME bspline COMMAND test_bspline)
endif()
