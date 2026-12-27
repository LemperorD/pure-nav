# 只公开共享滤波器和流形头文件，算法各自提供状态与观测模型。
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
add_library(pure_nav_ikfom INTERFACE)
target_include_directories(pure_nav_ikfom INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_ikfom INTERFACE
    Eigen3::Eigen Boost::headers OpenMP::OpenMP_CXX)
