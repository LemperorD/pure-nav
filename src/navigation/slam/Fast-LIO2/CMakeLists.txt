# 单独暴露 Fast-LIO2 流形与滤波器头文件，并通过内联命名空间避免与其他 SLAM 实现发生 ODR 冲突。
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
add_library(pure_nav_fastlio_mtk INTERFACE)
target_include_directories(pure_nav_fastlio_mtk INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_fastlio_mtk INTERFACE Eigen3::Eigen Boost::headers)

# 核心内核库（无 ROS 依赖）：包含 ikd-Tree、预处理、惯导去畸变与建图核心。
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(PCL REQUIRED COMPONENTS common filters)
add_library(pure_nav_fastlio STATIC
    include/ikd-Tree/ikd_Tree.cpp
    src/preprocess.cpp
    src/IMU_Processing.cpp
    src/laserMapping.cpp)
target_include_directories(pure_nav_fastlio PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
set_source_files_properties(src/laserMapping.cpp src/IMU_Processing.cpp
    PROPERTIES COMPILE_OPTIONS "-O1;-g0")
target_link_libraries(pure_nav_fastlio PUBLIC
    pure_nav_fastlio_mtk
    Threads::Threads
    OpenMP::OpenMP_CXX
    ${PCL_LIBRARIES})
target_include_directories(pure_nav_fastlio SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})

# 原生 SLAM 产品适配器，接入 pure_nav_slam 统一工厂。
add_library(pure_nav_fastlio2 OBJECT
    native/product.cpp
    native/filter.cpp
    native/parameters.cpp)
target_link_libraries(pure_nav_fastlio2 PRIVATE
    pure_nav_core
    pure_nav_config
    pure_nav_fastlio)
target_include_directories(pure_nav_fastlio2 PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
set_source_files_properties(native/filter.cpp
    PROPERTIES COMPILE_OPTIONS "-O1;-g0")

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_fastlio_mtk test/manifold_test.cpp)
    target_link_libraries(test_fastlio_mtk PRIVATE pure_nav_fastlio_mtk)
    add_test(NAME fastlio_mtk COMMAND test_fastlio_mtk)

    foreach(part IN ITEMS filter map pipeline)
        add_executable(test_fastlio_${part} test/${part}_test.cpp)
        target_link_libraries(test_fastlio_${part} PRIVATE pure_nav_fastlio)
        add_test(NAME fastlio_${part} COMMAND test_fastlio_${part})
    endforeach()
    # 避免为仅验证数值的高维 Eigen 模板生成大量优化代码。
    target_compile_options(test_fastlio_filter PRIVATE -O0 -g0)
    target_compile_options(test_fastlio_pipeline PRIVATE -O0 -g0)

    # 两种存储格式运行同一组数值检查，错开模板实例化以降低峰值内存。
    add_executable(test_fastlio_sparse test/filter_test.cpp)
    target_link_libraries(test_fastlio_sparse PRIVATE pure_nav_fastlio)
    target_compile_definitions(test_fastlio_sparse PRIVATE USE_sparse)
    target_compile_options(test_fastlio_sparse PRIVATE -O0 -g0)
    add_dependencies(test_fastlio_sparse test_fastlio_filter)
    add_test(NAME fastlio_sparse COMMAND test_fastlio_sparse)
endif()
