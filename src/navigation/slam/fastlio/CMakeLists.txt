# 单独暴露学习版头文件，避免与其他 SLAM 实现的 MTK 混用。
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
add_library(pure_nav_fastlio_mtk INTERFACE)
target_include_directories(pure_nav_fastlio_mtk INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_fastlio_mtk INTERFACE Eigen3::Eigen Boost::headers)

# 地图与滤波器仅供独立学习，保持现有定位产品的链接关系不变。
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
add_library(pure_nav_fastlio STATIC include/ikd-Tree/ikd_Tree.cpp)
target_link_libraries(pure_nav_fastlio PUBLIC pure_nav_fastlio_mtk Threads::Threads
    OpenMP::OpenMP_CXX ${PCL_LIBRARIES})
target_include_directories(pure_nav_fastlio SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_fastlio_mtk test/manifold_test.cpp)
    target_link_libraries(test_fastlio_mtk PRIVATE pure_nav_fastlio_mtk)
    add_test(NAME fastlio_mtk COMMAND test_fastlio_mtk)

    foreach(part IN ITEMS filter map)
        add_executable(test_fastlio_${part} test/${part}_test.cpp)
        target_link_libraries(test_fastlio_${part} PRIVATE pure_nav_fastlio)
        add_test(NAME fastlio_${part} COMMAND test_fastlio_${part})
    endforeach()
    # 避免为仅验证数值的高维 Eigen 模板生成大量优化代码。
    target_compile_options(test_fastlio_filter PRIVATE -O0 -g0)

    # 两种存储格式运行同一组数值检查，错开模板实例化以降低峰值内存。
    add_executable(test_fastlio_sparse test/filter_test.cpp)
    target_link_libraries(test_fastlio_sparse PRIVATE pure_nav_fastlio)
    target_compile_definitions(test_fastlio_sparse PRIVATE USE_sparse)
    target_compile_options(test_fastlio_sparse PRIVATE -O0 -g0)
    add_dependencies(test_fastlio_sparse test_fastlio_filter)
    add_test(NAME fastlio_sparse COMMAND test_fastlio_sparse)
endif()
