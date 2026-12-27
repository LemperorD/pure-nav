# 单独暴露学习版头文件，避免与其他 SLAM 实现的 MTK 混用。
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
add_library(pure_nav_fastlio_mtk INTERFACE)
target_include_directories(pure_nav_fastlio_mtk INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_fastlio_mtk INTERFACE Eigen3::Eigen Boost::headers)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_fastlio_mtk test/manifold_test.cpp)
    target_link_libraries(test_fastlio_mtk PRIVATE pure_nav_fastlio_mtk)
    add_test(NAME fastlio_mtk COMMAND test_fastlio_mtk)
endif()
