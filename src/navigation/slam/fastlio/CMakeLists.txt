# 单独暴露学习版头文件，避免与其他 SLAM 实现的 MTK 混用。
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
add_library(pure_nav_fastlio_mtk INTERFACE)
target_include_directories(pure_nav_fastlio_mtk INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(pure_nav_fastlio_mtk INTERFACE Eigen3::Eigen Boost::headers)

# 地图与滤波器仅供独立学习，保持现有定位产品的链接关系不变。
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(PCL REQUIRED COMPONENTS common filters)
add_library(pure_nav_fastlio STATIC include/ikd-Tree/ikd_Tree.cpp
    src/preprocess.cpp src/IMU_Processing.cpp src/laserMapping.cpp)
target_include_directories(pure_nav_fastlio PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
set_source_files_properties(src/laserMapping.cpp src/IMU_Processing.cpp
    PROPERTIES COMPILE_OPTIONS "-O1;-g0")
target_link_libraries(pure_nav_fastlio PUBLIC pure_nav_fastlio_mtk Threads::Threads
    OpenMP::OpenMP_CXX ${PCL_LIBRARIES})
target_include_directories(pure_nav_fastlio SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})

# 原版消息需要 ROS 1 工作空间预先生成 fast_lio/Pose6D.h。
option(FASTLIO_USE_ROS1 "构建 FAST-LIO 学习版 ROS 1 节点" OFF)
if(FASTLIO_USE_ROS1)
    find_package(catkin REQUIRED COMPONENTS roscpp nav_msgs sensor_msgs tf
        pcl_conversions livox_ros_driver fast_lio)
    find_package(PCL REQUIRED COMPONENTS io)
    target_compile_definitions(pure_nav_fastlio PUBLIC FASTLIO_USE_ROS1)
    target_include_directories(pure_nav_fastlio SYSTEM PUBLIC ${catkin_INCLUDE_DIRS})
    target_sources(pure_nav_fastlio PRIVATE src/ros1_points.cpp)
    target_link_libraries(pure_nav_fastlio PUBLIC ${catkin_LIBRARIES} ${PCL_LIBRARIES})
    add_executable(fastlio_learning_node src/ros1_node.cpp)
    target_link_libraries(fastlio_learning_node PRIVATE pure_nav_fastlio)
endif()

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
