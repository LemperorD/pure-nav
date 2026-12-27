find_package(PCL REQUIRED COMPONENTS common)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
get_filename_component(PURE_NAV_SLAM_ALGORITHM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../slam" ABSOLUTE)
get_filename_component(PURE_NAV_NAV_COMMON_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
add_library(pure_nav_ikfom INTERFACE)
target_include_directories(pure_nav_ikfom INTERFACE
    ${PURE_NAV_SLAM_ALGORITHM_ROOT}/Fast-LIO2/include)
target_link_libraries(pure_nav_ikfom INTERFACE
    Eigen3::Eigen Boost::headers OpenMP::OpenMP_CXX)
add_library(pure_nav_slam STATIC lio_product.cpp factory.cpp parameters.cpp)
target_include_directories(pure_nav_slam PUBLIC ${PURE_NAV_NAV_COMMON_ROOT}/.. ${PURE_NAV_NAV_COMMON_ROOT})
target_include_directories(pure_nav_slam SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pure_nav_slam PUBLIC pure_nav_core PRIVATE pure_nav_config pure_nav_navigation_tools ${PCL_LIBRARIES})
target_compile_definitions(pure_nav_slam PRIVATE
    PURE_NAV_SLAM_CONFIG_DIR="${PROJECT_SOURCE_DIR}/config/slam")
add_subdirectory("${PURE_NAV_SLAM_ALGORITHM_ROOT}/Super-LIO" superlio)
add_subdirectory("${PURE_NAV_SLAM_ALGORITHM_ROOT}/Point-LIO" pointlio)
add_subdirectory("${PURE_NAV_SLAM_ALGORITHM_ROOT}/faster-lio" fasterlio)
add_subdirectory("${PURE_NAV_SLAM_ALGORITHM_ROOT}/Fast-LIO2" fastlio2)
target_link_libraries(pure_nav_slam PRIVATE
    pure_nav_superlio
    pure_nav_pointlio
    pure_nav_fasterlio
    pure_nav_fastlio2
    pure_nav_fastlio)

add_executable(pure_nav_slam_cli slam_cli.cpp)
target_link_libraries(pure_nav_slam_cli PRIVATE pure_nav_slam)
pure_nav_set_executable_output_directory(pure_nav_slam_cli tools)
add_executable(benchmark_pointlio ../test/slam/benchmark_pointlio.cpp)
target_link_libraries(benchmark_pointlio PRIVATE pure_nav_slam pure_nav_config)
pure_nav_set_executable_output_directory(benchmark_pointlio tools)

if(PURE_NAV_BUILD_TESTS)
    function(add_slam_test test_target test_case source)
        add_executable(${test_target} ../test/slam/${source})
        target_link_libraries(${test_target} PRIVATE pure_nav_slam pure_nav_config)
        target_compile_definitions(${test_target} PRIVATE
            PURE_NAV_TEST_CONFIG="${PROJECT_SOURCE_DIR}/config/slam/superlio.yaml")
        add_test(NAME ${test_case} COMMAND ${test_target})
    endfunction()
    add_slam_test(test_slam slam_products test_slam.cpp)
    add_slam_test(test_slam_configuration slam_configuration test_configuration.cpp)
    add_slam_test(test_pointlio_product pointlio_product test_pointlio_product.cpp)
endif()
