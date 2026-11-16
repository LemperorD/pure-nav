find_package(PCL REQUIRED COMPONENTS common kdtree)
set(_super ${CMAKE_CURRENT_SOURCE_DIR}/Super-LIO/src)
add_library(pure_nav_slam STATIC
    src/slam.cpp src/super_filter.cpp src/point_filter.cpp src/faster_filter.cpp
    ${_super}/super_lio/src/lio/ESKF.cpp
    ${_super}/super_lio/src/lio/params.cpp
    ${_super}/basic/src/Manifold.cpp)
target_include_directories(pure_nav_slam PUBLIC include PRIVATE src)
target_include_directories(pure_nav_slam SYSTEM PRIVATE
    ${PCL_INCLUDE_DIRS}
    ${_super}/basic/include ${_super}/super_lio/include
    ${CMAKE_CURRENT_SOURCE_DIR}/Point-LIO/include
    ${CMAKE_CURRENT_SOURCE_DIR}/faster-lio/include)
target_link_libraries(pure_nav_slam PUBLIC pure_nav_core PRIVATE ${PCL_LIBRARIES})
target_compile_definitions(pure_nav_slam PRIVATE ROOT="${_super}/super_lio/")
# Keep upstream template/filter warnings local to their translation units.
set_source_files_properties(src/point_filter.cpp src/faster_filter.cpp PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter;-Wno-sign-compare")
add_executable(pure_nav_slam_cli ${PROJECT_SOURCE_DIR}/src/app/slam.cpp)
target_link_libraries(pure_nav_slam_cli PRIVATE pure_nav_slam)
if(PURE_NAV_BUILD_TESTS)
    add_executable(test_slam test/test_slam.cpp)
    target_link_libraries(test_slam PRIVATE pure_nav_slam)
    add_test(NAME slam_products COMMAND test_slam)
endif()
# The two upstream IKFoM copies define incompatible classes with the same names.
# Isolate Point-LIO symbols, not just include paths, when linking both products.
set_source_files_properties(src/point_filter.cpp PROPERTIES
    COMPILE_DEFINITIONS "MTK=pure_point_mtk;esekfom=pure_point_esekfom")
