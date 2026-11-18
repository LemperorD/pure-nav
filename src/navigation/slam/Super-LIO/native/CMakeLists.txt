add_library(pure_nav_superlio OBJECT product.cpp filter.cpp parameters.cpp
    ../src/super_lio/src/lio/ESKF.cpp ../src/super_lio/src/lio/params.cpp
    ../src/basic/src/Manifold.cpp)
target_link_libraries(pure_nav_superlio PRIVATE pure_nav_core pure_nav_config)
target_include_directories(pure_nav_superlio PRIVATE ${PURE_NAV_SLAM_ROOT} ${PURE_NAV_SLAM_ROOT}/include)
target_include_directories(pure_nav_superlio SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ../src/basic/include ../src/super_lio/include)
target_compile_definitions(pure_nav_superlio PRIVATE ROOT="${CMAKE_CURRENT_SOURCE_DIR}/../src/super_lio/")
