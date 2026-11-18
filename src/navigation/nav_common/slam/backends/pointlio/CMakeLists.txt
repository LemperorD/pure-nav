add_library(pure_nav_pointlio OBJECT product.cpp filter.cpp parameters.cpp)
target_link_libraries(pure_nav_pointlio PRIVATE pure_nav_core pure_nav_config)
target_include_directories(pure_nav_pointlio PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
target_include_directories(pure_nav_pointlio SYSTEM PRIVATE ${PURE_NAV_SLAM_ALGORITHM_ROOT}/Point-LIO/include)
target_compile_options(pure_nav_pointlio PRIVATE -Wno-unused-parameter -Wno-sign-compare)
# These IKFoM classes are incompatible with Faster-LIO's copies; isolate symbols.
target_compile_definitions(pure_nav_pointlio PRIVATE MTK=pure_point_mtk esekfom=pure_point_esekfom)
