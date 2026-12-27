find_package(Boost REQUIRED)
add_library(pure_nav_pointlio OBJECT native/product.cpp native/filter.cpp native/output_filter.cpp native/parameters.cpp)
target_link_libraries(pure_nav_pointlio PRIVATE pure_nav_core pure_nav_config Boost::headers)
target_include_directories(pure_nav_pointlio PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
target_include_directories(pure_nav_pointlio SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(pure_nav_pointlio PRIVATE -Wno-unused-parameter -Wno-sign-compare)
# These IKFoM classes are incompatible with Faster-LIO's copies; isolate symbols.
target_compile_definitions(pure_nav_pointlio PRIVATE faster_lio=pure_point_ivox MTK=pure_point_mtk esekfom=pure_point_esekfom)
