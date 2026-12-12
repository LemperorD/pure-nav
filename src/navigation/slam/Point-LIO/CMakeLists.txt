add_library(pure_nav_pointlio OBJECT
    native/product.cpp
    native/parameters.cpp
    ../Point-LIO-new/filter.cpp)
target_link_libraries(pure_nav_pointlio PRIVATE pure_nav_core pure_nav_config)
target_include_directories(pure_nav_pointlio PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
target_include_directories(pure_nav_pointlio SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(pure_nav_pointlio PRIVATE -Wno-unused-parameter -Wno-sign-compare)
# Only the iVox namespace still overlaps with Faster-LIO.
set_source_files_properties(native/product.cpp PROPERTIES
    COMPILE_DEFINITIONS faster_lio=pure_point_ivox)
