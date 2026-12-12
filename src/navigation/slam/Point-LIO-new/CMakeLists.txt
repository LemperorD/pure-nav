add_library(pure_nav_pointlio OBJECT
    filter.cpp
    parameters.cpp
    product.cpp
    voxel_index.cpp)
target_link_libraries(pure_nav_pointlio PRIVATE pure_nav_core pure_nav_config)
target_include_directories(pure_nav_pointlio PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
