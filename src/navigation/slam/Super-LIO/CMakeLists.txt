set(PURE_NAV_SUPER_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/src")
add_library(pure_nav_superlio OBJECT native/product.cpp native/filter.cpp native/parameters.cpp
    ${PURE_NAV_SUPER_ROOT}/super_lio/src/lio/ESKF.cpp
    ${PURE_NAV_SUPER_ROOT}/super_lio/src/lio/params.cpp
    ${PURE_NAV_SUPER_ROOT}/basic/src/Manifold.cpp)
target_link_libraries(pure_nav_superlio PRIVATE pure_nav_core pure_nav_config)
target_include_directories(pure_nav_superlio PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
target_include_directories(pure_nav_superlio SYSTEM PRIVATE ${PCL_INCLUDE_DIRS}
    ${PURE_NAV_SUPER_ROOT}/basic/include ${PURE_NAV_SUPER_ROOT}/super_lio/include)
target_compile_definitions(pure_nav_superlio PRIVATE ROOT="${PURE_NAV_SUPER_ROOT}/super_lio/")
