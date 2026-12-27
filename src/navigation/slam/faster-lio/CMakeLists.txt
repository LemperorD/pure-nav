add_library(pure_nav_fasterlio OBJECT native/product.cpp native/filter.cpp native/parameters.cpp)
target_link_libraries(pure_nav_fasterlio PRIVATE
    pure_nav_core pure_nav_config pure_nav_ikfom)
target_include_directories(pure_nav_fasterlio PRIVATE ${PURE_NAV_NAV_COMMON_ROOT})
target_include_directories(pure_nav_fasterlio SYSTEM PRIVATE ${PCL_INCLUDE_DIRS} ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(pure_nav_fasterlio PRIVATE -Wno-unused-parameter -Wno-sign-compare)
set_source_files_properties(native/filter.cpp
    PROPERTIES COMPILE_OPTIONS "-O1;-g0")
