add_library(pure_nav_livox_data STATIC ../src/livox_types.cpp ../src/config.cpp)
target_include_directories(pure_nav_livox_data PUBLIC ../include)
target_link_libraries(pure_nav_livox_data PRIVATE pure_nav_config)
target_compile_definitions(pure_nav_livox_data PRIVATE
    PURE_NAV_LIVOX_CONFIG_DIR="${PROJECT_SOURCE_DIR}/config/driver")
