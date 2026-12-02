find_package(Threads REQUIRED)
get_filename_component(PURE_NAV_DECISION_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../decision" ABSOLUTE)
add_library(pure_nav_decision STATIC
    ${PURE_NAV_DECISION_ROOT}/src/core/decision.cpp
    ${PURE_NAV_DECISION_ROOT}/src/core/context_environment_context.cpp)
target_include_directories(pure_nav_decision PUBLIC ${PURE_NAV_DECISION_ROOT}/include)
target_link_libraries(pure_nav_decision PUBLIC Threads::Threads)
