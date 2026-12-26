# 自瞄接入层：产品、工厂与设备后端加载器；算法内核位于上一级
# detector/predictor/gimbal，其源码由本库统一编译（对齐导航 nav_common 装配）。
add_library(pure_nav_auto_aim STATIC
    detector/factory.cpp
    detector/product.cpp
    detector/neural_product.cpp
    tracker/factory.cpp
    tracker/product.cpp
    tracker/vehicle_product.cpp
    tracker/special_product.cpp
    solver/factory.cpp
    solver/product.cpp
    solver/controller_product.cpp
    runtime/autoaim_backend.cpp
    runtime/autoaim_config.cpp
    runtime/parallel_predictors.cpp
    ../detector/color_detector.cpp
    ../detector/armor_network.cpp
    ../detector/tensorrt_engine.cpp
    ../detector/onnxruntime_engine.cpp
    ../detector/openvino_engine.cpp
    ../predictor/constant_velocity.cpp
    ../predictor/vehicle_ekf.cpp
    ../predictor/armor_pose.cpp
    ../predictor/outpost.cpp
    ../predictor/rune_motion.cpp
    ../gimbal/gimbal_solver.cpp
    ../gimbal/ballistics.cpp
    ../gimbal/pid_controller.cpp
    ../gimbal/mpc_controller.cpp)
target_include_directories(pure_nav_auto_aim PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/..)
target_link_libraries(pure_nav_auto_aim PUBLIC pure_nav_core
    PRIVATE pure_nav_config Threads::Threads ${CMAKE_DL_LIBS})
target_compile_definitions(pure_nav_auto_aim PRIVATE
    PURE_NAV_AUTOAIM_ROOT="${CMAKE_CURRENT_SOURCE_DIR}")

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d videoio)
target_include_directories(pure_nav_auto_aim SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pure_nav_auto_aim PRIVATE ${OpenCV_LIBS})
include(${PROJECT_SOURCE_DIR}/src/thirdparty/detector_runtimes.cmake)

if(PURE_NAV_BUILD_TESTS)
    add_executable(test_frame_timeline test/frame_timeline_test.cpp)
    target_link_libraries(test_frame_timeline PRIVATE pure_nav_core)
    add_test(NAME autoaim_frame_timeline COMMAND test_frame_timeline)
    add_executable(test_gimbal_control test/gimbal_control_test.cpp)
    target_include_directories(test_gimbal_control PRIVATE
        ${PROJECT_SOURCE_DIR}/src/test/test_common)
    target_link_libraries(test_gimbal_control PRIVATE pure_nav_auto_aim)
    add_test(NAME autoaim_gimbal_control COMMAND test_gimbal_control)
    add_executable(test_autoaim test/autoaim_test.cpp)
    target_include_directories(test_autoaim PRIVATE
        ${PROJECT_SOURCE_DIR}/src/test/test_common)
    target_link_libraries(test_autoaim PRIVATE pure_nav_auto_aim)
    add_test(NAME autoaim_contracts COMMAND test_autoaim)
    add_executable(test_armor_detector test/armor_detector_test.cpp)
    target_include_directories(test_armor_detector PRIVATE
        ${PROJECT_SOURCE_DIR}/src/test/test_common)
    target_link_libraries(test_armor_detector PRIVATE pure_nav_auto_aim)
    add_test(NAME autoaim_armor_detector COMMAND test_armor_detector)
    add_executable(test_special_targets test/special_targets_test.cpp)
    target_include_directories(test_special_targets PRIVATE ${PROJECT_SOURCE_DIR}/src/test/test_common)
    target_link_libraries(test_special_targets PRIVATE pure_nav_auto_aim)
    add_test(NAME autoaim_special_targets COMMAND test_special_targets)
    add_executable(test_vehicle_ekf test/vehicle_ekf_test.cpp)
    target_include_directories(test_vehicle_ekf PRIVATE
        ${PROJECT_SOURCE_DIR}/src/test/test_common)
    target_link_libraries(test_vehicle_ekf PRIVATE pure_nav_auto_aim)
    add_test(NAME autoaim_vehicle_ekf COMMAND test_vehicle_ekf)
endif()

# 真实模型诊断程序随默认完整构建生成，运行时显式提供 SDK 对应的模型。
add_executable(test_armor_inference test/armor_inference_test.cpp)
target_include_directories(test_armor_inference PRIVATE
    ${PROJECT_SOURCE_DIR}/src/test/test_common)
target_link_libraries(test_armor_inference PRIVATE pure_nav_auto_aim)

# 离线视频检测/预测诊断随默认完整构建生成，不启动设备或解算器。
add_executable(test_autoaim_video test/video_replay.cpp)
target_include_directories(test_autoaim_video SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(test_autoaim_video PRIVATE pure_nav_auto_aim pure_nav_config ${OpenCV_LIBS})
