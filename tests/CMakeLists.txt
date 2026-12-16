# 标准回归共享编译设置和注册规则。特殊启动参数、Python 验证保留原生 CTest 入口。
function(vision_add_test name)
    cmake_parse_arguments(PARSE_ARGV 1 TEST "WITH_SOURCE_DIR" "" "SOURCES;LIBRARIES;LABELS")
    if(TEST_UNPARSED_ARGUMENTS OR TEST_KEYWORDS_MISSING_VALUES OR NOT TEST_SOURCES OR NOT TEST_LABELS)
        message(FATAL_ERROR "Invalid test declaration: ${name}")
    endif()

    add_executable(${name} ${TEST_SOURCES})
    vision_target_options(${name})
    if(TEST_WITH_SOURCE_DIR)
        target_compile_definitions(${name} PRIVATE VISION_SOURCE_DIR="${VISION_SOURCE_DIR}")
    endif()
    target_link_libraries(${name} PRIVATE ${TEST_LIBRARIES})
    add_test(NAME ${name} COMMAND ${name})
    set_tests_properties(${name} PROPERTIES LABELS "${TEST_LABELS}" TIMEOUT 60)
endfunction()

# OpenVINO GPU 轻量测速所需的执行回归。
if(YOLO_RUNTIME STREQUAL "OPENVINO")
    vision_add_test(live_profile_test
        SOURCES auto_buff/live_profile_test.cpp
        LIBRARIES vision_options openvino::runtime ${OpenCV_LIBS}
        LABELS integration regression)
    target_include_directories(live_profile_test PRIVATE ${OpenCV_INCLUDE_DIRS})

    vision_add_test(yolo_execution_test
        SOURCES auto_buff/yolo_execution_test.cpp
        LIBRARIES auto_buff openvino::runtime
        LABELS integration regression)
endif()

if(VISION_GPU_PROFILE_ONLY)
    return()
endif()

# auto_aim 模块回归。
vision_add_test(armor_shoot_test
    SOURCES auto_aim/armor_shoot_test.cpp
    LIBRARIES auto_aim
    LABELS unit regression)

vision_add_test(armor_replay_test WITH_SOURCE_DIR
    SOURCES auto_aim/armor_replay_test.cpp
    LIBRARIES vision_replay ${VISION_YAML_TARGET}
    LABELS integration regression)

vision_add_test(armor_visual_test WITH_SOURCE_DIR
    SOURCES auto_aim/armor_visual_test.cpp
    LIBRARIES auto_aim auto_buff ${VISION_YAML_TARGET}
    LABELS integration regression)

vision_add_test(armor_detector_test WITH_SOURCE_DIR
    SOURCES auto_aim/armor_detector_test.cpp
    LIBRARIES auto_aim ${VISION_YAML_TARGET}
    LABELS integration regression)

vision_add_test(armor_pose_test WITH_SOURCE_DIR
    SOURCES auto_aim/armor_pose_test.cpp
    LIBRARIES auto_aim ${VISION_YAML_TARGET}
    LABELS unit regression)

vision_add_test(armor_plotter_test WITH_SOURCE_DIR
    SOURCES auto_aim/armor_plotter_test.cpp
    LIBRARIES auto_aim ${VISION_YAML_TARGET}
    LABELS integration regression)
set_tests_properties(armor_plotter_test PROPERTIES RUN_SERIAL TRUE SKIP_RETURN_CODE 77)

# auto_buff 模块回归。
vision_add_test(inference_wait_test
    SOURCES auto_buff/inference_wait_test.cpp
        ${VISION_SOURCE_DIR}/auto_buff/buff_detect/yolo/inference/inference.cpp
    LIBRARIES buff_utils Eigen3::Eigen opencv_imgproc ${VISION_YAML_TARGET}
    LABELS unit regression)

add_executable(buff_detect_test auto_buff/detect_test.cpp auto_buff/traditional_check.cpp auto_buff/yolo_check.cpp)
vision_target_options(buff_detect_test)
target_compile_definitions(buff_detect_test PRIVATE VISION_SOURCE_DIR="${VISION_SOURCE_DIR}")
target_link_libraries(buff_detect_test PRIVATE auto_buff rm_io ${VISION_YAML_TARGET})
if(YOLO_RUNTIME STREQUAL "TENSORRT")
    add_test(NAME buff_detect_test COMMAND buff_detect_test --self-test geometry)
else()
    add_test(NAME buff_detect_test COMMAND buff_detect_test)
endif()
set_tests_properties(buff_detect_test PROPERTIES LABELS "integration;regression" TIMEOUT 60)

vision_add_test(buff_camera_test
    SOURCES auto_buff/camera_test.cpp
    LIBRARIES auto_buff ${VISION_YAML_TARGET}
    LABELS unit regression)

vision_add_test(buff_pose_test
    SOURCES auto_buff/pose_test.cpp
    LIBRARIES auto_buff ${VISION_YAML_TARGET}
    LABELS integration regression)

vision_add_test(buff_track_test
    SOURCES auto_buff/track_test.cpp
    LIBRARIES auto_buff ${VISION_YAML_TARGET}
    LABELS integration regression)

vision_add_test(buff_predict_test
    SOURCES auto_buff/predict_test.cpp
    LIBRARIES auto_buff ${VISION_YAML_TARGET}
    LABELS unit regression)

vision_add_test(buff_shoot_test
    SOURCES auto_buff/shoot_test.cpp
    LIBRARIES auto_buff
    LABELS unit regression)

vision_add_test(buff_debug_test
    SOURCES auto_buff/buff_debug_test.cpp
    LIBRARIES auto_buff rm_io ${VISION_YAML_TARGET}
    LABELS integration regression display)

# rm_utils 模块回归。
vision_add_test(display_config_test
    SOURCES rm_utils/display/display_config_test.cpp
    LIBRARIES rm_display ${VISION_YAML_TARGET}
    LABELS unit regression)

vision_add_test(display_test
    SOURCES rm_utils/display/display_test.cpp
    LIBRARIES auto_buff rm_io ${VISION_YAML_TARGET}
    LABELS integration regression display)

vision_add_test(sdl_display_test
    SOURCES rm_utils/display/sdl_display_test.cpp
    LIBRARIES rm_display rm_io SDL2::SDL2
    LABELS integration regression display)

vision_add_test(sdl_input_test
    SOURCES rm_utils/display/sdl_input_test.cpp
    LIBRARIES rm_display SDL2::SDL2
    LABELS integration regression display)

vision_add_test(display_lifecycle_test
    SOURCES rm_utils/display/display_lifecycle_test.cpp
    LIBRARIES rm_display SDL2::SDL2
    LABELS integration regression display)

add_executable(rerun_scalar_test rm_utils/display/rerun_scalar_test.cpp)
vision_target_options(rerun_scalar_test)
target_link_libraries(rerun_scalar_test PRIVATE rm_display)
# 读回 RRD 并校验事件；只有所需 Python SDK 可用时登记。
find_package(Python3 QUIET COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    # 查找规则使用临时包夹具，不依赖本机安装或加载 OpenVINO。
    add_test(NAME openvino_discovery_test
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/cmake/test_openvino_discovery.py"
                --cmake "${CMAKE_COMMAND}")
    set_tests_properties(openvino_discovery_test PROPERTIES LABELS "integration;regression" TIMEOUT 60)
    execute_process(COMMAND "${Python3_EXECUTABLE}" -c "from rerun.chunk import RrdReader"
        RESULT_VARIABLE rerun_reader_status OUTPUT_QUIET ERROR_QUIET)
    if(rerun_reader_status EQUAL 0)
        add_test(NAME rerun_scalar_readback
            COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/rm_utils/display/check_rerun_scalars.py"
                    $<TARGET_FILE:rerun_scalar_test>)
        set_tests_properties(rerun_scalar_readback PROPERTIES LABELS "integration;regression;display" TIMEOUT 60)
    else()
        message(STATUS "Rerun read-back check requires Python rerun-sdk with RrdReader")
    endif()
endif()

vision_add_test(recorder_config_test
    SOURCES rm_utils/io/recorder_config_test.cpp
    LIBRARIES rm_io ${VISION_YAML_TARGET}
    LABELS unit regression)

vision_add_test(frame_metadata_test
    SOURCES rm_utils/io/frame_metadata_test.cpp
    LIBRARIES rm_io
    LABELS unit regression)

vision_add_test(media_recorder_test
    SOURCES rm_utils/io/media_recorder_test.cpp
    LIBRARIES rm_io
    LABELS unit regression)

vision_add_test(plotter_test
    SOURCES rm_utils/plotter_test.cpp
    LIBRARIES rm_plotter vision_options
    LABELS integration regression)

# hardware 模块回归。
vision_add_test(serial_protocol_test
    SOURCES hardware/serial_protocol_test.cpp
    LIBRARIES hardware_common vision_options Eigen3::Eigen
    LABELS unit regression)

vision_add_test(vision_routing_test
    SOURCES runtime/vision_routing_test.cpp
    LIBRARIES hardware_common Eigen3::Eigen Threads::Threads
    LABELS unit regression)

vision_add_test(serial_state_test
    SOURCES hardware/serial_state_test.cpp ${VISION_SOURCE_DIR}/hardware/serial/user_serial.cpp
    LIBRARIES hardware_common buff_utils Eigen3::Eigen ${VISION_YAML_TARGET} Threads::Threads
    LABELS integration regression)
target_include_directories(serial_state_test BEFORE PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/common/mock_serial)

# runtime 模块回归。
vision_add_test(vision_runtime_test WITH_SOURCE_DIR
    SOURCES runtime/vision_runtime_test.cpp
        ${VISION_SOURCE_DIR}/runtime/vision_worker/vision_worker.cpp
        ${VISION_SOURCE_DIR}/runtime/armor_pipeline/armor_pipeline.cpp
        ${VISION_SOURCE_DIR}/runtime/buff_pipeline/buff_pipeline.cpp
        ${VISION_SOURCE_DIR}/hardware/serial/user_serial.cpp
    LIBRARIES hardware_common auto_aim auto_buff ${VISION_YAML_TARGET} Threads::Threads
    LABELS integration regression)
target_include_directories(vision_runtime_test BEFORE PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/common/mock_serial)
set_tests_properties(vision_runtime_test PROPERTIES TIMEOUT 20)

vision_add_test(camera_factory_test
    SOURCES hardware/camera_factory_test.cpp
    LIBRARIES camera
    LABELS integration regression)

vision_add_test(latest_frame_slot_test
    SOURCES hardware/latest_frame_slot_test.cpp
    LIBRARIES hardware_common Threads::Threads
    LABELS unit regression)

vision_add_test(pose_pool_test
    SOURCES hardware/pose_pool_test.cpp
    LIBRARIES hardware_common Eigen3::Eigen Threads::Threads
    LABELS unit regression)

# apps 模块回归。
vision_add_test(replay_test
    SOURCES apps/replay_test.cpp
    LIBRARIES vision_replay vision_session ${VISION_YAML_TARGET}
    LABELS integration regression)

vision_add_test(playback_control_test
    SOURCES apps/playback_control_test.cpp
    LIBRARIES vision_options
    LABELS unit regression)

# third_party 模块回归。
vision_add_test(mas_log_test
    SOURCES third_party/mas_log_test.cpp
    LIBRARIES buff_utils
    LABELS integration regression)

# 根据推理 SDK 构建对应的执行检查。
if(YOLO_RUNTIME STREQUAL "OPENVINO")
    vision_add_test(opencv_threads_test WITH_SOURCE_DIR
        SOURCES runtime/opencv_threads_test.cpp
        LIBRARIES auto_aim auto_buff ${VISION_YAML_TARGET}
        LABELS integration regression)
else()
    vision_add_test(tensorrt_execution_test
        SOURCES auto_buff/tensorrt_execution_test.cpp
        LIBRARIES auto_buff
        LABELS integration regression hardware)
    set_tests_properties(tensorrt_execution_test PROPERTIES SKIP_RETURN_CODE 77)
endif()
