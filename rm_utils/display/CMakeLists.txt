# 自有显示适配集中于此；各算法调试子类使用同一显示目标。
add_library(rm_display STATIC
    display.cpp
    display_config.cpp
    sdl/sdl_display.cpp
    rerun/rerun_display.cpp)
vision_target_options(rm_display)
target_link_libraries(rm_display
    PUBLIC vision_options opencv_core
    PRIVATE opencv_imgproc opencv_imgcodecs buff_utils ${VISION_YAML_TARGET} SDL2::SDL2 rerun_sdk)
target_include_directories(rm_display PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" ${OpenCV_INCLUDE_DIRS})
