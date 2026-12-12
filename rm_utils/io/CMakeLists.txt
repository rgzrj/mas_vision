add_library(rm_io STATIC media_reader.cpp media_recorder.cpp recorder_config.cpp paired_recorder.cpp paired_player.cpp frame_metadata.cpp)
vision_target_options(rm_io)
target_include_directories(rm_io PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(rm_io
    PUBLIC vision_options Eigen3::Eigen opencv_core opencv_videoio
    PRIVATE opencv_imgcodecs Threads::Threads buff_utils ${VISION_YAML_TARGET})
