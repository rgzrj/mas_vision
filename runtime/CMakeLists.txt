# 实机运行调度；硬件驱动不依赖此目标。
add_library(vision_runtime STATIC
    serial_worker/serial_worker.cpp
    vision_worker/vision_worker.cpp
    armor_pipeline/armor_pipeline.cpp
    buff_pipeline/buff_pipeline.cpp)
vision_target_options(vision_runtime)
target_link_libraries(vision_runtime PUBLIC buff_hardware auto_buff auto_aim PRIVATE ${VISION_YAML_TARGET})
