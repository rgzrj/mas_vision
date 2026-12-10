#pragma once

#include "hardware/camera/camera.hpp"

#include <chrono>
#include <filesystem>

#include "hardware/serial/pose_pool.hpp"

namespace runtime
{
class VisionCommand;

/**
 * @brief 唯一实机视觉主环，只读姿态池并调度自瞄与打符管线。
 * @param poses 串口接收任务写入的共享姿态池，须存活至本函数返回。
 * @param commands 串口与视觉共享的模式和指令箱。
 * @param camera 已启动的相机，须存活至本函数返回。
 * @param executor_config 启用能力、运行时限配置。
 * @param aim_config 自瞄业务 YAML 路径。
 * @param buff_config 打符业务 YAML 路径；禁用打符时不读取。
 * @note 持续运行至退出通知或配置时限；初始化及未处理异常交由调用方接收。
 * @note 切到自瞄后仍收取旧打符请求，旧版本结果由管线丢弃。
 */
void vision_worker_func(const hardware::PosePool &poses, VisionCommand &commands, hardware::Camera &camera,
                        const std::filesystem::path &executor_config,
                        const std::filesystem::path &aim_config, const std::filesystem::path &buff_config);
} // namespace runtime
