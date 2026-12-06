#pragma once

#include "hardware/camera/camera.hpp"

#include <chrono>
#include <filesystem>

class UserSerial;

namespace runtime
{
class VisionCommand;

/**
 * @brief 唯一实机视觉主环，独占姿态历史并调度自瞄与打符管线。
 * @param serial 姿态样本来源；本函数是姿态队列的唯一消费者。
 * @param commands 串口与视觉共享的模式和指令箱。
 * @param camera 已启动的相机，须存活至本函数返回。
 * @param aim_config 自瞄业务 YAML 路径。
 * @param buff_config 打符业务 YAML 路径，包含运行时限与帧时效配置。
 * @note 持续运行至退出通知或配置时限；初始化及未处理异常交由调用方接收。
 * @note 切到自瞄后仍收取旧打符请求，旧版本结果由管线丢弃。
 */
void vision_worker_func(UserSerial &serial, VisionCommand &commands, hardware::Camera &camera,
                        const std::filesystem::path &aim_config, const std::filesystem::path &buff_config);
} // namespace runtime
