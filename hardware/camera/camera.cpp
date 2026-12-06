#include "camera.hpp"
#include "hardware/hikcamera/hikcamera.hpp"
#include "hardware/usbcamera/usbcamera.hpp"

#include <yaml-cpp/yaml.h>

namespace hardware
{
std::unique_ptr<Camera> Camera::create(const std::filesystem::path &config_path)
{
    const auto config = YAML::LoadFile(config_path.string());
    if (!config["camera"].IsMap()) throw std::runtime_error("Missing camera settings: " + config_path.string());
    // 历史录制快照尚无 backend 字段，沿用海康，避免破坏旧会话。
    const auto backend = config["camera"]["backend"].as<std::string>("hik");
    if (backend == "hik") return std::make_unique<HikCamera>(config);
    if (backend == "usb") return std::make_unique<UsbCamera>(config);
    throw std::runtime_error("camera.backend must be hik or usb: " + config_path.string());
}
} // namespace hardware
