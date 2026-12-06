#include "vision_worker.hpp"
#include "runtime/command/vision_command.hpp"
#include "runtime/armor_pipeline/armor_pipeline.hpp"
#include "runtime/buff_pipeline/buff_pipeline.hpp"
#include "hardware/serial/user_serial.hpp"
#include "mas_log.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <thread>

extern std::atomic<bool> g_shutdown; // 由应用入口定义；退出通知与运行时限共用此标志。

namespace runtime
{
void vision_worker_func(UserSerial &serial, VisionCommand &commands, hardware::Camera &camera,
                        const std::filesystem::path &aim_path, const std::filesystem::path &buff_path)
{
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;

    const auto parse_blue = [](std::string color, const char *field)
    {
        std::ranges::transform(color, color.begin(), [](unsigned char c) { return std::tolower(c); });
        if (color != "red" && color != "blue") throw std::runtime_error(std::string(field) + " must be red or blue");
        return color == "blue";
    };
    const auto aim_config  = YAML::LoadFile(aim_path.string());
    const auto buff_config = YAML::LoadFile(buff_path.string());
    const bool armor_blue  = parse_blue(aim_config["auto_aim"]["armor_detector"]["detect_color"].as<std::string>("red"),
                                        "armor detect_color");
    const bool buff_blue   = parse_blue(buff_config["auto_buff"]["detect"]["common"]["color"].as<std::string>("red"),
                                        "buff detect.common.color");
    const double age       = buff_config["runtime"]["max_frame_age_ms"].as<double>(100);
    const double seconds   = buff_config["runtime"]["max_runtime_s"].as<double>(0);
    if (!std::isfinite(age) || age < 1 || age > 1000 || !std::isfinite(seconds) || seconds < 0)
        throw std::runtime_error("Invalid vision frame source or runtime settings");
    const auto max_age = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::milli>(age));

    hardware::PoseHistory        poses; // 视觉线程独占；串口线程只生产样本，不共享历史对象。
    ArmorPipeline                armor_pipeline(aim_path, commands, max_age);
    BuffPipeline                 buff_pipeline(buff_path, commands, max_age);
    std::optional<std::uint64_t> epoch; // 已完成管线重置的模式版本；空值保证首轮也初始化。
    const auto                   started = Clock::now(); // 视觉循环运行时限的起点，不是图像曝光时间。

    MAS_LOG_INFO("Vision processing thread started");
    while (!g_shutdown)
    {
        if (seconds > 0 && std::chrono::duration<double>(Clock::now() - started).count() >= seconds)
        {
            g_shutdown = true;
            break;
        }
        // 先排空姿态队列；等待图像或姿态后点期间也持续维护历史与重连边界。
        serial.pollPose(poses);
        const auto state = commands.state();
        const bool armor = state.mode <= AUTO_AIM_BLUE;
        if (epoch != state.epoch)
        {
            armor_pipeline.reset(state.mode == AUTO_AIM_BLUE || armor_blue);
            buff_pipeline.reset();
            rm_utils::Display::getInstance().select_layout(armor ? "armor" : "buff");
            epoch = state.epoch;
        }

        // 切到自瞄后仍收取旧打符请求；旧结果在执行单元内按版本丢弃。
        buff_pipeline.poll(serial, poses);
        armor_pipeline.poll(serial, poses);

        const auto wait_started = Clock::now();
        const auto wait         = armor_pipeline.busy() || buff_pipeline.busy() ? 1ms : 2ms;
        auto       camera_frame = camera.read(wait);
        if (g_shutdown) break;
        if (camera_frame.frame.empty())
        {
            // 相机关闭时 read 可能立即返回；补足本轮等待，避免无图期间忙等。
            std::this_thread::sleep_until(wait_started + wait);
            continue;
        }
        FrameContext frame{std::move(camera_frame), state};
        if (!frame.valid(commands, max_age)) continue;

        if (armor)
            armor_pipeline.submit(std::move(frame.camera), state);
        else
            buff_pipeline.submit(std::move(frame.camera), state, (state.mode & 1) || buff_blue);
    }
    MAS_LOG_INFO("Vision processing thread exited: armor={} frames, buff={} frames", armor_pipeline.frames(),
                 buff_pipeline.frames());
}
} // namespace runtime
