#include "vision_worker.hpp"
#include "runtime/command/vision_command.hpp"
#include "runtime/armor_pipeline/armor_pipeline.hpp"
#include "runtime/buff_pipeline/buff_pipeline.hpp"
#include "hardware/serial/pose_pool.hpp"
#include "mas_log.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <memory>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <thread>

extern std::atomic<bool> g_shutdown; // 由应用入口定义；退出通知与运行时限共用此标志。

namespace runtime
{
void vision_worker_func(const hardware::PosePool &poses, VisionCommand &commands, hardware::Camera &camera,
                        const std::filesystem::path &executor_path,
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

    const auto executor    = YAML::LoadFile(executor_path.string());
    const bool enable_buff = executor["enable_buff"].as<bool>();
    const double seconds = executor["runtime"] ? executor["runtime"]["max_runtime_s"].as<double>(0) : 0;
    if (!std::isfinite(seconds) || seconds < 0) throw std::runtime_error("Invalid runtime limit");

    const auto aim_config  = YAML::LoadFile(aim_path.string());
    const bool armor_blue  = parse_blue(aim_config["auto_aim"]["armor_detector"]["detect_color"].as<std::string>("red"),
                                        "armor detect_color");
    bool buff_blue = false;
    if (enable_buff)
    {
        const auto buff_config = YAML::LoadFile(buff_path.string());

        buff_blue = parse_blue(buff_config["auto_buff"]["detect"]["common"]["color"].as<std::string>("red"),
                               "buff detect.common.color");
    }

    ArmorPipeline                 armor_pipeline(aim_path, commands, poses);
    std::unique_ptr<BuffPipeline> buff_pipeline;

    if (enable_buff)
        buff_pipeline = std::make_unique<BuffPipeline>(buff_path, commands, poses);
    else
        rm_utils::Display::get_instance().register_layout("buff", {});

    std::optional<std::uint64_t> epoch; // 已完成管线重置的模式版本；空值保证首轮也初始化。
    const auto started = Clock::now();  // 视觉循环运行时限的起点，不是图像曝光时间。

    MAS_LOG_INFO("Vision processing thread started");
    while (!g_shutdown)
    {
        if (seconds > 0 && std::chrono::duration<double>(Clock::now() - started).count() >= seconds)
        {
            g_shutdown = true;
            break;
        }
        // 姿态由串口任务持续写入；本线程只读取模式快照和姿态池。
        const auto state = commands.state();
        // 判断当前模式
        const bool armor = state.mode <= AUTO_AIM_BLUE;
        // 切换模式
        if (epoch != state.epoch)
        {
            armor_pipeline.reset(state.mode == AUTO_AIM_BLUE || armor_blue);
            // 切换到打符模式时，若未启用打符则撤销指令并提示；否则重置打符管线。
            if (buff_pipeline) buff_pipeline->reset((state.mode & 1) || buff_blue);
            if (!armor && !buff_pipeline)
            {
                MAS_LOG_WARN("Buff mode {} requested but enable_buff = false", int(state.mode));
                armor_pipeline.mode_unavailable(Clock::now());
            }
            // 切换模式时更新显示布局；自瞄与打符的 HUD 视图不同。
            rm_utils::Display::get_instance().select_layout(armor ? "armor" : "buff");
            epoch = state.epoch;
        }

        // 切回自瞄后也收取旧打符请求，再按版本丢弃。
        if (buff_pipeline) buff_pipeline->poll();
        if (!armor && !buff_pipeline) commands.clear(state);

        const auto wait_started = Clock::now();
        const auto wait         = (buff_pipeline && buff_pipeline->busy()) ? 1ms : 2ms;
        auto       camera_frame = camera.read(wait);
        if (g_shutdown) break;
        if (camera_frame.frame.empty())
        {
            // 相机关闭时 read 可能立即返回；补足本轮等待，避免无图期间忙等。
            std::this_thread::sleep_until(wait_started + wait);
            continue;
        }
        // 仅接收当前模式版本且未过期的帧；旧版本或过期帧不影响当前指令。
        FrameContext frame{std::move(camera_frame), state};

        if (!commands.validate_frame(frame)) continue;

        // 切到自瞄模式
        if (armor)
            armor_pipeline.process(std::move(frame));
        // 切到打符模式
        else if (buff_pipeline)
            (void)buff_pipeline->submit(std::move(frame)); // 满槽时丢弃本次新帧，保留已接收的请求。
    }
    MAS_LOG_INFO("Vision processing thread exited: armor={} frames, buff={} frames", armor_pipeline.frames(),
                 buff_pipeline ? buff_pipeline->frames() : 0);
}
} // namespace runtime
