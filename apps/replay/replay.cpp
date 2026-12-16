#include "replay.hpp"
#include "armor_process.hpp"
#include "buff_process.hpp"
#include "rm_utils/config/yaml_field.hpp"
#include "rm_utils/io/paired_player.hpp"
#include "rm_utils/io/media_recorder.hpp"
#include "rm_utils/io/playback_control.hpp"
#include "mas_log.hpp"
#include "rm_utils/display/display.hpp"
#include <yaml-cpp/yaml.h>
#include "auto_aim/debug/armor_debug.hpp"
#include "auto_buff/debug/buff_debug.hpp"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <fstream>
#include <thread>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
extern std::atomic<bool> g_shutdown;
namespace app
{
namespace
{
class TerminalInput
{
public:
    TerminalInput()
    {
        if (!isatty(STDIN_FILENO))
            return;
        if (tcgetattr(STDIN_FILENO, &saved_) != 0)
            throw std::runtime_error("Cannot read terminal settings");
        auto mode = saved_;
        mode.c_lflag &= ~(ICANON | ECHO);
        // poll 后也不能阻塞读取：Ctrl+C 可能在两者之间清空终端输入队列。
        mode.c_cc[VMIN]  = 0;
        mode.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSANOW, &mode) != 0)
            throw std::runtime_error("Cannot enable playback keys");
        enabled_ = true;
    }
    ~TerminalInput()
    {
        if (enabled_)
            tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
    }
    void poll(tool::PlaybackControl &control)
    {
        if (!enabled_)
            return;
        pollfd input{STDIN_FILENO, POLLIN, 0};
        while (::poll(&input, 1, 0) > 0 && (input.revents & POLLIN))
        {
            unsigned char key = 0;
            if (::read(STDIN_FILENO, &key, 1) != 1)
                break;
            control.key(key);
        }
    }

private:
    termios saved_{};
    bool enabled_ = false;
};
} // namespace

std::string normalize_replay_color(std::string color)
{
    std::ranges::transform(color, color.begin(), [](unsigned char c) { return std::tolower(c); });
    if (color != "red" && color != "blue")
        throw std::runtime_error("Replay color must be red or blue");
    return color;
}

int run_replay(const std::filesystem::path &path, bool check_only)
try
{
    const auto config   = YAML::LoadFile(path.string());
    const bool legacy   = bool(config["replay"]);
    const auto settings = legacy ? config["replay"] : config["input"];
    const auto pipeline = config["pipeline"].as<std::string>("buff");
    if (pipeline != "armor" && pipeline != "buff")
        throw std::runtime_error("pipeline must be armor or buff");

    const auto resolve = [&](const std::string &p)
    { return std::filesystem::absolute(path.parent_path() / tool::from_utf8(p)); };

    using rm_utils::yaml_field;
    const auto type   = legacy ? "paired" : yaml_field<std::string>(settings, "type", path, "input").value_or("paired");
    const bool paired = type == "paired";
    if (!paired && type != "media")
        throw std::runtime_error(path.string() + ": input.type must be paired or media");

    // 配对检查只读取输入，跳过播放选项和输出目录。旧格式将这些选项放在 replay 节点。
    double speed = 1.0;
    bool show    = true;
    std::filesystem::path output;
    if (!check_only)
    {
        const auto playback = legacy ? settings : config["playback"];
        const char *section = legacy ? "replay" : "playback";

        speed = yaml_field<double>(playback, "speed", path, section).value_or(speed);
        if (!std::isfinite(speed) || speed < 0)
            throw std::runtime_error(path.string() + ": " + section + ".speed must be finite and nonnegative");
        show = yaml_field<bool>(playback, "display", path, section).value_or(show);

        const auto directory = legacy ? yaml_field<std::string>(settings, "output_dir", path, "replay")
                                      : yaml_field<std::string>(config["output"], "directory", path, "output");
        output               = tool::create_session_directory(resolve(directory.value_or("../output/replay")));
        third_party::MasLog::init(tool::utf8(output / "app.log"));
        MAS_LOG_INFO("Replay config: {}", tool::utf8(path));
    }

    std::unique_ptr<replay::Player> player;
    std::unique_ptr<tool::MediaReader> reader;
    if (paired)
        player = std::make_unique<replay::Player>(resolve(settings[legacy ? "media" : "path"].as<std::string>()),
                                                  resolve(settings["frames_csv"].as<std::string>()));
    else
    {
        const auto media_type = yaml_field<std::string>(settings, "media_type", path, "input").value_or("video");
        reader = std::make_unique<tool::MediaReader>(resolve(settings["path"].as<std::string>()), media_type);
    }

    const auto next = [&](tool::RecordedFrame &frame)
    {
        if (player)
            return player->next(frame);
        tool::Frame media;
        if (!reader->next(media))
            return false;
        frame              = {};
        frame.image        = media.image;
        frame.index        = media.index;
        frame.timestamp_ns = std::int64_t(media.seconds * 1e9);
        return true;
    };
    if (check_only)
    {
        if (!paired)
            throw std::runtime_error("Pair validation requires paired input");
        tool::RecordedFrame frame;
        std::size_t frames = 0;
        while (!g_shutdown && next(frame))
            ++frames;
        MAS_LOG_INFO("Pairing check {}: {} frames", g_shutdown ? "interrupted" : "passed", frames);
        return g_shutdown ? 130 : 0;
    }
    const auto default_dir = paired ? resolve(settings["frames_csv"].as<std::string>()).parent_path()
                                    : path.parent_path();
    std::filesystem::path algorithm_path;
    if (legacy)
        algorithm_path = resolve(settings["buff_yaml"].as<std::string>("auto_buff.yaml"));
    else if (config["algorithm_config"])
        algorithm_path = resolve(config["algorithm_config"].as<std::string>());
    else
        algorithm_path = default_dir / (pipeline == "armor" ? "auto_aim.yaml" : "auto_buff.yaml");
    const auto parameters = YAML::LoadFile(algorithm_path.string());
    const auto algorithm_key = pipeline == "armor" ? "auto_aim" : "auto_buff";
    if (!parameters[algorithm_key].IsMap())
        throw std::runtime_error("Replay pipeline " + pipeline + " requires a " + algorithm_key + " map in " +
                                 tool::utf8(algorithm_path));
    std::unique_ptr<ArmorModules> armor;
    std::unique_ptr<BuffModules> buff;
    cv::setNumThreads(1);
    if (pipeline == "armor")
        armor = std::make_unique<ArmorModules>(algorithm_path);
    else
        buff = std::make_unique<BuffModules>(algorithm_path);
    auto &display = rm_utils::Display::get_instance();
    if (!show && armor)
    {
        armor->debug.disable();
    }
    if (!show && buff)
    {
        buff->debug.disable();
    }
    const auto armor_views = show && armor ? auto_aim::ArmorDebug::enabled_views(parameters) : 0;
    const auto buff_views  = show && buff ? auto_buff::BuffDebug::enabled_views(parameters) : 0;
    if (armor_views || buff_views)
    {
        // 只在字段缺席时回退；每个资源路径以实际选中的配置文件为基准。
        YAML::Node display_settings(YAML::NodeType::Map);
        auto display_path = path;
        if (config["display"])
            display_settings = config["display"];
        else
        {
            const auto executor_path = default_dir / "executor.yaml";
            const auto executor = std::filesystem::exists(executor_path)
                ? YAML::LoadFile(executor_path.string()) : YAML::Node(YAML::NodeType::Map);
            if (executor["display"])
            {
                display_settings = executor["display"];
                display_path = executor_path;
            }
            else if (parameters["display"])
            {
                display_settings = parameters["display"];
                display_path = algorithm_path;
            }
        }
        display.start(rm_utils::DisplayConfig::from_yaml(display_settings, display_path, output));
        if (armor)
            auto_aim::ArmorDebug::configure_layout(armor_views, false);
        else
            auto_buff::BuffDebug::configure_layout(buff_views, false);
    }
    tool::PlaybackControl control;
    TerminalInput keyboard;
    const auto poll = [&]
    {
        keyboard.poll(control);
        if (show)
            display.poll(&control);
    };
    const auto local_color = normalize_replay_color(
        pipeline == "buff" ? parameters["auto_buff"]["detect"]["common"]["color"].as<std::string>("red")
                           : parameters["auto_aim"]["armor_detector"]["detect_color"].as<std::string>("red"));
    int last_mode       = 0;
    std::int64_t frames = 0, tracked = 0, missing_pose = 0, inactive = 0, previous_ns = -1;
    auto previous_start = std::chrono::steady_clock::now();
    const auto reset    = [&]
    {
        if (armor)
            armor->reset();
        else
        {
            buff->reset();
        }
    };
    tool::RecordedFrame frame;
    MAS_LOG_INFO("Replay pipeline: {}; input: {}; output: {}", pipeline, paired ? "paired" : "media", tool::utf8(output));
    MAS_LOG_INFO("Replay keys: space pause/resume, n single step, q quit");
    while (!g_shutdown)
    {
        poll();
        if (control.quit)
            break;
        const bool stepping = control.paused && control.take_step();
        if (control.paused && !stepping)
        {
            previous_start = std::chrono::steady_clock::now();
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        if (!next(frame))
            break;
        if (previous_ns >= 0 && speed > 0 && !stepping)
        {
            const auto due =
                previous_start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                     std::chrono::duration<double>((frame.timestamp_ns - previous_ns) * 1e-9 / speed));
            while (!g_shutdown && !control.quit)
            {
                poll();
                if (control.paused)
                {
                    if (control.take_step())
                        break;
                }
                else if (std::chrono::steady_clock::now() >= due)
                    break;
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        if (g_shutdown || control.quit)
            break;
        previous_start = std::chrono::steady_clock::now();
        previous_ns    = frame.timestamp_ns;
        if (paired && frame.mode != last_mode)
        {
            reset();
            last_mode = frame.mode;
        }
        const auto color = paired ? replay_color(frame.mode, local_color) : local_color;
        const auto exposure =
            std::chrono::steady_clock::time_point(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::nanoseconds(frame.timestamp_ns)));
        const bool active =
            !paired || (armor ? (frame.mode == 0 || frame.mode == 1) : (frame.mode >= 2 && frame.mode <= 5));
        if (!active)
        {
            reset();
            ++inactive;
        }
        if (paired && !frame.pose)
            ++missing_pose;
        if (armor)
        {
            armor->detector.ArmorDetector_Set_Color(color == "blue" ? auto_aim::BLUE : auto_aim::RED);
            ArmorResult result;
            if (active)
                result = process_armor_frame(*armor, frame.image, exposure, frame.pose, paired, false);
            else
                result.status = "mode_inactive";
            tracked += result.target_ready;
            if (!active)
                armor->debug.mode_unavailable(exposure, frame.image);
        }

        else
        {
            BuffFrame input;
            input.image              = frame.image;
            input.exposure_timestamp = exposure;
            input.imu_orientation    = frame.pose;
            input.color              = color;
            input.mode               = !paired ? auto_buff::RuneMode::unknown
                                               : (frame.mode <= 3 ? auto_buff::RuneMode::small : auto_buff::RuneMode::big);
            input.require_pose       = paired;
            auto_buff::TrackResult tracking;
            if (active)
                tracking = process_buff_frame(*buff, input);
            else
                tracking.status = "mode_inactive";
            tracked += tracking.initialized;
            if (!active)
                buff->debug.mode_unavailable(exposure, frame.image);
        }
        ++frames;
    }
    display.shutdown();
    YAML::Node summary;
    summary["frames"]               = frames;
    summary["source_frames"]        = player ? player->frames().size() : reader->frame_count();
    summary["missing_pose_frames"]  = missing_pose;
    summary["mode_inactive_frames"] = inactive;
    summary["tracked_frames"]       = tracked;
    summary["stopped_by_user"]      = bool(g_shutdown || control.quit);
    summary["complete"]             = !g_shutdown && !control.quit;
    std::ofstream result(output / "summary.yaml");
    result << summary;
    result.close();
    if (!result)
        throw std::runtime_error("Cannot finish replay reports");
    MAS_LOG_INFO("Replay finished: {} frames; tracked={}", frames, tracked);
    return 0;
}
catch (...)
{
    rm_utils::Display::get_instance().shutdown();
    throw;
}
} // namespace app
