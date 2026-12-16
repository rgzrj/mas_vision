#include "record.hpp"
#include "session.hpp"
#include "rm_utils/io/paired_recorder.hpp"
#include "rm_utils/config/yaml_field.hpp"
#include "hardware/camera/camera.hpp"
#include "hardware/serial/user_serial.hpp"
#include "mas_log.hpp"
#include "rm_utils/display/display.hpp"
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <thread>
#include <cmath>
extern std::atomic<bool> g_shutdown;
namespace app
{
int run_record(const std::filesystem::path &path)
try
{
    const auto config        = YAML::LoadFile(path.string());
    const auto settings      = config["recording"];
    const auto executor_path = path.parent_path() / "executor.yaml";
    const auto executor      = YAML::LoadFile(executor_path.string());
    const bool enable_buff   = executor["enable_buff"].as<bool>();

    const auto pipeline = rm_utils::yaml_field<std::string>(settings, "pipeline", path, "recording").value_or("buff");
    if (pipeline != "buff" && pipeline != "armor")
        throw std::runtime_error(path.string() + ": recording.pipeline must be armor or buff");

    const auto duration =
        rm_utils::yaml_field<double>(config["runtime"], "max_runtime_s", path, "runtime").value_or(0.0);
    if (!std::isfinite(duration) || duration < 0)
        throw std::runtime_error(path.string() + ": runtime.max_runtime_s must be finite and nonnegative");
    const bool show = rm_utils::yaml_field<bool>(config["display"], "enabled", path, "display").value_or(true);

    const auto options = record::RecorderConfig::from_yaml(settings, path);
    record::PairedRecorder recorder(options);
    third_party::MasLog::init(tool::utf8(recorder.directory() / "app.log"));
    save_session_configs(path.parent_path(), recorder.directory(), enable_buff || pipeline == "buff");

    YAML::Node manifest;
    manifest["pipeline"]            = pipeline;
    manifest["input"]["type"]       = "paired";
    manifest["input"]["path"]       = options.storage == record::Storage::Video ? "raw.avi" : "images";
    manifest["input"]["frames_csv"] = "frames.csv";
    manifest["output"]["directory"] =
        tool::utf8(std::filesystem::relative(path.parent_path() / "../output/replay", recorder.directory()));
    manifest["playback"]["speed"] = 1.0;

    std::ofstream file(recorder.directory() / "replay.yaml");
    file << manifest;
    file.close();
    if (!file)
        throw std::runtime_error("Cannot save replay manifest");

    UserSerial serial(tool::utf8(path.parent_path() / "serial_config.yaml"));
    hardware::PosePool poses(serial.dataTimeout());
    auto camera = hardware::Camera::create(tool::utf8(path.parent_path() / "hikcamera.yaml"));
    if (!camera->open())
        MAS_LOG_WARN("Waiting for camera reconnect");
    auto &display = rm_utils::Display::get_instance();
    if (show)
        display.start(rm_utils::DisplayConfig::from_yaml(executor["display"], executor_path, recorder.directory()));

    // 独立采集只启动接收任务，不周期发送视觉控制包，不链接实机线程。
    std::jthread receiver(
        [&]
        {
            while (!g_shutdown)
            {
                serial.receiveSerial(poses);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
    struct Stop
    {
        ~Stop()
        {
            g_shutdown = true;
        }
    } stop;
    const auto started = std::chrono::steady_clock::now();
    MAS_LOG_INFO("Recording: {}", tool::utf8(recorder.directory()));
    while (!g_shutdown)
    {
        recorder.check();
        if (duration > 0 &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() >= duration)
            break;
        auto captured = camera->read(std::chrono::milliseconds(100));
        if (show) rm_utils::Display::get_instance().poll();
        if (captured.frame.empty()) continue;
        tool::RecordedFrame frame;
        frame.image = captured.frame;
        frame.timestamp_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(captured.timestamp.time_since_epoch()).count();
        frame.t_recv_ns =
            std::chrono::duration_cast<std::chrono::nanoseconds>(captured.t_recv.time_since_epoch()).count();
        frame.mode = serial.getVisionState().mode;
        frame.pose = poses.at(captured.timestamp, hardware::PosePool::kPoseWait);
        recorder.push(frame);
        if (show)
        {
            auto &display = rm_utils::Display::get_instance();
            {
                const auto display_frame = display.begin_frame(frame.timestamp_ns * 1e-9);
                display.display_add("record", captured.frame);
            }
            display.poll();
        }
    }
    g_shutdown = true;
    receiver.join();
    camera->close();
    display.shutdown();
    recorder.close();
    serial.closeSerial();
    MAS_LOG_INFO("Session saved: {}", tool::utf8(recorder.directory() / "replay.yaml"));
    return 0;
}
catch (...)
{
    rm_utils::Display::get_instance().shutdown();
    throw;
}
} // namespace app
