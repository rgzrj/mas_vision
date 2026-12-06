#include "usbcamera.hpp"
#include "mas_log.hpp"

#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cctype>
#include <cmath>

namespace hardware
{
UsbCamera::UsbCamera(const YAML::Node &config)
{
    const auto settings = config["usbcamera"];
    if (!settings.IsMap()) throw std::runtime_error("Missing usbcamera settings");
    device_path_                     = settings["device_path"].as<std::string>("/dev/video0");
    width_                           = settings["width"].as<int>(640);
    height_                          = settings["height"].as<int>(480);
    fps_                             = settings["fps"].as<int>(60);
    auto_exposure_                   = settings["auto_exposure"].as<int>(1);
    exposure_                        = settings["exposure"].as<int>(1);
    gain_                            = settings["gain"].as<int>(100);
    auto_wb_                         = settings["auto_wb"].as<int>(0);
    const double exposure_time_us    = settings["exposure_time_us"].as<double>(0);
    const double transfer_latency_ms = settings["transfer_latency_ms"].as<double>(0);
    if (device_path_.empty() || width_ <= 0 || height_ <= 0 || fps_ <= 0 || !std::isfinite(exposure_time_us) ||
        exposure_time_us < 0 || !std::isfinite(transfer_latency_ms) || transfer_latency_ms < 0)
        throw std::runtime_error("Invalid USB resolution, frame rate or timing");
    const auto offset = std::chrono::duration<double>(exposure_time_us * .5e-6 + transfer_latency_ms * 1e-3);
    if (!std::isfinite(offset.count()) || offset > std::chrono::steady_clock::duration::max() / 2)
        throw std::runtime_error("USB timestamp compensation exceeds the clock range");
    timestamp_offset_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(offset);
}

UsbCamera::~UsbCamera()
{
    close();
}

bool UsbCamera::connect()
{
    auto &cap = streams_.front();
    try
    {
        const bool index =
            std::all_of(device_path_.begin(), device_path_.end(), [](unsigned char c) { return std::isdigit(c); });
        const bool opened =
            index ? cap.open(std::stoi(device_path_), cv::CAP_V4L2) : cap.open(device_path_, cv::CAP_V4L2);
        if (!opened) return false;
        cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
        bool applied = cap.set(cv::CAP_PROP_FRAME_WIDTH, width_);
        applied      = cap.set(cv::CAP_PROP_FRAME_HEIGHT, height_) && applied;
        applied      = cap.set(cv::CAP_PROP_FPS, fps_) && applied;
        applied      = cap.set(cv::CAP_PROP_AUTO_EXPOSURE, auto_exposure_) && applied;
        applied      = cap.set(cv::CAP_PROP_EXPOSURE, exposure_) && applied;
        applied      = cap.set(cv::CAP_PROP_GAIN, gain_) && applied;
        applied      = cap.set(cv::CAP_PROP_AUTO_WB, auto_wb_) && applied;
        if (!applied) MAS_LOG_WARN("Some USB controls were rejected; verify actual camera settings");
        connected_ = true;
        MAS_LOG_INFO("USB camera connected: {}", device_path_);
        return true;
    }
    catch (const std::exception &error)
    {
        MAS_LOG_ERROR("USB camera open failed ({}): {}", device_path_, error.what());
        cap.release();
        return false;
    }
}

bool UsbCamera::open()
{
    if (worker_.joinable()) return connected();
    frames_.reset();
    connect();
    try
    {
        worker_ = std::jthread([this](std::stop_token stop) { capture(stop); });
    }
    catch (...)
    {
        connected_ = false;
        streams_.front().release();
        frames_.close();
        throw;
    }
    return connected();
}

void UsbCamera::close()
{
    frames_.close();
    worker_.request_stop();
    connected_ = false;
    if (worker_.joinable()) worker_.join();
    streams_.front().release();
    connected_ = false;
}

void UsbCamera::capture(std::stop_token stop)
{
    using Clock = std::chrono::steady_clock;
    using namespace std::chrono_literals;
    std::vector<int> ready;
    auto             last_frame = Clock::now();
    while (!stop.stop_requested())
    {
        if (!connected())
        {
            // 退避可响应停止；SDK 句柄只由本线程操作，关闭侧先 join 再释放。
            for (int i = 0; i < 100 && !stop.stop_requested(); ++i)
                std::this_thread::sleep_for(10ms);
            if (stop.stop_requested()) break;
            if (!connect()) continue;
            last_frame = Clock::now();
        }
        try
        {
            // waitAny 已 grab，随后仅 retrieve，避免 read 再次执行阻塞抓帧。
            // 首次流启动及 ioctl 仍受 OpenCV/V4L2 自身超时约束，须在目标设备验收退出时延。
            if (cv::VideoCapture::waitAny(streams_, ready, 50'000'000))
            {
                cv::Mat image;
                // 固定 V4L2 后端将像素 copyTo 输出；每轮新建 Mat，发布后不再复用其存储。
                if (!streams_.front().retrieve(image) || image.empty())
                    throw std::runtime_error("USB retrieve returned an empty frame");
                const auto received = Clock::now();
                frames_.publish({std::move(image), received - timestamp_offset_, received});
                last_frame = received;
            }
            else if (Clock::now() - last_frame >= 1s)
                throw std::runtime_error("USB camera produced no frames for one second");
        }
        catch (const std::exception &error)
        {
            MAS_LOG_WARN("USB camera disconnected ({}): {}", device_path_, error.what());
            connected_ = false;
            streams_.front().release();
        }
    }
    connected_ = false;
    frames_.close();
}
} // namespace hardware
