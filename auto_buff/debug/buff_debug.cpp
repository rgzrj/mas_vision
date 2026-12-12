#include "buff_debug.hpp"
#include "buff_blueprints.hpp"
#include "visualize/detect_debug.hpp"
#include "visualize/shoot_debug.hpp"
#include "visualize/track_debug.hpp"

#include <array>
#include <chrono>
#include <yaml-cpp/yaml.h>

namespace auto_buff
{
unsigned BuffDebug::enabled_views(const YAML::Node &config)
{
    const auto buff   = config["auto_buff"];
    const bool detect = buff["detect"]["common"]["debug"].as<bool>(false);
    const bool track  = buff["track"]["debug"].as<bool>(false);
    const bool shoot  = buff["shoot"]["debug"].as<bool>(false);
    // 位顺序与现有 Rerun 布局一致：detect、track、shoot。
    return unsigned(detect) | (unsigned(track) << 1) | (unsigned(shoot) << 2);
}

void BuffDebug::configure_layout(unsigned mask, bool realtime)
{
    // 三个阶段各自保留原来的窗口名和 HUD 高度。
    std::vector<rm_utils::DisplayView> views;
    if (mask & 1)
        views.push_back({"detect", 128});
    if (mask & 2)
        views.push_back({"track", 320});
    if (mask & 4)
        views.push_back({"shoot", 288});

    auto &display = rm_utils::Display::get_instance();
    if (realtime)
        display.register_layout("buff", views, kBuffBlueprints[mask]);
    else
        display.layout(views, kBuffBlueprints[mask]);
}

struct BuffDebug::Impl
{
    explicit Impl(unsigned views) : detect(views & 1), track(views & 2), shoot(views & 4) {}
    DetectDebug detect;
    TrackDebug track;
    ShootDebug shoot;
};

BuffDebug::BuffDebug(const std::filesystem::path &config, bool realtime)
    : views_(enabled_views(YAML::LoadFile(config.string()))), impl_(std::make_unique<Impl>(views_))
{
    if (realtime) configure_layout(views_, true);
}

BuffDebug::~BuffDebug() = default;

rm_utils::Display::Frame BuffDebug::begin_frame(std::chrono::steady_clock::time_point timestamp) const
{
    return views_ ? rm_utils::Display::get_instance().begin_frame(timestamp) : rm_utils::Display::Frame{};
}

void BuffDebug::draw(std::chrono::steady_clock::time_point timestamp, const cv::Mat &image,
                     const RuneObservation &detection, std::optional<Tracking> tracking)
{
    if (!views_) return;
    const auto frame = begin_frame(timestamp);
    impl_->detect.draw(detection, image);
    if (!tracking)
    {
        unavailable(image, views_, "Pose unavailable");
        return;
    }
    impl_->track.draw(tracking->tracking, image);
    impl_->shoot.draw(tracking->tracking, tracking->aimed, image);
}

void BuffDebug::mode_unavailable(std::chrono::steady_clock::time_point timestamp, const cv::Mat &image) const
{
    const auto frame = begin_frame(timestamp);
    unavailable(image, views_, "Mode unavailable", true);
}

BuffDebugBase::BuffDebugBase(bool enabled, const std::string &window_name)
    : enabled_(enabled), window_name_(window_name)
{
}

double BuffDebugBase::update_fps()
{
    const auto now = std::chrono::steady_clock::now();
    if (fps_start_ == std::chrono::steady_clock::time_point{})
        fps_start_ = now;

    // 每个实例只累计真正进入绘制的帧，满一秒后更新显示值。
    const double seconds = std::chrono::duration<double>(now - fps_start_).count();
    ++fps_frames_;
    if (seconds >= 1)
    {
        fps_        = fps_frames_ / seconds;
        fps_frames_ = 0;
        fps_start_  = now;
    }
    return fps_;
}

void BuffDebugBase::show(const cv::Mat &image, std::vector<rm_utils::DisplayText> &texts,
                         const std::vector<rm_utils::DisplayPoint> &points,
                         const std::vector<rm_utils::DisplayLine> &lines) const
{
    // 各模块只把状态文字标为 image_overlay，点旁标签不能扩大左上角背景范围。
    rm_utils::Display::get_instance().display_add(window_name_, image, texts, points, lines);
}

void BuffDebug::unavailable(const cv::Mat &image, unsigned views, const std::string &status, bool include_detect)
{
    if (include_detect && (views & 1))
        DetectDebug::clear();
    if (views & 2)
        TrackDebug::clear();
    if (views & 4)
        ShootDebug::clear();

    if (image.empty())
        return;

    auto &display = rm_utils::Display::get_instance();
    const std::array<const char *, 3> names{"detect", "track", "shoot"};

    // 缺姿态时保留本帧检测图；模式停用时可连检测窗口一起清理。
    for (unsigned i = include_detect ? 0 : 1; i < names.size(); ++i)
        if (views & (1u << i))
            display.display_add(names[i], image, {{status, 20, 20, 24, {255, 220, 0, 255}, 1, true}});
}

} // namespace auto_buff
