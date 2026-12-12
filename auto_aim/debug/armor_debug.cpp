#include "armor_debug.hpp"
#include "armor_blueprints.hpp"
#include "visualize/detect_debug.hpp"
#include "visualize/shoot_debug.hpp"
#include "visualize/track_debug.hpp"
#include "visualize/pose_debug.hpp"
#include "auto_aim/armor_detector/armor_detector.hpp"
#include "auto_aim/armor_track/armor_track.hpp"
#include "auto_aim/armor_shoot/armor_shoot.hpp"

#include <array>
#include <chrono>
#include <yaml-cpp/yaml.h>

namespace auto_aim
{
unsigned ArmorDebug::enabled_views(const YAML::Node &config)
{
    const auto aim      = config["auto_aim"];
    const auto track    = aim["armor_track"];
    const bool detect   = aim["armor_detector"]["debug"].as<bool>(false);
    const bool tracking = track["armor_track_debug"].as<bool>(track["debug"].as<bool>(false));
    const bool shoot    = aim["armor_shoot"]["debug"].as<bool>(false);
    const bool pose     = tracking && track["armor_pose_debug"].as<bool>(false);

    // 位顺序与 blueprints/generate.py 一致；pose 随 track 开关启用。
    return unsigned(detect) | (unsigned(tracking) << 1) | (unsigned(shoot) << 2) | (unsigned(pose) << 3);
}

void ArmorDebug::configure_layout(unsigned mask, bool realtime)
{
    // HUD 高度按各窗口的文字行数保留；实际排列顺序为 detect、track、pose、shoot。
    std::vector<rm_utils::DisplayView> views;
    if (mask & 1)
        views.push_back({"HikCamera", 128});
    if (mask & 2)
        views.push_back({"HikCamera_track", 320});
    if (mask & 8)
        views.push_back({"HikCamera_track_pose", 512});
    if (mask & 4)
        views.push_back({"HikCamera_shoot", 288});

    auto &display = rm_utils::Display::get_instance();
    if (realtime)
        display.register_layout("armor", views, kArmorBlueprints[mask]);
    else
        display.layout(views, kArmorBlueprints[mask]);
}

void ArmorDebug::unavailable(const cv::Mat &image, unsigned views, const std::string &status, bool include_detect)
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
    const std::array<const char *, 4> names{"HikCamera", "HikCamera_track", "HikCamera_shoot", "HikCamera_track_pose"};

    // 缺姿态时保留本帧检测图；模式停用时可连检测窗口一起清理。
    for (unsigned i = include_detect ? 0 : 1; i < names.size(); ++i)
        if (views & (1u << i))
            display.display_add(names[i], image, {{status, 20, 20, 24, {255, 220, 0, 255}, 1, true}});
}

struct ArmorDebug::Impl
{
    explicit Impl(unsigned views)
        : detect(views & 1), track(views & 2), pose(views & 8), shoot(views & 4)
    {
    }
    DetectDebug detect;
    TrackDebug track;
    PoseDebug pose;
    ShootDebug shoot;
};

ArmorDebug::ArmorDebug(const std::filesystem::path &config, bool realtime)
    : views_(enabled_views(YAML::LoadFile(config.string()))), impl_(std::make_unique<Impl>(views_))
{
    if (realtime) configure_layout(views_, true);
}

ArmorDebug::~ArmorDebug() = default;

rm_utils::Display::Frame ArmorDebug::begin_frame(std::chrono::steady_clock::time_point timestamp) const
{
    return views_ ? rm_utils::Display::get_instance().begin_frame(timestamp) : rm_utils::Display::Frame{};
}

void ArmorDebug::draw(std::chrono::steady_clock::time_point timestamp, const cv::Mat &image,
                       const ArmorDetector &detector, std::optional<Tracking> tracking)
{
    if (!views_) return;
    const auto frame = begin_frame(timestamp);
    const auto observed = detector.observations();
    impl_->detect.draw(image, observed.armors, observed.lights);
    if (!tracking)
    {
        unavailable(image, views_, "Pose unavailable");
        return;
    }
    impl_->track.draw(image, tracking->armors, tracking->tracker);
    impl_->pose.draw(image, tracking->armors, tracking->tracker.armor_pose());
    impl_->shoot.draw(image, tracking->target, tracking->aimed, tracking->shooter.aim_point(),
                       tracking->tracker.armor_pose().Get_R_gimbal2world());
}

void ArmorDebug::mode_unavailable(std::chrono::steady_clock::time_point timestamp, const cv::Mat &image) const
{
    const auto frame = begin_frame(timestamp);
    unavailable(image, views_, "Mode unavailable", true);
}

ArmorDebugBase::ArmorDebugBase(bool enabled, const std::string &window_name)
    : enabled_(enabled), window_name_(window_name)
{
}

double ArmorDebugBase::update_fps()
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

void ArmorDebugBase::show(const cv::Mat &image, std::vector<rm_utils::DisplayText> &texts,
                          const std::vector<rm_utils::DisplayPoint> &points,
                          const std::vector<rm_utils::DisplayLine> &lines) const
{
    for (auto &text : texts)
        text.image_overlay = true;

    rm_utils::Display::get_instance().display_add(window_name_, image, texts, points, lines);
}

} // namespace auto_aim
