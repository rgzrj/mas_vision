#include "display.hpp"
#include "mas_log.hpp"
#include "rerun/rerun_display.hpp"
#include "sdl/sdl_display.hpp"
#include "rm_utils/io/playback_control.hpp"

#include <cmath>
#include <format>
#include <mutex>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <unordered_map>

namespace rm_utils
{

std::string processing_fps_text(double fps)
{
    return std::isfinite(fps) && fps >= 0 ? std::format("Process FPS: {:.1f}", fps) : "Process FPS: --";
}

struct Display::Impl
{
    struct Layout
    {
        std::vector<DisplayView> views;
        std::vector<unsigned char> blueprint;
    };

    std::mutex mutex;
    std::unique_ptr<SdlDisplay> sdl;
    std::unique_ptr<RerunDisplay> rerun;

    double frame_time = NAN;
    std::optional<double> last_image_time;
    bool draw            = false;
    bool playback_paused = false;

    // 启动配置和后端生命周期只由主线程管理。
    struct DeferredStart
    {
        YAML::Node settings;
        std::filesystem::path path, output;
    };
    std::optional<DeferredStart> deferred_start;

    // 算法线程可注册布局，读写均需持 mutex。
    std::unordered_map<std::string, Layout> layouts;
    std::string selected_layout;
    bool layout_changed = false;

    bool image_due(double seconds, std::optional<double> last) const
    {
        if ((!sdl && !rerun) || !std::isfinite(seconds))
            return false;

        if ((sdl && playback_paused) || !last || seconds < *last)
            return true;

        const double fps = sdl ? Display::kSdlImageFps : Display::kImageFps;
        return std::floor(seconds * fps) != std::floor(*last * fps);
    }
};

Display::Display() : impl_(std::make_unique<Impl>()) {}
Display::~Display()
{
    shutdown();
}

Display &Display::get_instance()
{
    static Display display;
    return display;
}

void Display::start(const DisplayConfig &config)
{
    {
        std::lock_guard lock(impl_->mutex);
        if (impl_->sdl || impl_->rerun || impl_->deferred_start)
            throw std::runtime_error("Display session already started");
    }

    // 文件系统、窗口及 Viewer 初始化均在锁外完成，失败时不发布半开会话。
    std::unique_ptr<SdlDisplay> sdl;
    std::unique_ptr<RerunDisplay> rerun;
    if (config.backend == DisplayBackend::Sdl)
        sdl = std::make_unique<SdlDisplay>();
    else
    {
        if (config.recording.has_parent_path())
            std::filesystem::create_directories(config.recording.parent_path());
        rerun = std::make_unique<RerunDisplay>(config);
        if (!config.recording.empty())
            MAS_LOG_INFO("Debug recording: {}", config.recording.string());
    }
    MAS_LOG_INFO("Debug display: {}", sdl ? "sdl" : "rerun");

    std::lock_guard lock(impl_->mutex);
    impl_->sdl        = std::move(sdl);
    impl_->rerun      = std::move(rerun);
    impl_->frame_time = NAN;
    impl_->last_image_time.reset();
    impl_->draw            = false;
    impl_->playback_paused = false;
}

void Display::start_when_ready(const std::filesystem::path &config_path, const std::filesystem::path &output)
{
    const auto root = YAML::LoadFile(config_path.string());
    Impl::DeferredStart request{root["display"], config_path, output};
    std::lock_guard lock(impl_->mutex);
    if (impl_->sdl || impl_->rerun || impl_->deferred_start)
        throw std::runtime_error("Display session already started");

    impl_->deferred_start.emplace(std::move(request));
    impl_->layout_changed = true;
}

void Display::shutdown() noexcept
{
    std::lock_guard lock(impl_->mutex);
    auto rerun = std::move(impl_->rerun);
    impl_->sdl.reset();
    impl_->draw       = false;
    impl_->frame_time = NAN;
    impl_->last_image_time.reset();
    impl_->deferred_start.reset();
    impl_->layouts.clear();
    impl_->selected_layout.clear();
    impl_->layout_changed = false;

    if (rerun)
    {
        try
        {
            rerun->flush();
        }
        catch (const std::exception &error)
        {
            MAS_LOG_WARN("Display shutdown: {}", error.what());
        }
    }
}

void Display::update_layout()
{
    Impl::Layout selected;
    std::optional<Impl::DeferredStart> launch;

    {
        std::lock_guard lock(impl_->mutex);
        const auto found = impl_->layouts.find(impl_->selected_layout);
        if (!impl_->layout_changed || found == impl_->layouts.end())
            return;

        selected = found->second;
        if (!selected.views.empty())
            launch = std::exchange(impl_->deferred_start, std::nullopt);

        impl_->layout_changed = false;
    }

    // 启动配置由主线程独占，布局接口自行加锁。
    if (launch)
        start(DisplayConfig::from_yaml(launch->settings, launch->path, launch->output));

    if (impl_->sdl || impl_->rerun)
        layout(selected.views, selected.blueprint);
}

void Display::poll(tool::PlaybackControl *playback, const std::function<void(int)> &on_key)
{
    update_layout();

    // 后端生命周期由主线程独占；SDL 自行同步最新帧，绘制时不占提交锁。
    if (impl_->sdl)
        impl_->sdl->poll(playback, on_key);

    // 暂停单步仍显示当前帧，不受图像采样间隔限制。
    std::lock_guard lock(impl_->mutex);
    impl_->playback_paused = playback && playback->paused;
}

void Display::register_layout(const std::string &name, const std::vector<DisplayView> &views,
                              std::span<const unsigned char> blueprint)
{
    std::lock_guard lock(impl_->mutex);
    impl_->layouts[name] = {views, {blueprint.begin(), blueprint.end()}};
    if (impl_->selected_layout == name)
        impl_->layout_changed = true;
}

void Display::select_layout(const std::string &name)
{
    std::lock_guard lock(impl_->mutex);
    if (impl_->selected_layout != name)
    {
        impl_->selected_layout = name;
        impl_->layout_changed  = true;
    }
}

void Display::layout(const std::vector<DisplayView> &views, std::span<const unsigned char> blueprint)
{
    std::lock_guard lock(impl_->mutex);
    if (impl_->sdl)
        impl_->sdl->layout(views);
    else if (impl_->rerun)
        impl_->rerun->layout(views, blueprint);
}

void Display::set_time(double seconds)
{
    std::lock_guard lock(impl_->mutex);
    if (!std::isfinite(seconds))
    {
        // 拒绝整帧，保留最后一次有效采样时间，避免下一帧绕过采样限制。
        impl_->draw       = false;
        impl_->frame_time = NAN;
        throw std::invalid_argument("Display frame time must be finite");
    }
    if (!impl_->sdl && !impl_->rerun)
        return;

    if (impl_->rerun)
        impl_->rerun->set_time(seconds);

    if (seconds != impl_->frame_time)
    {
        impl_->frame_time = seconds;
        // 图像采样不影响算法时间和数值记录。
        impl_->draw = impl_->image_due(seconds, impl_->last_image_time);
        if (impl_->draw)
            impl_->last_image_time = seconds;
        if (impl_->sdl)
            impl_->sdl->begin_frame();
    }
}

bool Display::image_due(double seconds, std::optional<double> last_image_time) const
{
    std::lock_guard lock(impl_->mutex);
    return impl_->image_due(seconds, last_image_time);
}

bool Display::image_due() const
{
    std::lock_guard lock(impl_->mutex);
    return impl_->draw;
}

bool Display::values_enabled() const
{
    std::lock_guard lock(impl_->mutex);
    return bool(impl_->rerun);
}

void Display::end_frame()
{
    std::lock_guard lock(impl_->mutex);
    if (impl_->sdl)
        impl_->sdl->end_frame();
}

void Display::cancel_frame()
{
    std::lock_guard lock(impl_->mutex);
    if (impl_->sdl)
        impl_->sdl->begin_frame();
}

void Display::display_add(const std::string &name, const cv::Mat &image, const std::vector<DisplayText> &texts,
                          const std::vector<DisplayPoint> &points, const std::vector<DisplayLine> &lines, int width,
                          int)
{
    std::lock_guard lock(impl_->mutex);
    if (!impl_->draw || image.empty() || name.empty())
        return;

    if (impl_->sdl)
        impl_->sdl->add(name, image, texts, points, lines, width);
    else if (impl_->rerun)
        impl_->rerun->add(name, image, texts, points, lines);
}

void Display::scalar(const std::string &path, double value)
{
    std::lock_guard lock(impl_->mutex);
    if (impl_->rerun)
        impl_->rerun->scalar(path, value);
}

void Display::points2d(const std::string &path, const std::vector<cv::Point2d> &points,
                       const std::vector<std::string> &labels)
{
    std::lock_guard lock(impl_->mutex);
    if (!impl_->draw)
        return;

    if (impl_->sdl)
        impl_->sdl->points(path, points, labels);
    else if (impl_->rerun)
        impl_->rerun->points(path, points, labels);
}

void Display::point3d(const std::string &path, double x, double y, double z)
{
    std::lock_guard lock(impl_->mutex);
    if (impl_->rerun)
        impl_->rerun->point3d(path, x, y, z);
}

} // namespace rm_utils
