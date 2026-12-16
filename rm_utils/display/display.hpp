#pragma once

#include "display_config.hpp"

#include <opencv2/core.hpp>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace tool
{
struct PlaybackControl;
}

namespace rm_utils
{

// 三个模块共用算法线程统计的处理吞吐；不使用显示采样率或单模块耗时倒数。
std::string processing_fps_text(double fps);

struct DisplayColor
{
    std::uint8_t r = 255, g = 255, b = 255, a = 255;
};

// 图元使用原图像素坐标，颜色顺序为 RGBA。
struct DisplayText
{
    std::string content;
    int x = 0, y = 0, size = 24;
    DisplayColor color{};
    int thickness      = 1;
    bool image_overlay = false; // true 随图像缩放；false 交给后端布局。
};

struct DisplayPoint
{
    int x = 0, y = 0;
    DisplayColor color{};
    int size = 2;
};

struct DisplayLine
{
    int x1 = 0, y1 = 0, x2 = 0, y2 = 0, thickness = 2;
    DisplayColor color{};
};

// 布局由业务方描述；显示底座不识别 detect/track/shoot 等具体模块。
struct DisplayView
{
    std::string name;
    int hud_height = 0; // Rerun状态区的像素高度；0按实际文字范围分配。SDL忽略此项。
};

/**
 * @brief SDL/Rerun 公共显示入口，业务模块通过 debug 开关控制提交。
 * @note 主线程管理会话和轮询事件。提交线程用 begin_frame() 限定一帧的写入范围。
 */
class Display
{
public:
    static constexpr double kImageFps    = 60; // Rerun 图像提交上限。
    static constexpr double kSdlImageFps = 30; // SDL 图像提交上限。

    // 正常析构时发布 SDL 暂存帧，异常展开时丢弃。已提交给 Rerun 的数据无法撤回。
    class Frame
    {
    public:
        Frame() = default;
        Frame(Frame &&other) noexcept
            : display_(std::exchange(other.display_, nullptr)), lock_(std::move(other.lock_)),
              uncaught_(other.uncaught_)
        {
        }
        Frame &operator=(Frame &&)      = delete;
        Frame(const Frame &)            = delete;
        Frame &operator=(const Frame &) = delete;

        ~Frame() noexcept
        {
            if (!display_)
                return;
            try
            {
                if (std::uncaught_exceptions() == uncaught_)
                    display_->end_frame();
                else
                    display_->cancel_frame();
            }
            catch (...)
            {
            }
        }

    private:
        friend class Display;
        Frame(Display &display, double seconds)
            : display_(&display), lock_(display.frame_mutex_), uncaught_(std::uncaught_exceptions())
        {
            display_->set_time(seconds);
        }

        Display *display_ = nullptr;
        std::unique_lock<std::mutex> lock_;
        int uncaught_ = 0;
    };

    static Display &get_instance();
    Display(const Display &)            = delete;
    Display &operator=(const Display &) = delete;
    ~Display();

    /**
     * @brief 在主线程立即创建显示会话，初始化失败时将异常传给调用方。
     * @param config 已解析的显示参数，仅在调用期间读取。
     * @throws std::runtime_error 已有活动会话或正在等待布局，须先调用 shutdown()。
     */
    void start(const DisplayConfig &config);

    /**
     * @brief 立即读取配置文件，等 poll() 首次发现选中的布局含有视图时再启动后端。
     * @param config_path 包含 display 节点的 YAML 文件。等待期间不会重新读取文件。
     * @param output 未指定录制路径时供 Rerun 使用的输出目录。
     * @note 文件读取、YAML 语法或重复启动错误在本次调用中抛出。
     *       显示字段校验和后端初始化错误由 poll() 抛出。
     */
    void start_when_ready(const std::filesystem::path &config_path, const std::filesystem::path &output = {});

    /**
     * @brief 停止提交者后调用，取消待启动请求、清空布局并关闭当前后端。
     */
    void shutdown() noexcept;

    /**
     * @brief 处理窗口事件；playback 用于回放，on_key 用于标定，关闭窗口传入 ESC。
     */
    void poll(tool::PlaybackControl *playback = nullptr, const std::function<void(int)> &on_key = {});

    // 按名称保存视图和蓝图的副本。若该名称已被选中，下一次 poll() 将应用更新。
    void register_layout(const std::string &name, const std::vector<DisplayView> &views,
                         std::span<const unsigned char> blueprint = {});

    // 允许先选择再注册。名称尚未注册时，poll() 保留当前布局并等待注册。
    void select_layout(const std::string &name);

    // 直接应用到已启动的后端，不登记名称，也不会触发延迟启动。
    void layout(const std::vector<DisplayView> &views, std::span<const unsigned char> blueprint = {});

    /**
     * @brief 串行提交一帧图像、图元和数值。
     * @param seconds 曝光或媒体时间，单位为秒。同一会话保持时间基准一致。
     * @throws std::invalid_argument 时间非有限值。该帧不会提交，也不推进图像采样时钟。
     * @return 持有帧锁的对象。应在提交线程内保存至本帧结束，期间不可嵌套调用 begin_frame()。
     */
    [[nodiscard]] Frame begin_frame(double seconds)
    {
        return Frame(*this, seconds);
    }

    // 将 steady_clock 时间点换算为自该时钟起点以来的秒数。
    [[nodiscard]] Frame begin_frame(std::chrono::steady_clock::time_point timestamp)
    {
        return begin_frame(std::chrono::duration<double>(timestamp.time_since_epoch()).count());
    }

    /**
     * @brief 用调用方的时间记录预判本次是否采样，不改变会话的采样状态。
     * @param seconds 当前帧时间，单位为秒。
     * @param last_image_time 上次采样时间，与 seconds 使用同一时间基准。首次采样传 std::nullopt。
     */
    [[nodiscard]] bool image_due(double seconds, std::optional<double> last_image_time) const;

    /**
     * @brief 在 begin_frame() 返回的对象存活期间，查询本帧是否需要准备图像和图元。
     */
    [[nodiscard]] bool image_due() const;

    /**
     * @brief 只有 Rerun 接收数值，SDL 可跳过曲线整理。
     */
    [[nodiscard]] bool values_enabled() const;

    /**
     * @brief 提交图像和图元；调用方不得覆盖仍由后端持有的图像存储。
     * @note SDL 按 width 等比显示，height 仅保留兼容；Rerun 使用原图。
     */
    void display_add(const std::string &name, const cv::Mat &image, const std::vector<DisplayText> &texts = {},
                     const std::vector<DisplayPoint> &points = {}, const std::vector<DisplayLine> &lines = {},
                     int width = 720, int height = 540);

    /**
     * @brief Rerun 数值不受图像采样限制；NaN/Inf 清除当前值，保留历史。
     */
    void scalar(const std::string &path, double value);
    void points2d(const std::string &path, const std::vector<cv::Point2d> &points,
                  const std::vector<std::string> &labels = {});
    void point3d(const std::string &path, double x, double y, double z);

private:
    Display();
    void update_layout(); // 同步布局变更，后端仍只由主线程创建。
    void set_time(double seconds);
    void end_frame();
    void cancel_frame();

    struct Impl;
    std::unique_ptr<Impl> impl_;
    std::mutex frame_mutex_; // 覆盖整帧提交，防止不同提交者的时间戳与图元交错。
};

} // namespace rm_utils
