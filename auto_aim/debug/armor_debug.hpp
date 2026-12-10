#pragma once

#include "rm_utils/display/display.hpp"

#include <chrono>
#include <filesystem>
#include <memory>
#include <optional>
#include <opencv2/core/mat.hpp>
#include <string>
#include <vector>

namespace YAML
{
class Node;
}

namespace auto_aim
{
class ArmorDetector;
class ArmorTrack;
class ArmorShoot;
class Target;
struct Armor;
struct AimResult;

// 串行管理装甲板布局与单帧绘制；计算和姿态等待不持有显示帧锁。
class ArmorDebug
{
public:
    // realtime=false 时不注册布局，由独立回放入口完成会话与布局装配。
    explicit ArmorDebug(const std::filesystem::path &config, bool realtime = true);
    ~ArmorDebug();

    // 本次结算的只读借用，不保存到后续帧；对象及结果须存活至 draw 返回且不被更新。
    struct Tracking
    {
        const ArmorTrack &tracker;
        const ArmorShoot &shooter;
        const std::optional<Target> &target;
        const AimResult &aimed;
        const std::vector<Armor> &armors;
    };

    /**
     * @brief 统一绘制本帧；无 tracking 表示姿态不可用，仅显示检测并清理旧跟踪/火控。
     * @note 调用前完成算法和帧验收；只在本函数内持有显示帧锁。
     */
    void draw(std::chrono::steady_clock::time_point timestamp, const cv::Mat &image,
              const ArmorDetector &detector, std::optional<Tracking> tracking = std::nullopt);
    // 回放启动处理前关闭可视化，不影响独立 UDP Plotter。
    void disable() noexcept { views_ = 0; }
    // 在模式失效时刻清理数值状态，保留历史图像，不运行算法。
    void mode_unavailable(std::chrono::steady_clock::time_point timestamp, const cv::Mat &image = {}) const;

    /**
     * @brief 读取各模块的图像调试开关
     * @param config 装甲板配置，包含 auto_aim 节点
     * @return 窗口位掩码，bit 0～3 分别对应 detect、track、shoot、pose；0 表示全部关闭
     */
    static unsigned enabled_views(const YAML::Node &config);

    /**
     * @brief 根据已启用的窗口设置布局
     * @param views enabled_views 返回的窗口位掩码
     * @param realtime true 注册实机布局，false 直接设置独立回放布局
     */
    static void configure_layout(unsigned views, bool realtime);

private:
    /**
     * @brief 缺少姿态或模式未启用时，清除上一帧叠图并显示当前状态
     * @param image 当前帧 BGR 图像
     * @param views 已启用的窗口位掩码
     * @param status 待显示的状态文字
     * @param include_detect true 同时清理检测窗口，false 保留本帧检测结果
     * @details 同时清理对应曲线；不运行算法
     */
    static void unavailable(const cv::Mat &image, unsigned views, const std::string &status,
                            bool include_detect = false);

    [[nodiscard]] rm_utils::Display::Frame begin_frame(std::chrono::steady_clock::time_point timestamp) const;
    struct Impl;
    unsigned views_;
    std::unique_ptr<Impl> impl_;
};

// 各绘制子类共用窗口开关、FPS 统计和图元提交。
class ArmorDebugBase
{
public:
    bool enabled() const noexcept
    {
        return enabled_;
    }
    void set_enabled(bool enabled) noexcept
    {
        enabled_ = enabled;
    }

protected:
    /**
     * @brief 初始化当前模块的调试开关与窗口名
     */
    ArmorDebugBase(bool enabled, const std::string &window_name);

    /**
     * @brief 更新本实例的处理帧率；首个统计周期不足一秒时返回 -1
     */
    double update_fps();

    /**
     * @brief 将子类生成的文字、点和线提交到本实例的 Display 窗口
     * @note 本方法将文字标记为HUD；不复制图像，Display持有只读图像引用直到显示完成
     */
    void show(const cv::Mat &image, std::vector<rm_utils::DisplayText> &texts,
              const std::vector<rm_utils::DisplayPoint> &points, const std::vector<rm_utils::DisplayLine> &lines) const;

private:
    bool enabled_ = false;    ///< YAML 控制的模块图像调试开关
    std::string window_name_; ///< 本模块对应的 Display 窗口

    // 每个调试实例独立统计算法调用频率，首个完整周期前 FPS 为 -1。
    std::chrono::steady_clock::time_point fps_start_{};
    unsigned fps_frames_ = 0;
    double fps_          = -1;
};

} // namespace auto_aim
